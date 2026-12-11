# -*- coding: utf-8 -*-
"""Data-driven wave grouping and execution gates for multi-area tasks.

The task protocol already carries ``depends_on`` and free-form ``params``.
This module adds no wire fields: it derives a wave graph from those inputs,
then releases each wave from *execution terminal states* rather than from the
static timetable.  A wave is only planned after the previous wave has been
released, so freed platforms can be rolled into the remaining areas instead of
being reserved for a task that is still blocked.

Optional task parameters::

    params.wave = 0 | 1 | ... | "auto"
    params.wave_auto = true
    params.advance_gate = "all" | "ratio:0.8" |
                          {"kind": "key", "tasks": ["A1"], "roles": ["assault"]}
    params.wave_on_failure = "block" | "degrade" | "retry"

Defaults are intentionally conservative: a wave advances only when every
task has succeeded; a failed predecessor blocks the next wave.  ``degrade``
releases after every task is terminal even if some failed, and ``retry``
waits for the existing ``max_attempts`` retry path before deciding.
"""
from dataclasses import dataclass, field
from typing import Dict, Iterable, List, Optional, Sequence, Tuple

TERMINAL = ("succeeded", "failed", "excluded")
SUCCESS = "succeeded"
GATE_KINDS = ("all", "ratio", "key")
FAILURE_POLICIES = ("block", "degrade", "retry")
DEFAULT_ON_FAILURE = "block"


def _wave_value(value):
    """Return a non-negative wave index, ``"auto"``, or ``None``."""
    if isinstance(value, bool):
        return None
    if isinstance(value, int):
        return value if value >= 0 else None
    if isinstance(value, float) and value.is_integer() and value >= 0:
        return int(value)
    if isinstance(value, str):
        text = value.strip().lower()
        if text == "auto":
            return "auto"
        if text.isdigit():
            return int(text)
    return None


def _failure_policy(value):
    if isinstance(value, str) and value.strip().lower() in FAILURE_POLICIES:
        return value.strip().lower()
    return DEFAULT_ON_FAILURE


def parse_advance_gate(raw) -> Dict:
    """Normalise a gate declaration without changing legacy defaults."""
    gate = {"kind": "all", "ratio": 1.0, "tasks": [], "roles": [],
            "on_failure": DEFAULT_ON_FAILURE}
    if raw is None:
        return gate
    if isinstance(raw, str):
        text = raw.strip().lower()
        if text.startswith("ratio:"):
            try:
                gate["kind"] = "ratio"
                gate["ratio"] = max(0.0, min(1.0, float(text.split(":", 1)[1])))
            except ValueError:
                gate = {"kind": "all", "ratio": 1.0, "tasks": [], "roles": [],
                        "on_failure": DEFAULT_ON_FAILURE}
        elif text in GATE_KINDS:
            gate["kind"] = text
        return gate
    if not isinstance(raw, dict):
        return gate
    kind = str(raw.get("kind", raw.get("type", "all")) or "all").lower()
    gate["kind"] = kind if kind in GATE_KINDS else "all"
    if "ratio" in raw:
        try:
            gate["ratio"] = max(0.0, min(1.0, float(raw["ratio"])))
        except (TypeError, ValueError):
            gate["ratio"] = 1.0
    for key in ("tasks", "key_tasks"):
        value = raw.get(key)
        if isinstance(value, list):
            gate["tasks"] = [item for item in value if isinstance(item, str)]
    for key in ("roles", "key_roles"):
        value = raw.get(key)
        if isinstance(value, list):
            gate["roles"] = [str(item) for item in value if isinstance(item, str)]
    policy = raw.get("on_failure")
    if policy is None:
        policy = raw.get("failure_policy")
    if policy is not None:
        gate["on_failure"] = _failure_policy(policy)
    return gate


def _task_gate(task) -> Dict:
    params = getattr(task, "params", {}) or {}
    gate = parse_advance_gate(params.get("advance_gate"))
    if params.get("wave_on_failure") is not None:
        gate["on_failure"] = _failure_policy(params.get("wave_on_failure"))
    return gate


def _task_priority(task) -> int:
    try:
        return int(getattr(task, "priority", 1))
    except (TypeError, ValueError):
        return 1


def _task_min_units(task) -> int:
    try:
        return max(1, int(getattr(task, "min_units", 1)))
    except (TypeError, ValueError):
        return 1


@dataclass
class WaveSpec:
    index: int
    task_ids: List[str]
    gate: Dict = field(default_factory=dict)
    on_failure: str = DEFAULT_ON_FAILURE
    configured_by: str = ""
    release_s: Optional[float] = None
    dispatch_s: Optional[float] = None
    announced: bool = False
    degraded: bool = False
    state: str = "waiting"
    reason: str = ""
    window_end_s: float = 0.0
    retries: Dict[str, int] = field(default_factory=dict)

    @property
    def label(self) -> str:
        return "W%d" % self.index


class WaveBook:
    """Compiled wave graph plus dynamic execution-gate state."""

    def __init__(self, tasks: Sequence, platforms: Sequence = ()):
        self.tasks = list(tasks)
        self.by_id = {task.task_id: task for task in self.tasks}
        self.capacity = max(
            1, sum(1 for platform in platforms
                   if getattr(platform, "status", "READY") != "OFFLINE"))
        self.task_wave: Dict[str, int] = {}
        self.waves: List[WaveSpec] = []
        self.pids_by_wave: Dict[int, Dict[str, set]] = {}
        self._compile()

    # ------------------------------------------------------------------
    def _compile(self) -> None:
        explicit = {}
        for task in self.tasks:
            value = _wave_value((getattr(task, "params", {}) or {}).get("wave"))
            if value is not None:
                explicit[task.task_id] = value
        auto_requested = any(value == "auto" for value in explicit.values())
        auto_requested = auto_requested or any(
            bool((getattr(task, "params", {}) or {}).get("wave_auto"))
            or str((getattr(task, "params", {}) or {}).get("waves", "")).lower()
            == "auto"
            for task in self.tasks)

        deps = {}
        for task in self.tasks:
            deps[task.task_id] = [
                dep_id for dep_id in (getattr(task, "depends_on", []) or [])
                if dep_id in self.by_id and dep_id != task.task_id]

        graph = bool(any(deps.values())) or any(
            isinstance(value, int) for value in explicit.values())
        if not graph and not auto_requested:
            # Legacy inputs: one wave released at t=0, exactly the old
            # behaviour where every pending task is planned together.
            for task in self.tasks:
                self.task_wave[task.task_id] = 0
            self._materialize()
            return

        depth: Dict[str, int] = {}

        def visit(task_id: str, stack: Tuple[str, ...] = ()) -> int:
            if task_id in depth:
                return depth[task_id]
            if task_id in stack:
                depth[task_id] = 0
                return 0
            value = 0
            for dep_id in deps.get(task_id, ()):
                value = max(value, visit(dep_id, stack + (task_id,)) + 1)
            depth[task_id] = value
            return value

        for task in self.tasks:
            visit(task.task_id)

        indices: Dict[str, int] = {}
        auto_tasks = []
        for task in self.tasks:
            task_id = task.task_id
            value = explicit.get(task_id)
            if isinstance(value, int):
                indices[task_id] = max(value, depth.get(task_id, 0))
            elif deps.get(task_id):
                indices[task_id] = depth.get(task_id, 0)
            elif auto_requested:
                auto_tasks.append(task)
            else:
                indices[task_id] = 0
        # Auto grouping is data-driven: priority first, then earliest window.
        # Explicit/dependency-bound tasks are already placed and count toward
        # each wave's force load before auto tasks are packed.
        for task in sorted(auto_tasks, key=lambda item: (
                _task_priority(item), float(getattr(item, "window_start_s", 0.0)),
                item.task_id)):
            indices[task.task_id] = self._auto_wave(task.task_id, indices)

        # Keep user-visible wave numbers (e.g. 0/2/5) but gate them in order.
        for task_id, index in indices.items():
            self.task_wave[task_id] = index
        self._materialize()

    def _auto_wave(self, task_id: str, assigned: Dict[str, int]) -> int:
        """Pack auto tasks by priority/window while respecting fleet size."""
        task = self.by_id[task_id]
        need = _task_min_units(task)
        load: Dict[int, int] = {}
        for other_id, wave in assigned.items():
            load[wave] = load.get(wave, 0) + _task_min_units(self.by_id[other_id])
        # Prefer the earliest wave that can hold this task.  Tasks sharing a
        # priority and overlapping window naturally land together and run in
        # parallel; only an over-capacity group is split into a later wave.
        for wave in range(0, max(load, default=-1) + 2):
            if load.get(wave, 0) + need <= self.capacity:
                return wave
        return max(load, default=-1) + 1

    def _materialize(self) -> None:
        groups: Dict[int, List[str]] = {}
        for task in self.tasks:
            groups.setdefault(self.task_wave[task.task_id], []).append(task.task_id)
        for index in sorted(groups):
            task_ids = groups[index]
            gate = {"kind": "all", "ratio": 1.0, "tasks": [], "roles": [],
                    "on_failure": DEFAULT_ON_FAILURE}
            configured_by = ""
            saw_gate = False
            policy = None
            for task_id in task_ids:
                item = _task_gate(self.by_id[task_id])
                if not saw_gate and (item["kind"] != "all"
                                     or item.get("tasks")
                                     or item.get("roles")):
                    gate = dict(item)
                    configured_by = task_id
                    saw_gate = True
                candidate = item.get("on_failure", DEFAULT_ON_FAILURE)
                policy = self._strict_policy(policy, candidate)
            gate["on_failure"] = policy or gate.get("on_failure",
                                                   DEFAULT_ON_FAILURE)
            window_end = max(
                float(getattr(self.by_id[task_id], "window_end_s", 0.0))
                for task_id in task_ids)
            self.waves.append(WaveSpec(
                index=index, task_ids=task_ids, gate=gate,
                on_failure=gate["on_failure"], configured_by=configured_by,
                window_end_s=window_end))
        self.waves.sort(key=lambda item: item.index)
        self.pids_by_wave = {item.index: {} for item in self.waves}

    @staticmethod
    def _strict_policy(current: Optional[str], candidate: str) -> str:
        if current is None:
            return candidate
        order = {"block": 0, "retry": 1, "degrade": 2}
        return candidate if order.get(candidate, 0) < order.get(current, 0) else current

    # ------------------------------------------------------------------
    def wave_of(self, task_id: str) -> Optional[int]:
        return self.task_wave.get(task_id)

    def spec_of(self, task_id: str) -> Optional[WaveSpec]:
        index = self.task_wave.get(task_id)
        if index is None:
            return None
        for spec in self.waves:
            if spec.index == index:
                return spec
        return None

    def previous_wave(self, index: int) -> Optional[WaveSpec]:
        previous = None
        for spec in self.waves:
            if spec.index >= index:
                break
            previous = spec
        return previous

    def is_released(self, task_id: str, now: Optional[float] = None) -> bool:
        spec = self.spec_of(task_id)
        if spec is None:
            return True
        if spec.dispatch_s is None:
            return False
        return now is None or float(now) >= float(spec.dispatch_s)

    def released_tasks(self, now: Optional[float] = None) -> set:
        return {task_id for task_id, index in self.task_wave.items()
                if self.is_released(task_id, now)}

    def degraded_task(self, task_id: str) -> bool:
        spec = self.spec_of(task_id)
        return bool(spec and spec.degraded)

    def note_pids(self, wave: int, task_id: str, pids: Iterable[str]) -> None:
        bucket = self.pids_by_wave.setdefault(wave, {})
        bucket.setdefault(task_id, set()).update(str(pid) for pid in pids)

    def prior_pids(self, wave: int) -> Dict[str, List[str]]:
        out: Dict[str, List[str]] = {}
        for index, tasks in self.pids_by_wave.items():
            if index >= wave:
                continue
            for task_id, pids in tasks.items():
                for pid in pids:
                    out.setdefault(pid, []).append(task_id)
        for value in out.values():
            value.sort()
        return out

    # ------------------------------------------------------------------
    def observe(self, coord, now: int) -> List[Dict]:
        events: List[Dict] = []
        for spec in self.waves:
            if spec.state == "expired":
                continue
            previous = self.previous_wave(spec.index)
            if previous is not None and previous.state == "expired":
                # Cascade the terminal failure downstream instead of leaving
                # later waves pending forever behind an expired gate.
                events.extend(self._expire(coord, spec, now))
                continue
            if previous is not None and previous.release_s is None:
                spec.state = "waiting"
                spec.reason = "等待上一波放行"
                break
            if spec.release_s is None:
                if previous is None:
                    # The first wave has no predecessor to gate on.  It is
                    # released at the first planning step; its own tasks can
                    # still fail or time out through the normal executor
                    # paths without blocking themselves.
                    outcome = dict(
                        released=True, can_continue=True, state="released",
                        succeeded=0,
                        failed=self._failed(coord, spec.task_ids),
                        degraded=False, reason="首波放行", events=[])
                else:
                    # A wave is released by the terminal state of the wave
                    # before it, not by its own (not yet dispatched) tasks.
                    outcome = self._gate_outcome(coord, previous)
                if outcome["released"]:
                    spec.release_s = float(now)
                    spec.dispatch_s = float(now) if spec.index == 0 else float(now) + 1.0
                    spec.degraded = bool(outcome["degraded"])
                    spec.state = "released"
                    spec.reason = outcome["reason"]
                    effective_gate = (previous.gate if previous is not None
                                      else spec.gate)
                    effective_policy = (previous.on_failure
                                        if previous is not None
                                        else spec.on_failure)
                    events.append(dict(
                        kind="wave_gate_passed", wave=spec.index,
                        task_ids=list(spec.task_ids),
                        release_s=spec.release_s, dispatch_s=spec.dispatch_s,
                        gate=dict(effective_gate), on_failure=effective_policy,
                        succeeded=outcome["succeeded"],
                        failed=outcome["failed"],
                        degraded=spec.degraded, reason=outcome["reason"],
                        source_wave=(previous.index if previous is not None
                                     else None)))
                else:
                    spec.state = outcome["state"]
                    spec.reason = outcome["reason"]
                    events.extend(outcome["events"])
                    if outcome["state"] in ("blocked", "exhausted"):
                        if float(now) > spec.window_end_s:
                            events.extend(self._expire(coord, spec, now))
                    if not outcome["can_continue"]:
                        break
            if (spec.release_s is not None and not spec.announced
                    and spec.dispatch_s is not None
                    and float(now) >= spec.dispatch_s):
                spec.announced = True
                spec.state = "dispatched"
                effective_gate = (previous.gate if previous is not None
                                  else spec.gate)
                effective_policy = (previous.on_failure
                                    if previous is not None
                                    else spec.on_failure)
                events.append(dict(
                    kind="wave_released", wave=spec.index,
                    task_ids=list(spec.task_ids),
                    release_s=spec.release_s, dispatch_s=spec.dispatch_s,
                    gate=dict(effective_gate), on_failure=effective_policy,
                    succeeded=self._count(coord, spec.task_ids, SUCCESS),
                    failed=self._failed(coord, spec.task_ids),
                    degraded=spec.degraded, reason=spec.reason))
        return events

    def _count(self, coord, task_ids: Sequence[str], status: str) -> int:
        count = 0
        for task_id in task_ids:
            job = coord.jobs.get(task_id)
            if job is not None and job.status == status:
                count += 1
        return count

    def _failed(self, coord, task_ids: Sequence[str]) -> int:
        count = 0
        for task_id in task_ids:
            job = coord.jobs.get(task_id)
            if job is not None and job.status == "failed":
                count += 1
        return count

    def _key_task_ids(self, coord, spec: WaveSpec) -> List[str]:
        explicit = list(spec.gate.get("tasks") or [])
        if explicit:
            return [task_id for task_id in explicit if task_id in spec.task_ids]
        roles = set(spec.gate.get("roles") or [])
        from_roles = []
        if roles:
            for task_id in spec.task_ids:
                job = coord.jobs.get(task_id)
                have = set((getattr(job, "_interop_roles", {}) or {}).values())
                params = getattr(self.by_id.get(task_id), "params", {}) or {}
                configured = params.get("roles")
                if isinstance(configured, dict):
                    have.update(configured)
                if have & roles:
                    from_roles.append(task_id)
        if from_roles:
            return from_roles
        # No explicit key list: use the highest-priority tasks in this wave.
        priorities = {task_id: _task_priority(self.by_id[task_id])
                      for task_id in spec.task_ids}
        best = min(priorities.values()) if priorities else 1
        return [task_id for task_id, value in priorities.items() if value == best]

    def _gate_outcome(self, coord, spec: WaveSpec) -> Dict:
        statuses = {}
        for task_id in spec.task_ids:
            job = coord.jobs.get(task_id)
            statuses[task_id] = "missing" if job is None else str(job.status)
        total = max(1, len(statuses))
        succeeded = sum(1 for value in statuses.values() if value == SUCCESS)
        failed = sum(1 for value in statuses.values() if value == "failed")
        pending = [task_id for task_id, value in statuses.items()
                   if value not in TERMINAL]
        if pending:
            events = []
            if spec.on_failure == "retry":
                for task_id in pending:
                    job = coord.jobs.get(task_id)
                    attempts = int(getattr(job, "attempts", 0) or 0)
                    if attempts <= 0 or task_id in spec.retries:
                        continue
                    spec.retries[task_id] = attempts
                    events.append(dict(
                        kind="wave_gate_retry_wait", wave=spec.index,
                        job_id=task_id, attempt=attempts,
                        reason="等待既有 max_attempts 重试路径"))
            return dict(released=False, can_continue=True, state="waiting",
                        succeeded=succeeded, failed=failed,
                        reason="等待任务终态: %s" % ", ".join(sorted(pending)),
                        events=events)

        gate = spec.gate
        kind = gate.get("kind", "all")
        passed = False
        if kind == "ratio":
            passed = (succeeded / float(total)) + 1e-9 >= float(gate.get("ratio", 1.0))
        elif kind == "key":
            keys = self._key_task_ids(coord, spec)
            passed = bool(keys) and all(
                statuses.get(task_id) == SUCCESS for task_id in keys)
        else:
            passed = succeeded == total
        if passed:
            return dict(released=True, can_continue=True, state="released",
                        succeeded=succeeded, failed=failed,
                        degraded=bool(failed), reason="门禁满足",
                        events=[])

        if spec.on_failure == "degrade":
            return dict(released=True, can_continue=True, state="released",
                        succeeded=succeeded, failed=failed, degraded=True,
                        reason="失败降级放行(%d/%d 成功)" % (succeeded, total),
                        events=[])
        if spec.on_failure == "retry":
            events, reopened = self._reopen(coord, spec, statuses)
            if reopened:
                return dict(released=False, can_continue=True, state="retrying",
                            succeeded=succeeded, failed=failed,
                            reason="失败任务进入重试",
                            events=events)
            return dict(released=False, can_continue=False, state="exhausted",
                        succeeded=succeeded, failed=failed,
                        reason="重试次数已用尽且门禁未满足",
                        events=events)
        failed_ids = [task_id for task_id, value in statuses.items()
                      if value != SUCCESS]
        return dict(released=False, can_continue=False, state="blocked",
                    succeeded=succeeded, failed=failed,
                    reason="前置任务未成功: %s" % ", ".join(sorted(failed_ids)),
                    events=[])

    def _reopen(self, coord, spec: WaveSpec, statuses: Dict[str, str]):
        events = []
        reopened = False
        for task_id, status in statuses.items():
            if status != "failed":
                continue
            job = coord.jobs.get(task_id)
            if job is None:
                continue
            attempts = int(getattr(job, "attempts", 0))
            limit = max(1, int(getattr(coord, "max_attempts", 1)))
            if attempts >= limit:
                continue
            # The coordinator normally requeues a failed attempt itself.  The
            # wave gate only revives a task that became terminal before that
            # path ran; it never invents retries beyond max_attempts.
            if job.status == "failed":
                job.status = "pending"
                job._wave_retry_pending = True
                job._restart_behavior_progress = True
                reopened = True
                spec.retries[task_id] = spec.retries.get(task_id, 0) + 1
                events.append(dict(
                    kind="wave_retry_requested", wave=spec.index,
                    job_id=task_id, attempt=attempts,
                    reason="波次门禁重试"))
                coord.pending.append(
                    ("wave_retry", "波次门禁重试(%s)" % task_id))
        return events, reopened

    def _expire(self, coord, spec: WaveSpec, now: int) -> List[Dict]:
        events = [dict(
            kind="wave_gate_expired", wave=spec.index,
            task_ids=list(spec.task_ids), at=now,
            reason=spec.reason or "门禁阻塞超过时间窗")]
        for task_id in spec.task_ids:
            job = coord.jobs.get(task_id)
            if job is None or job.status != "pending":
                continue
            job.status = "failed"
            job.deadline_expired = True
            coord.record("job_failed", job_id=task_id,
                         cause="wave_gate_blocked", wave=spec.index,
                         note=spec.reason)
        spec.state = "expired"
        return events

    # ------------------------------------------------------------------
    def report(self, coord) -> Dict:
        rows = []
        for spec in self.waves:
            previous = self.previous_wave(spec.index)
            release_gate = previous.gate if previous is not None else spec.gate
            release_policy = (previous.on_failure if previous is not None
                              else spec.on_failure)
            release_configured_by = (previous.configured_by
                                     if previous is not None else spec.configured_by)
            statuses = {}
            for task_id in spec.task_ids:
                job = coord.jobs.get(task_id)
                statuses[task_id] = None if job is None else job.status
            transferred = sorted({
                pid
                for row in getattr(coord, "audit", [])
                if row.get("kind") == "wave_transfer"
                and row.get("to_wave") == spec.index
                for pid in row.get("pids", [])
            })
            targets = []
            for task_id in spec.task_ids:
                task = self.by_id.get(task_id)
                targets.append(dict(
                    task_id=task_id,
                    target=dict(getattr(task, "target", {}) or {})))
            rows.append(dict(
                wave=spec.index,
                task_ids=list(spec.task_ids),
                areas=targets,
                gate=dict(release_gate),
                on_failure=release_policy,
                configured_by=release_configured_by,
                advance_gate=dict(spec.gate),
                state=spec.state,
                release_s=spec.release_s,
                dispatch_s=spec.dispatch_s,
                degraded=spec.degraded,
                reason=spec.reason,
                succeeded=sum(1 for value in statuses.values() if value == SUCCESS),
                failed=sum(1 for value in statuses.values() if value == "failed"),
                pending=sorted(task_id for task_id, value in statuses.items()
                               if value not in TERMINAL),
                transferred_pids=transferred,
                retries=dict(spec.retries),
            ))
        transfers = [dict(row) for row in getattr(coord, "audit", [])
                     if row.get("kind") == "wave_transfer"]
        return dict(
            waves=rows,
            transfers=transfers,
            released=sorted(self.released_tasks(coord.now)),
        )


def compile_waves(tasks: Sequence, platforms: Sequence = ()) -> WaveBook:
    return WaveBook(tasks, platforms)

