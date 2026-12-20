# -*- coding: utf-8 -*-
"""统一规划内核：分解 → 能力闸门 → 协同组匈牙利 → 排程 → 事后校验。

六步与 M2 对齐，但修了两处：
  1. ``simultaneous_arrival`` 不再只是标签：协同组内各平台统一到同一个
     开始时刻（同时到达），而不是各自“最早可达”就出发。
  2. 协同组选中的平台在组内全部落实前被预留，别的任务不能抢走，
     否则会出现“匹配成功但执行时平台已被占用”的隐性失败。

输出保持 4.2 的两层：assignments（计划层）与 commands（执行层）。
"""

from interop.performance import timed
import heapq
import math
import json
from collections import OrderedDict
import time as _time
from dataclasses import dataclass, field
from datetime import datetime
from itertools import combinations, permutations
from typing import Any, Dict, List, Optional, Tuple

from .assignment import hungarian
from .corridor import CorridorReservations
from .cost import CostModel
from .errors import PlanningError
from .execution import build_commands
from .gate import gate_platform, reason_to_conflict_type, target_inside_no_go
from .message import target_point, target_points
from .model import (Assignment, Conflict, Metrics, Plan, Platform, Scenario,
                    Subtask)
from .motion import simulate_path
from .routing import NoRouteError, Router
from .templates import decompose, patrol_has_loop, patrol_loop
from .validate import validate_plan

EPS = 1e-6
BIG_COST = 1e9
DIVERSITY_REUSE_PENALTY = 30.0
Point = Tuple[float, float]


@dataclass
class _PlatformState:
    platform: Platform
    free_s: float = 0.0
    position: Point = field(default_factory=lambda: (0.0, 0.0))
    used_s: float = 0.0
    used_path_m: float = 0.0
    heading_rad: float = 0.0
    altitude_m: float = 0.0


def _target_start_units(target: Dict[str, Any]) -> Point:
    if "route" in target:
        return tuple(float(v) for v in target["route"][0])
    if "target_list" in target:
        return tuple(float(v) for v in target["target_list"][0])
    return target_point(target)


def _target_end_units(target: Dict[str, Any]) -> Point:
    if "route" in target:
        return tuple(float(v) for v in target["route"][-1])
    if "target_list" in target:
        return tuple(float(v) for v in target["target_list"][-1])
    return target_point(target)


class Planner(object):
    def __init__(self, scenario: Scenario, objective: str = "timeliness",
                 weights: Optional[Tuple[float, float, float]] = None,
                 assignment_mode: str = "hungarian"):
        if assignment_mode not in ("greedy", "hungarian"):
            raise ValueError("assignment_mode 必须是 greedy 或 hungarian")
        self.scenario = scenario
        from .gate import prepare_no_go
        self.obstacle_index = prepare_no_go(scenario.constraints)
        self.simulate_path = simulate_path
        if (scenario.meta or {}).get('motion_model') == 'acceleration_limited':
            from .limited_motion import simulate_path as limited_path
            self.simulate_path = limited_path
        if (scenario.meta or {}).get('enforce_platform_profiles'):
            from motion_contract import simulate_path as profile_path
            self.simulate_path = profile_path
        self.assignment_mode = assignment_mode
        self.cost_model = CostModel(scenario, objective, weights)
        self.task_metric_cache = {}
        self.task_completion = {}
        self._return_objective = {}
        self.states = {
            p.unit_id: _PlatformState(platform=p, position=p.position,
                                      heading_rad=p.heading_rad,
                                      altitude_m=p.altitude_m,
                                      free_s=float(getattr(p, "busy_until_s", 0.0)))
            for p in scenario.platforms
        }
        self.subtasks = decompose(scenario)
        # 父任务目标本身落在禁入区：整组槽位直接拒绝，不能因为拆分后的
        # 子目标恰好可用就放行。
        self.invalid_tasks = {
            task.task_id for task in scenario.tasks
            if target_inside_no_go(task.target, scenario.constraints, self.obstacle_index)
        }
        self.assignments = []  # type: List[Assignment]
        self.conflicts = []  # type: List[Conflict]
        self.unassigned = []  # type: List[Dict[str, Any]]
        self.explain = []  # type: List[str]
        self.group_start = {}  # type: Dict[str, float]
        self.group_solved = set()
        self.group_assign = {}  # type: Dict[str, Tuple[str, float]]
        self.group_rejects = {}  # type: Dict[str, Dict[str, Tuple[str, str]]]
        self.reserved = {}  # type: Dict[str, str]
        self.processed = set()  # type: set
        self.router = Router(scenario, self.subtasks,
                             risk_weight=self.cost_model.weights[1])
        self._objective_routers={self.cost_model.weights[1]:self.router}
        self.corridors = CorridorReservations()

    def _corridor_enabled(self) -> bool:
        """Ground occupancy windows are a strict-profile planning feature."""
        meta = self.scenario.meta or {}
        if not meta.get('enforce_platform_profiles'):
            return False
        return bool(meta.get('corridor_reservation', True))

    # ------------------------------------------------------------------
    def _task_metric_estimate(self, subtask: Subtask, platform: Platform,
                              travel_m: float, start_s: float,
                              end_s: float) -> float:
        """候选任务指标：用已落实席位 + 当前候选估计本任务的 M 原始值。

        固定几何由 CostModel 缓存；角色和时间相关的指标逐候选计算，
        与已落实的席位合成，避免沿用另一候选的指标。
        """
        parent_id = subtask.parent_task_id
        kind = self.cost_model.metric_context(parent_id).get("kind")
        if kind is None:
            return 0.0
        items = [a for a in self.assignments if a.parent_task_id == parent_id]
        probe = Assignment(
            unit_id=platform.unit_id, subtask_id=subtask.subtask_id,
            parent_task_id=parent_id, task_type=subtask.task_type,
            target=subtask.target, start_s=start_s, end_s=end_s,
            window_start_s=subtask.window_start_s,
            window_end_s=subtask.window_end_s,
            depends_on=list(subtask.depends_on),
            coordination=list(subtask.coordination),
            path_length_m=travel_m, role=subtask.role)
        metric = self.cost_model.task_metric(
            subtask.task_type, items + [probe], parent_id)
        value = float(metric["raw"])
        return value

    # ------------------------------------------------------------------
    @timed('solver')
    def plan(self) -> Plan:
        started = _time.perf_counter()
        assigned_by_subtask = {}
        for subtask in self._topological_order():
            row=self.cost_model.row_for(subtask.parent_task_id)
            # Risk A* is the exposure-dominant route strategy; other directions
            # retain shortest routing and score exposure in candidate selection.
            risk_weight=row[2] if row[2]>max(row[0],row[1])+EPS else 0.0
            if risk_weight not in self._objective_routers:
                self._objective_routers[risk_weight]=Router(self.scenario,self.subtasks,risk_weight=risk_weight)
            self.router=self._objective_routers[risk_weight]
            if subtask.parent_task_id in self.invalid_tasks:
                self._unassign(subtask, "NO_GO", "父任务目标位于禁入区")
                self._mark_processed(subtask)
                continue
            missing = [d for d in subtask.depends_on
                       if d not in assigned_by_subtask]
            if missing:
                self._unassign(subtask, "DEPENDENCY",
                               "前置子任务未分配: %s" % ", ".join(missing))
                self._mark_processed(subtask)
                continue
            dep_ready = 0.0
            if subtask.depends_on:
                dep_ready = max(assigned_by_subtask[d].end_s
                                for d in subtask.depends_on)

            if (self.assignment_mode == "hungarian"
                    and "simultaneous_arrival" in subtask.coordination
                    and subtask.parent_task_id not in self.group_solved):
                self._solve_group(subtask.parent_task_id, dep_ready)

            best = None
            rejects = {}
            forced = self.group_assign.get(subtask.subtask_id)
            if forced is not None:
                unit_id, group_start = forced
                platform = self._platform(unit_id)
                if platform is not None:
                    candidate, reject = self._evaluate_platform(
                        subtask, platform, dep_ready, start_override=group_start)
                    if candidate is not None:
                        best = candidate
                    else:
                        rejects[unit_id] = reject
            if best is None:
                group_rejects = self.group_rejects.get(subtask.subtask_id)
                if group_rejects is not None:
                    rejects = group_rejects
                else:
                    candidate, extra = self._evaluate_candidates(subtask, dep_ready)
                    rejects.update(extra)
                    best = candidate

            if best is None:
                reason, detail = self._aggregate_rejections(rejects, subtask)
                self._unassign(subtask, reason, detail)
                self._mark_processed(subtask)
                continue

            (cost, unit_id, platform, state, travel_m, travel_s, start_s,
             end_s, route, motion, risk, energy) = best
            back_m,back_risk=self._return_objective.get(
                (subtask.subtask_id,platform.unit_id,round(start_s,6),round(end_s-start_s,6)),(0.0,0.0))
            if not (self.scenario.meta or {}).get('enforce_platform_profiles'):
                home=platform.motion_spec.get('home_position',platform.position)
                end=_target_end_units(subtask.target)
                back_m=math.dist(end,home)*self.scenario.cell_size_m
                back_risk=self.cost_model.path_risk(platform,[(end[0]*self.scenario.cell_size_m,end[1]*self.scenario.cell_size_m),
                    (home[0]*self.scenario.cell_size_m,home[1]*self.scenario.cell_size_m)],platform.speed_mps,0,(0,0))
            wait_s=self._wait_seconds(state, travel_s, start_s)
            wait_path,_=self._synchronization_wait_cost(platform,wait_s)
            energy=self.cost_model.energy(platform,travel_m+back_m+wait_path,end_s-start_s)
            risk+=back_risk
            assignment = Assignment(
                unit_id=unit_id,
                subtask_id=subtask.subtask_id,
                parent_task_id=subtask.parent_task_id,
                task_type=subtask.task_type,
                target=subtask.target,
                start_s=start_s,
                end_s=end_s,
                window_start_s=subtask.window_start_s,
                window_end_s=subtask.window_end_s,
                depends_on=list(subtask.depends_on),
                coordination=list(subtask.coordination),
                travel_s=travel_s,
                robot_id=platform.robot_id,
                topic=platform.topic,
                path=list(route.path),
                path_length_m=travel_m,
                heading_start=state.heading_rad,
                heading_end=motion.final_heading,
                energy=energy,
                risk=risk,
                altitude_m=state.altitude_m,
                role=subtask.role,
                return_path_length_m=back_m,
                return_distance_source='validated_route' if (self.scenario.meta or {}).get('enforce_platform_profiles') else 'straight_estimate',
            )
            self.assignments.append(assignment)
            if self._corridor_enabled() and not platform.is_air:
                self.corridors.reserve(
                    route.path, start_s - travel_s, travel_s,
                    unit_id, subtask.subtask_id)
            assigned_by_subtask[subtask.subtask_id] = assignment
            subtask.status = "ASSIGNED"
            completion = self.task_completion.get(subtask.parent_task_id, 0.0)
            self.task_completion[subtask.parent_task_id] = max(completion, end_s)

            wait_s = self._wait_seconds(state, travel_s, start_s)
            wait_path_m, wait_time_s = self._synchronization_wait_cost(
                platform, wait_s)
            state.free_s = end_s
            state.position = _target_end_units(subtask.target)
            state.heading_rad = motion.final_heading
            if (self.scenario.meta or {}).get('enforce_platform_profiles'):
                work_distance_m = self._task_movement_distance(
                    subtask, platform, end_s-start_s, self.scenario.cell_size_m)
                state.used_s += travel_s + wait_time_s + end_s-start_s
                state.used_path_m += (
                    travel_m + wait_path_m
                    + work_distance_m)
            else:
                state.used_s += travel_s + end_s-start_s

            self._mark_processed(subtask)
            self.explain.append(
                "%s -> %s: %.1f-%.1f s（移动 %.1fs，%.1f m），风险 %.2f，"
                "能耗 %.2f，代价 %.4f"
                % (subtask.subtask_id, unit_id, start_s, end_s, travel_s,
                   travel_m, risk, energy, cost))

        self.conflicts.extend(
            validate_plan(self.assignments, self.scenario, self.subtasks))
        makespan = max([a.end_s for a in self.assignments] or [0.0])
        detected = len(self.conflicts)
        resolved = sum(1 for c in self.conflicts if c.resolved)
        tasks_total = len(self.scenario.tasks)
        fully = 0
        for task in self.scenario.tasks:
            items = [s for s in self.subtasks
                     if s.parent_task_id == task.task_id]
            if items and all(s.status == "ASSIGNED" for s in items):
                fully += 1
        metrics = Metrics(
            makespan_s=makespan,
            assigned_subtasks=len(self.assignments),
            unassigned_subtasks=len(self.unassigned),
            conflicts_detected=detected,
            conflicts_resolved=resolved,
            resolution_rate=(float(resolved) / detected) if detected else 1.0,
            plan_latency_ms=(_time.perf_counter() - started) * 1000.0,
            tasks_total=tasks_total,
            tasks_fully_assigned=fully,
        )
        objective_metrics = self.cost_model.metrics(self.assignments)
        incomplete={s.parent_task_id for s in self.subtasks if s.status!='ASSIGNED'}
        objective_metrics['failed_tasks']=sorted(set(objective_metrics['failed_tasks'])|incomplete)
        objective_metrics['objective_eligible']=not objective_metrics['failed_tasks'] and not self.conflicts
        objective_metrics["task_completion_s"] = {
            tid: round(value, 3) for tid, value in self.task_completion.items()}
        generated_at = datetime.now().astimezone().isoformat(timespec="milliseconds")
        commands = build_commands(self.assignments, self.scenario)
        return Plan(
            plan_id=self.scenario.plan_id,
            plan_version=1,
            generated_at=generated_at,
            assignments=list(self.assignments),
            commands=commands,
            conflicts=list(self.conflicts),
            unassigned=list(self.unassigned),
            metrics=metrics,
            explain=list(self.explain),
            objective=self.cost_model.objective,
            weights=dict(zip(("time", "risk", "energy"),
                             self.cost_model.weights)),
            objective_metrics=objective_metrics,
            source_message=self.scenario.message,
            result_status="PLAN_ONLY",
            evidence_source="NO_EXECUTION_EVIDENCE",
            backend="unified",
        )

    # ------------------------------------------------------------------
    def _platform(self, unit_id: str) -> Optional[Platform]:
        return self.scenario.platform_map.get(unit_id)

    def _handoff_units(self, parent_id):
        meta = self.scenario.meta or {}
        now = float(meta.get('snapshot_sim_s', 0.0))
        return {unit for unit in meta.get('handoff_units_by_task', {}).get(parent_id, ())
                if unit in self.states and self.states[unit].free_s <= now + EPS}

    def _has_recovery_site(self, platform):
        # Quadrotors hover on return; every remaining platform needs no pad.
        return True

    def _group_platform_certified(self, platform):
        """Honor an explicitly supplied fixed-wing certification record.

        The current default is airborne holding, so most inputs carry no
        record. A frozen/legacy input that does carry ``validated_units`` is
        authoritative: an uncertified airframe must not enter cooperative A*
        before its recovery geometry has been checked.
        """
        if platform.platform_class != 'PLANE':
            return True
        record = (self.scenario.meta or {}).get('takeoff_clearance') or {}
        validated = record.get('validated_units')
        return validated is None or platform.unit_id in validated

    @timed('group')
    def _solve_group(self, parent_id: str, dep_ready: float) -> None:
        group = [s for s in self.subtasks
                 if s.parent_task_id == parent_id
                 and "simultaneous_arrival" in s.coordination]
        self.group_solved.add(parent_id)
        if len(group) <= 1:
            return
        platforms = [p for p in self.scenario.platforms
                     if p.status == "READY"
                     and self._has_recovery_site(p)
                     and self._group_platform_certified(p)
                     # A cooperative group reserves its members before the
                     # other seats of the same parent are committed.  The
                     # reservation used to be invisible here, so a later
                     # group (for example area patrol) could book the same
                     # quadrotor while the recon group still had it, leaving
                     # the recon job with zero executable seats.
                     and not self._reserved_by_other(p.unit_id, parent_id)
                     and p.unit_id not in self._units_used_by_parent(parent_id)]
        if not platforms:
            return
        restricted = self._group_candidate_columns(group, platforms)
        exact_candidates = {}
        screened_bounds = {}

        def screen_matrix(columns_by_row=None, start_override=None,
                          excluded_units=None):
            """Rank candidates by a travel lower bound without running A*."""
            excluded_units = set(excluded_units or ())
            built = []
            rejects = {subtask.subtask_id: {} for subtask in group}
            for row_index, subtask in enumerate(group):
                row = [BIG_COST] * len(platforms)
                columns = (range(len(platforms)) if columns_by_row is None
                           else columns_by_row[row_index])
                for column in columns:
                    platform = platforms[column]
                    if platform.unit_id in excluded_units:
                        continue
                    key = (row_index, column, start_override)
                    if key not in screened_bounds:
                        screened_bounds[key] = self._candidate_bound(
                            subtask, platform, dep_ready, start_override=start_override)
                    bound, reject = screened_bounds[key]
                    if bound is None:
                        rejects[subtask.subtask_id][platform.unit_id] = reject
                    else:
                        row[column] = bound
                built.append(row)
            return built, rejects

        def match_seats(columns_by_row=None, start_override=None,
                        excluded_units=None):
            """Proxy-match seats first, then verify only those pairs with A*.

            A failed exact check marks just that cell infeasible and re-solves
            the screen; a complete fifty-platform exact matrix is retained
            only as a last resort.  This preserves the old fallback while
            removing hundreds of route searches per cooperative group.
            """
            screened, rejects = screen_matrix(
                columns_by_row, start_override, excluded_units)
            feasible_cells = sum(
                cost < BIG_COST for row in screened for cost in row)
            rejected_cells = set()
            # Every exact rejection invalidates one matching cell.  The old
            # ``seats * 4`` cap could stop before reaching a far but feasible
            # platform when the diversity matcher alternated between two
            # equivalent pairings.
            for _attempt in range(feasible_cells + 1):
                matrix = [row[:] for row in screened]
                for row, column in rejected_cells:
                    matrix[row][column] = BIG_COST
                reuse = self._handoff_units(parent_id)
                if reuse:
                    # Feasibility remains in the original matrix. Among feasible
                    # matches, prefer released members before comparing route costs.
                    scale = max([abs(c) for row in matrix for c in row if c < BIG_COST] or [1.0])
                    matrix = [[(cost / max(1.0, scale) / (len(group)+1)
                                + (platforms[col].unit_id not in reuse))
                               if cost < BIG_COST else BIG_COST
                               for col, cost in enumerate(row)] for row in matrix]
                pairs = [(row, column) for row, column in
                         self._diverse_group_pairs(matrix, platforms)
                         if matrix[row][column] < BIG_COST]
                if not pairs:
                    return None, {}, rejects
                selected = []
                earliest = {}
                failed = False
                for row, column in pairs:
                    subtask = group[row]
                    platform = platforms[column]
                    key = (row, column, start_override)
                    if key not in exact_candidates:
                        candidate, reject = self._evaluate_platform(
                            subtask, platform, dep_ready,
                            start_override=start_override,
                            check_return=False)
                        if candidate is not None:
                            ok, reject = self._confirm_candidate(
                                subtask, platform, candidate)
                            if not ok:
                                candidate = None
                        exact_candidates[key] = (candidate, reject)
                    candidate, reject = exact_candidates[key]
                    if candidate is None:
                        rejected_cells.add((row, column))
                        rejects.setdefault(subtask.subtask_id, {})[
                            platform.unit_id] = reject
                        failed = True
                        break
                    earliest[(row, column)] = candidate[6]
                    selected.append((subtask, platform, candidate))
                if not failed:
                    return selected, earliest, rejects
            return None, {}, rejects

        chosen, earliest, group_rejects = match_seats(restricted)
        self.group_rejects.update(group_rejects)
        if len(chosen or []) < len(group):
            # The near pool is only a shortcut; always widen it before
            # accepting a partial cooperative match.
            wider, wider_earliest, group_rejects = match_seats(None)
            self.group_rejects.update(group_rejects)
            if wider and len(wider) >= len(chosen or []):
                chosen, earliest = wider, wider_earliest
        if not chosen or len(chosen) < len(group):
            # No cooperative combination survived.  Each seat still has its
            # own bounded candidate search in ``_evaluate_candidates``; a
            # complete fifty-platform exact matrix here cost hundreds of A*
            # searches and could not create feasibility the screen had
            # already ruled out.
            for slot in group:
                self.group_rejects.pop(slot.subtask_id, None)
            self.explain.append("协同组 %s：没有可行的槽位-平台组合" % parent_id)
            return
        # 同时到达：所有槽位统一到最晚的“可开工时刻”
        group_start = max(max(state.free_s + travel_s, dep_ready,
                              subtask.window_start_s)
                          for subtask, _p, (cost, _u, _pl, state, _tm,
                                            travel_s, _s, _e, _r, _mo,
                                            _rk, _en) in chosen)
        def common_start(items):
            return max(candidate[6]
                       for _subtask, _platform, candidate in items)

        def verify_at(items, start_s):
            return [
                self._evaluate_platform(
                    subtask, platform, dep_ready, start_override=start_s)
                for subtask, platform, _candidate in items
            ]

        # Waiting for a slow member can invalidate a previously feasible QUAV
        # budget.  Validate at the actual common start before reserving units.
        synchronized = verify_at(chosen, group_start)
        if any(candidate is None for candidate, _reject in synchronized):
            failure = next(
                reject for candidate, reject in synchronized
                if candidate is None)
            replacement = None
            replacement_start = None

            # First keep the common start and look for a different complete
            # assignment; the late seat itself may be replaceable.
            alternative, _earliest, rejects = match_seats(
                None, start_override=group_start)
            self.group_rejects.update(rejects)
            if alternative and len(alternative) == len(group):
                replacement = alternative
                replacement_start = common_start(alternative)

            # If no group can wait that long, retry without the member(s)
            # that forced the late common start.  Dropping a slow UGV can make
            # a complete all-QUAV group feasible without charging the faster
            # units for an impossible loiter.
            if replacement is None:
                earliest_starts = [
                    candidate[6] for _subtask, _platform, candidate in chosen]
                first_start = min(earliest_starts)
                late_units = [
                    platform.unit_id
                    for (_subtask, platform, candidate) in chosen
                    if candidate[6] > first_start + EPS
                ]
                for late_unit in late_units:
                    alternative, _earliest, rejects = match_seats(
                        None, excluded_units={late_unit})
                    self.group_rejects.update(rejects)
                    if not alternative or len(alternative) != len(group):
                        continue
                    alternative_start = common_start(alternative)
                    alternative_sync = verify_at(
                        alternative, alternative_start)
                    if all(candidate is not None
                           for candidate, _reject in alternative_sync):
                        replacement = alternative
                        replacement_start = alternative_start
                        synchronized = alternative_sync
                        break

            if replacement is None:
                for slot in group:
                    self.group_rejects[slot.subtask_id] = {'协同等待': failure}
                self.explain.append(
                    '协同组 %s：没有满足同步等待预算的完整匹配' % parent_id)
                return
            chosen = replacement
            group_start = replacement_start
            if not all(candidate is not None
                       for candidate, _reject in synchronized):
                synchronized = verify_at(chosen, group_start)
            if any(candidate is None for candidate, _reject in synchronized):
                failure = next(reject for candidate, reject in synchronized
                               if candidate is None)
                for slot in group:
                    self.group_rejects[slot.subtask_id] = {'协同等待': failure}
                return
            self.explain.append(
                '协同组 %s：同步等待预算复核后重新匹配' % parent_id)
        matched = {subtask.subtask_id for subtask, _p, _c in chosen}
        for slot in group:
            if slot.subtask_id not in matched:
                # An unmatched seat must fall through to its own candidate
                # search instead of being silenced by the group's screen.
                self.group_rejects.pop(slot.subtask_id, None)
        for subtask, platform, _candidate in chosen:
            self.group_assign[subtask.subtask_id] = (platform.unit_id, group_start)
            self.reserved[platform.unit_id] = subtask.subtask_id
        self.group_start[parent_id] = group_start
        classes = sorted({platform.platform_class for _s, platform, _c in chosen})
        self.explain.append(
            "协同组 %s：匈牙利匹配 %d/%d 个槽位（平台类别 %s），统一开始 %.1f s"
            % (parent_id, len(chosen), len(group), "/".join(classes), group_start))

    @staticmethod
    def _diverse_group_pairs(matrix: List[List[float]],
                             platforms: List[Platform]) -> List[Tuple[int, int]]:
        """在不牺牲可行槽位数的前提下，优先覆盖更多平台类别。

        空中平台通常最快、代价最低，只按总代价做 Hungarian 会把所有槽位
        都分给同一类平台。这里枚举平台类别组合后分别求解；先比较完整
        槽位数，再比较不同类别数，最后才比较原目标代价。能力闸门、时间
        窗和续航仍由矩阵中的 ``BIG_COST`` 决定，多样性不会把不可用平台
        强行塞进任务。
        """
        if not matrix or not matrix[0]:
            return []
        # A quota mix pins every row to exactly one platform class.  In that
        # case class diversity is already encoded as a hard feasibility
        # constraint, so enumerating class/row permutations cannot improve the
        # result and grows as P(rows, classes).  Sixteen patrol seats made the
        # old search evaluate more than 40,000 equivalent Hungarian matrices.
        row_classes = []
        for row in matrix:
            feasible = {
                platform.platform_class
                for platform, cost in zip(platforms, row)
                if cost < BIG_COST
            }
            if len(feasible) > 1:
                break
            row_classes.append(feasible)
        else:
            return hungarian(matrix)
        classes = sorted({platform.platform_class for platform in platforms})
        if len(classes) <= 1:
            return hungarian(matrix)

        row_count = len(matrix)
        possible = [{p.platform_class for p, cost in zip(platforms, row) if cost < BIG_COST}
                    for row in matrix]
        # 先追求“所有槽位都落实且类别数最多”。对每一组目标类别，枚举
        # 它们分别落在哪些槽位，再用 Hungarian 在剩余平台中求最低代价。
        for distinct_target in range(min(row_count, len(classes)), 0, -1):
            best_for_target = None
            for selected_classes in combinations(classes, distinct_target):
                for rows in permutations(range(row_count), distinct_target):
                    if any(kind not in possible[r] for r, kind in zip(rows, selected_classes)):
                        continue
                    required = dict(zip(rows, selected_classes))
                    trial = []
                    for row_index, row in enumerate(matrix):
                        required_class = required.get(row_index)
                        trial.append([
                            cost if (required_class is None
                                     or platforms[col].platform_class
                                     == required_class)
                            else BIG_COST
                            for col, cost in enumerate(row)
                        ])
                    pairs = hungarian(trial)
                    feasible = [
                        (row, col) for row, col in pairs
                        if trial[row][col] < BIG_COST
                    ]
                    if len(feasible) != row_count:
                        continue
                    actual_classes = {
                        platforms[col].platform_class for _row, col in feasible
                    }
                    score = (
                        len(actual_classes),
                        -sum(trial[row][col] for row, col in feasible),
                    )
                    if best_for_target is None or score > best_for_target[0]:
                        best_for_target = (score, pairs)
            # 低类别数不应反过来压过已经完整覆盖的更多类别。
            if best_for_target is not None:
                return best_for_target[1]
        return hungarian(matrix)

    def _group_candidate_columns(self, group: List[Subtask],
                                 platforms: List[Platform]):
        """Limit cooperative-group A* calls while retaining a full fallback.

        Pinned quota rows evaluate the earliest ``seats + 1`` vehicles of their
        class. Unpinned rows evaluate a mixed pool containing the earliest two
        vehicles of every available class plus enough earliest overall
        candidates to fill the group. The caller rebuilds the complete matrix
        whenever this pool cannot fill every seat. Arrival bounds include both
        the current commitment end and travel at each platform's own speed.
        """
        if not group:
            return None
        scale = float(self.scenario.cell_size_m)
        targets = [
            (target[0] * scale, target[1] * scale)
            for target in (_target_start_units(item.target) for item in group)
        ]

        def proximity(column):
            state = self.states[platforms[column].unit_id]
            current = (state.position[0] * scale,
                       state.position[1] * scale)
            distance = min(math.dist(current, target) for target in targets)
            arrival = state.free_s + distance / max(platforms[column].speed_mps, 1e-9)
            return (arrival, distance,
                    platforms[column].unit_id)

        pinned = [getattr(item, 'pinned_class', None) for item in group]
        if all(pinned):
            counts = {}
            for kind in pinned:
                counts[kind] = counts.get(kind, 0) + 1
            pool_by_class = {}
            for kind, count in counts.items():
                columns = [index for index, platform in enumerate(platforms)
                           if platform.platform_class == kind]
                limit = min(len(columns), max(4, count + 1))
                pool_by_class[kind] = set(
                    sorted(columns, key=proximity)[:limit])
                pool_by_class[kind].update(c for c in columns
                    if platforms[c].unit_id in self._handoff_units(group[0].parent_task_id))
            return [
                tuple(sorted(pool_by_class[item.pinned_class]))
                for item in group
            ]
        if any(pinned):
            return None

        by_class = {}
        for column, platform in enumerate(platforms):
            by_class.setdefault(platform.platform_class, []).append(column)
        pool = set()
        for columns in by_class.values():
            pool.update(sorted(columns, key=proximity)[:2])
        target_size = max(len(group) + 2, len(by_class) * 2)
        pool.update(sorted(range(len(platforms)), key=proximity)[:target_size])
        pool.update(c for c, p in enumerate(platforms)
                    if p.unit_id in self._handoff_units(group[0].parent_task_id))
        columns = tuple(sorted(pool))
        rows = []
        for _item in group:
            rows.append(columns)
        return rows

    @staticmethod
    def _synchronization_wait_cost(platform: Platform,
                                   wait_s: float) -> Tuple[float, float]:
        """Return the path and mission time consumed by synchronization.

        The scheduler may deliberately delay departure so that a faster unit
        reaches a synchronized subtask together with a slower unit.  A
        stoppable platform can remain parked or hovering at its current point,
        so that delay consumes neither mission path nor endurance.  A
        fixed-wing platform cannot stop and must loiter; its delay therefore
        remains chargeable flight time and path.
        """
        wait_s = max(0.0, float(wait_s))
        if wait_s <= EPS:
            return 0.0, 0.0
        if platform.motion_spec.get('can_stop_on_route'):
            from .fused_parameters import hover_rate
            return (wait_s*hover_rate(platform.motion_spec) if getattr(platform,'altitude_m',0)>0 else 0.), 0.0
        return wait_s*platform.speed_mps, wait_s

    def _wait_seconds(self, state, travel_s, start_s):
        # The live snapshot already deducted past consumption from the budget.
        # Charge only waiting that can occur after this snapshot was taken.
        available = max(state.free_s, float(
            (self.scenario.meta or {}).get('snapshot_sim_s', 0.0)))
        return max(0.0, start_s-available-travel_s)

    def _task_movement_distance(self, subtask: Subtask,
                                platform: Platform, duration_s: float,
                                scale_m: float) -> float:
        """Estimate task movement with the same geometry the runtime uses.

        Patrol loops are defined by boundary/checkpoint geometry and a cycle
        count.  Multiplying their wall-clock duration by the platform cruise
        speed overcharged a slow patrol by nearly 3x and made feasible
        quadrotors fail their path budget.  Other task types retain the
        conservative duration-at-cruise bound until they have an equally
        explicit movement contract.
        """
        if subtask.task_type == 'T-PTL':
            parent = next(
                (task for task in self.scenario.tasks
                 if task.task_id == subtask.parent_task_id), None)
            if parent is not None and patrol_has_loop(parent):
                _area, checkpoints, cycles = patrol_loop(parent)
                perimeter_m = sum(
                    math.dist(a, b)*scale_m
                    for a, b in zip(
                        checkpoints, checkpoints[1:] + checkpoints[:1]))
                from .fused_parameters import hover_rate
                return max(perimeter_m*cycles, duration_s*hover_rate(platform.motion_spec))
        from .fused_parameters import hover_rate
        return max(0.0, duration_s)*max(platform.speed_mps,hover_rate(platform.motion_spec))

    def _mark_processed(self, subtask: Subtask) -> None:
        """一个槽位处理完（分配或未分配）就登记；整组处理完再释放预留。

        只在“全部落实”时释放会让某个槽位失败后把平台永久占住，后续任务
        再也用不了；这里按“处理完”而不是“分配成功”释放。
        """
        self.processed.add(subtask.subtask_id)
        parent_id = subtask.parent_task_id
        group = [s for s in self.subtasks if s.parent_task_id == parent_id]
        if not all(s.subtask_id in self.processed for s in group):
            return
        for unit_id in list(self.reserved):
            if self.reserved[unit_id].startswith(parent_id + "-"):
                del self.reserved[unit_id]

    @timed('motion_plan')
    def _motion_plan(self,path,platform,heading,speed):
        # Synchronization retries change waiting time, not travel integration.
        # Bound memory and include mutable profiles and the implementation identity.
        cache=getattr(self,'_motion_plans',None)
        if cache is None:self._motion_plans=cache=OrderedDict()
        key=(id(self.simulate_path),platform.unit_id,
             json.dumps(platform.motion_spec,sort_keys=True),
             tuple(tuple(p) for p in path),heading,speed)
        if key in cache:
            cache.move_to_end(key)
            return cache[key]
        from motion_contract import simulate_path as profile_path
        if self.simulate_path is profile_path:
            from continuous_motion import segment_checker
            result = profile_path(path, platform, heading, speed,
                segment_free=segment_checker(self.router, platform))
        else:
            result=self.simulate_path(path,platform,heading,speed)
        cache[key]=result
        if len(cache)>128:cache.popitem(last=False)
        return result

    def _gate_interception_clear(self, subtask, platform):
        """A gate guard must fit an advertised pre-entry interception point."""
        if (subtask.task_type != 'T-SEC' or not subtask.role.startswith('gate:')
                or platform.is_air or not self.router.enforce_profiles):
            return True
        parent = next(task for task in self.scenario.tasks
                      if task.task_id == subtask.parent_task_id)
        if (parent.params.get('control_level', 'block') != 'block'
                or parent.params.get('engagement_authority') == 'none'):
            return True
        from .templates import task_polygon, _sec_gates
        import containment_geom as geom
        polygon = task_polygon(parent, ('area', 'defense_area', 'sector'))
        gates = _sec_gates(parent)
        scale = self.scenario.cell_size_m
        for intruder in parent.params.get('intruders') or []:
            if intruder.get('authorized') or intruder.get('compliance'):
                continue
            start, goal = intruder.get('start'), intruder.get('goal')
            if not isinstance(start, (list, tuple)) or not isinstance(goal, (list, tuple)):
                continue
            fraction = geom.first_entry_fraction(polygon, start, goal)
            if fraction is None or not gates:
                continue
            entry = [a + fraction*(b-a) for a,b in zip(start,goal)]
            gate = min(gates, key=lambda item: math.dist(entry,item['point']))
            if (subtask.role != 'gate:'+str(gate['gate_id'])
                    or math.dist(entry,gate['point'])*scale > float(gate.get('width',12))/2):
                continue
            length = math.dist(start,goal)*scale
            before = max(0.0, fraction-float(intruder.get('speed_mps',1))/max(length,EPS))
            points = [[(a+f*(b-a))*scale for a,b in zip(start,goal)]
                      for f in (before,.75*fraction,.5*fraction,.25*fraction,0.0)]
            # A free point alone is insufficient: the selected guard must
            # respond from its gate before entry under its actual profile.
            from vehicle_kinematics import limits_for
            from .message import target_point
            limits=limits_for(platform,platform.speed_mps)
            station=tuple(value*scale for value in target_point(subtask.target))
            deadline=fraction*length/max(float(intruder.get('speed_mps',1)),EPS)
            patrol_speed=float(parent.params.get('patrol_speed_mps',2.0))
            turn=math.pi/max(limits.pivot_yaw_rate if limits.can_pivot else limits.max_yaw_rate,EPS)
            stop=patrol_speed/max(limits.max_decel,EPS)
            timely=False
            for point in points:
                if not self.router.profile_segment_free(point,point,platform):continue
                try:route=self.router.route(station,point,False,platform=platform)
                except ValueError:continue
                length_to_contact=max(0.0,route.length_m-float(parent.params.get('intercept_tol',4.0)))
                travel=math.sqrt(2*length_to_contact/max(limits.max_accel,EPS))
                if 1.0+stop+turn+travel <= deadline:
                    timely=True;break
            if not timely:
                return False
        return True

    def _candidate_bound(self, subtask: Subtask, platform: Platform,
                         dep_ready: float,
                         start_override: Optional[float] = None):
        """Cheap feasibility screen without a full route search.

        Every rejection here is independent of the exact route (capability,
        no-go point, time window, endurance), so screening before A* cannot
        hide a seat that the exact check would accept.  The returned value
        uses the straight line to the target through the same cost model, so
        exposure-oriented objectives still prefer units whose direct leg
        avoids a threat instead of ranking by travel time alone.
        """
        if not self._has_recovery_site(platform):
            return None, ('RETURN_NO_ROUTE', '平台没有可用的返航点')
        # Focused planner tests construct the object without the full
        # initializer. A missing prepared index is equivalent to no index;
        # gate_platform still performs the linear no-go checks in that case.
        ok, reason, detail = gate_platform(
            platform, subtask, self.scenario,
            getattr(self, 'obstacle_index', None))
        if not ok:
            return None, (reason, detail)
        if not self._gate_interception_clear(subtask, platform):
            return None, ('NO_ROUTE', '门哨平台包络容不下该门的进入前截获点')

        state = self.states[platform.unit_id]
        strict = bool((self.scenario.meta or {}).get('enforce_platform_profiles'))
        scale = self.scenario.cell_size_m
        target_start = _target_start_units(subtask.target)
        start_m = (state.position[0] * scale, state.position[1] * scale)
        goal_m = (target_start[0] * scale, target_start[1] * scale)
        travel_lower = math.dist(start_m, goal_m) / max(platform.speed_mps, 1e-9 if strict else 0.1)
        earliest_start = max(state.free_s + travel_lower, dep_ready,
                             subtask.window_start_s,
                             start_override if start_override is not None else 0.0)
        fit_window = getattr(subtask, 'fit_window', False)
        duration_lower = 0.0 if fit_window else subtask.duration_s
        if (earliest_start + duration_lower > subtask.window_end_s + EPS
                or (fit_window and subtask.window_end_s - earliest_start <= EPS)):
            return None, ('WINDOW', '直线行程下界 %.1fs，最早结束 %.1fs 超过窗口 %.1fs'
                          % (travel_lower, earliest_start + duration_lower,
                             subtask.window_end_s))
        if state.used_s + travel_lower + duration_lower > platform.endurance_s + EPS:
            return None, ('ENDURANCE', '直线行程与作业累计下界 %.1fs 超过续航 %.1fs'
                          % (state.used_s + travel_lower + duration_lower,
                             platform.endurance_s))
        speed = max(platform.speed_mps, 0.1)
        straight_m = max(math.dist(start_m, goal_m), 1e-9)
        risk_proxy = self.cost_model.path_risk(
            platform, [start_m, goal_m], speed,
            travel_lower + duration_lower, goal_m)
        energy_proxy = self.cost_model.energy(
            platform, straight_m, duration_lower)
        # Unknown candidate/task geometry has zero as its admissible lower bound.
        metric_proxy = 0.0
        return self.cost_model.candidate_cost(
            earliest_start + duration_lower, risk_proxy, energy_proxy,
            parent_task_id=subtask.parent_task_id,
            task_type=subtask.task_type, metric_raw=metric_proxy), None

    def _return_budget(self, subtask: Subtask, platform: Platform,
                       state, route, motion, start_m, goal_m, target_end,
                       scale: float, travel_m: float, travel_s: float,
                       start_s: float, duration_s: float):
        """Verify the return leg and mission budgets exactly once per seat.

        Candidate screening deliberately skips this: a return route is a
        second full A* search and only the selected seat needs it.
        """
        spec=platform.motion_spec
        home=spec.get('home_position',platform.position)
        destination=(target_end[0]*scale,target_end[1]*scale)
        try:
            home_m=(home[0]*scale,home[1]*scale)
            if platform.is_air and not self.router.profile_segment_free(
                    home_m, home_m, platform,
                    platform.altitude_m, platform.altitude_m):
                return False,('RETURN_NO_ROUTE','起降点不满足平台包络与垂直净空')
            if spec.get('can_stop_on_route') and math.dist(home_m,start_m)<EPS and math.dist(destination,goal_m)<EPS:
                from .routing import Route
                back=Route(list(reversed(route.path)),route.length_m)
            else:
                back=self.router.route(destination,home_m,
                    platform.is_air,altitude_m=platform.altitude_m,platform=platform)
            back_motion=self._motion_plan(back.path,platform,motion.final_heading,max(platform.speed_mps,.1))
        except NoRouteError as exc:
            return False,('RETURN_NO_ROUTE',str(exc))
        wait=self._wait_seconds(state, travel_s, start_s)
        wait_path_m,wait_time_s=self._synchronization_wait_cost(
            platform,wait)
        work_distance=wait_path_m+self._task_movement_distance(
            subtask,platform,duration_s,scale)
        # Upper bound for unknown task movement; execution charges actual 3D distance.
        descends=False
        descent=(platform.altitude_m/max(spec['max_descent_rate_mps'],.01) if descends else 0.0)
        back_m=max(back.length_m,getattr(back_motion,'path_length_m',None) or 0.0)
        self._return_objective[(subtask.subtask_id,platform.unit_id,round(start_s,6),round(duration_s,6))]=(back_m,self.cost_model.path_risk(
            platform,back.path,platform.speed_mps,0.0,home_m))
        required_path=state.used_path_m+travel_m+work_distance+back_m+(platform.altitude_m if descends else 0.0)
        required_time=state.used_s+travel_s+wait_time_s+duration_s+back_motion.duration_s+descent
        if required_path > spec.get('remaining_path_m',spec['mission_path_budget_m'])+EPS:
            return False,('PATH_BUDGET','含任务移动与返航预留的路程 %.1fm 超过余额 %.1fm' % (required_path,spec.get('remaining_path_m',spec['mission_path_budget_m'])))
        if required_time > min(platform.endurance_s,spec.get('remaining_time_s',spec['mission_time_budget_s']))+EPS:
            return False,('MISSION_TIME','含等待与返航预留的时间 %.1fs 超过平台余额' % required_time)
        return True, None

    def _confirm_candidate(self, subtask: Subtask, platform: Platform,
                           candidate):
        """Return-budget check for a candidate produced with ``check_return``."""
        if not bool((self.scenario.meta or {}).get('enforce_platform_profiles')):
            return True, None
        (_cost, _unit, _platform, state, travel_m, travel_s, start_s, end_s,
         route, motion, _risk, _energy) = candidate
        scale = self.scenario.cell_size_m
        target_start = _target_start_units(subtask.target)
        target_end = _target_end_units(subtask.target)
        start_m = (state.position[0] * scale, state.position[1] * scale)
        goal_m = (target_start[0] * scale, target_start[1] * scale)
        return self._return_budget(
            subtask, platform, state, route, motion, start_m, goal_m,
            target_end, scale, travel_m, travel_s, start_s,
            end_s - start_s)

    @timed('candidate')
    def _evaluate_platform(self, subtask: Subtask, platform: Platform,
                           dep_ready: float,
                           start_override: Optional[float] = None,
                           check_return: bool = True):
        _proxy, reject = self._candidate_bound(
            subtask, platform, dep_ready, start_override)
        if _proxy is None:
            return None, reject

        state = self.states[platform.unit_id]
        strict = bool((self.scenario.meta or {}).get('enforce_platform_profiles'))
        scale = self.scenario.cell_size_m
        target_start = _target_start_units(subtask.target)
        target_end = _target_end_units(subtask.target)
        start_m = (state.position[0] * scale, state.position[1] * scale)
        goal_m = (target_start[0] * scale, target_start[1] * scale)
        try:
            route = self.router.route(
                start_m, goal_m, platform.is_air,
                altitude_m=platform.altitude_m, platform=platform)
            motion = self._motion_plan(route.path, platform, state.heading_rad,
                                   max(platform.speed_mps, 0.1))
        except NoRouteError as exc:
            return None, ("NO_ROUTE", str(exc))

        # A certified C2 blend may bow outward slightly. Reserve its distance
        # as well as the original polyline, including the return route below.
        travel_m = max(route.length_m, getattr(motion, 'path_length_m', None) or 0.0)
        travel_s = motion.duration_s
        start_s = max(state.free_s + travel_s, dep_ready,
                      subtask.window_start_s)
        if start_override is not None:
            start_s = max(start_override, state.free_s + travel_s,
                          subtask.window_start_s)
        duration_s = subtask.duration_s
        if strict and subtask.task_type=='T-PTL' and platform.motion_spec.get('can_stop_on_route'):
            parent=next((task for task in self.scenario.tasks if task.task_id==subtask.parent_task_id),None)
            area=(parent.target.get('patrol_area') or parent.target.get('area')) if parent else None
            if isinstance(area,dict):area=area.get('polygon')
            if area:
                from vehicle_kinematics import limits_for,clamp_angle
                limits=limits_for(platform,platform.speed_mps)
                speed=min(platform.speed_mps,float(parent.params.get('air_patrol_speed_mps',3.0)))
                turn_rate=limits.pivot_yaw_rate or limits.max_yaw_rate
                cycle_time=0.0
                points=list(area)
                for i,a in enumerate(points):
                    b=points[(i+1)%len(points)];c=points[(i+2)%len(points)]
                    length=math.dist(a,b)*scale
                    peak=min(speed,math.sqrt(2*length*limits.max_accel*limits.max_decel/(limits.max_accel+limits.max_decel)))
                    accel_path=peak*peak/(2*limits.max_accel)+peak*peak/(2*limits.max_decel)
                    cycle_time+=peak/limits.max_accel+peak/limits.max_decel+max(0.0,length-accel_path)/max(peak,.01)
                    cycle_time+=abs(clamp_angle(math.atan2(c[1]-b[1],c[0]-b[0])-math.atan2(b[1]-a[1],b[0]-a[0])))/max(turn_rate,.01)
                duration_s=max(duration_s,cycle_time*max(1,int(parent.params.get('cycles',1))))
        if getattr(subtask, "fit_window", False):
            available_s = subtask.window_end_s - start_s
            if available_s <= EPS:
                return None, ("WINDOW", "剩余时间窗 %.1fs 不足以执行重试"
                              % max(0.0, available_s))
            duration_s = min(duration_s, available_s)
        end_s = start_s + duration_s

        if (self._corridor_enabled() and not platform.is_air
                and start_override is None):
            departure_s = start_s - travel_s
            shifted = self.corridors.next_free_start(
                route.path, departure_s, travel_s, platform.unit_id)
            if shifted > departure_s + EPS:
                start_s += shifted - departure_s
                end_s = start_s + duration_s

        if strict and check_return:
            ok, reject = self._return_budget(
                subtask, platform, state, route, motion, start_m, goal_m,
                target_end, scale, travel_m, travel_s, start_s, duration_s)
            if not ok:
                return None, reject

        if end_s > subtask.window_end_s + EPS:
            return None, ("WINDOW", "结束 %.1fs 超过窗口 %.1fs"
                          % (end_s, subtask.window_end_s))
        if state.used_s + travel_s + duration_s > platform.endurance_s + EPS:
            return None, ("ENDURANCE", "累计 %.1fs 超过续航 %.1fs"
                          % (state.used_s + travel_s + duration_s,
                             platform.endurance_s))

        risk = self.cost_model.path_risk(
            platform, route.path, platform.speed_mps, duration_s,
            (target_start[0] * scale, target_start[1] * scale))
        home=platform.motion_spec.get('home_position',platform.position)
        back_estimate=math.dist(target_end,home)*scale
        wait_s=self._wait_seconds(state, travel_s, start_s)
        wait_path,_=self._synchronization_wait_cost(platform,wait_s)
        energy = self.cost_model.energy(platform, travel_m+back_estimate+wait_path, duration_s)
        risk+=self.cost_model.path_risk(platform,[],platform.speed_mps,wait_s,start_m)
        metric_raw = self._task_metric_estimate(
            subtask, platform, travel_m, start_s, end_s)
        cost = self.cost_model.candidate_cost(
            max(end_s,self.task_completion.get(subtask.parent_task_id,0.0)), risk, energy, parent_task_id=subtask.parent_task_id,
            task_type=subtask.task_type, metric_raw=metric_raw)
        # Scenario unit names are soft hints: use the named platform when it is
        # actually available and otherwise select the best idle capable unit.
        # The small penalty only resolves ties; it never waits for a busy hint.
        if subtask.preferred_unit and platform.unit_id != subtask.preferred_unit:
            cost += 0.02
        # Sequential tasks (especially T-RCN sectors) are not solved by the
        # simultaneous-arrival Hungarian group above.  Once a task has used a
        # platform class, make another class competitive without ever
        # overriding a capability, route, window or endurance rejection.
        parent_assignments = [
            assignment for assignment in self.assignments
            if assignment.parent_task_id == subtask.parent_task_id
        ]
        parent_slots = [
            item for item in self.subtasks
            if item.parent_task_id == subtask.parent_task_id
        ]
        if len(parent_slots) > 1 and parent_assignments:
            used_classes = {
                self._platform(assignment.unit_id).platform_class
                for assignment in parent_assignments
                if self._platform(assignment.unit_id) is not None
            }
            same_class_used = sum(
                1 for assignment in parent_assignments
                if self._platform(assignment.unit_id) is not None
                and self._platform(assignment.unit_id).platform_class
                == platform.platform_class
            )
            unused_class_is_feasible = any(
                candidate.status == "READY"
                and candidate.platform_class not in used_classes
                and candidate.unit_id not in self.reserved
                and gate_platform(candidate, subtask, self.scenario, self.obstacle_index)[0]
                for candidate in self.scenario.platforms
            )
            if same_class_used and unused_class_is_feasible:
                cost += DIVERSITY_REUSE_PENALTY
        cost += self._platform_suitability_penalty(subtask, platform)
        return (
            cost, platform.unit_id, platform, state, travel_m, travel_s,
            start_s, end_s, route, motion, risk, energy,
        ), ("OK", "")

    def _platform_suitability_penalty(self, subtask: Subtask,
                                      platform) -> float:
        """Soft class preference that is visible during candidate screening.

        Candidate routing is deliberately bounded to the nearest few units.
        A penalty applied only to the final cost cannot prevent a geometrically
        close but unsuitable fixed-wing from filling the entire batch.  The
        same term is therefore also added to the screening lower bound.
        """
        penalty = 0.0
        if (subtask.task_type == "T-RCN"
                and subtask.role.startswith("search:")
                and platform.is_air):
            penalty += 120.0
        return penalty

    def _units_used_by_parent(self, parent_id: str) -> set:
        """同一父任务已占用的平台：T-ASL 的侦察/突击/评估席位必须各用一台。"""
        return {a.unit_id for a in self.assignments
                if a.parent_task_id == parent_id}

    def _reserved_by_other(self, unit_id: str, parent_id: str) -> bool:
        """True when another task's cooperative group already owns this unit."""
        owner = self.reserved.get(unit_id)
        return owner is not None and not owner.startswith(parent_id + "-")

    def _evaluate_candidates(self, subtask: Subtask, dep_ready: float):
        best = None
        rejects = {}
        used_units = set()
        if "simultaneous_arrival" in subtask.coordination:
            used_units = {a.unit_id for a in self.assignments
                          if a.parent_task_id == subtask.parent_task_id}
        if subtask.task_type == "T-ASL":
            used_units |= self._units_used_by_parent(subtask.parent_task_id)
        screened = []
        for platform in self.scenario.platforms:
            owner = self.reserved.get(platform.unit_id)
            if owner is not None and owner != subtask.subtask_id:
                rejects[platform.unit_id] = ("COORDINATION",
                                             "平台已被协同组预留")
                continue
            if platform.unit_id in used_units:
                rejects[platform.unit_id] = ("COORDINATION",
                                             "同一协同组已使用该平台")
                continue
            bound, reject = self._candidate_bound(
                subtask, platform, dep_ready)
            if bound is None:
                rejects[platform.unit_id] = reject
                continue
            screened.append((bound, platform.unit_id, platform))

        # Routing dominates planning time on city-scale maps.  Rank every
        # feasible unit by its straight-line lower bound, then run exact A*
        # for a bounded batch and stop once that batch contains a usable seat.
        # A failed batch widens the search, so feasibility is unchanged.
        screened.sort(key=lambda item: (
            bool(self._handoff_units(subtask.parent_task_id)) and
                item[1] not in self._handoff_units(subtask.parent_task_id),
            item[0] + self._platform_suitability_penalty(subtask, item[2]),
            item[1],
        ))
        batch_size = 4 if len(screened) > 12 else 6
        for start in range(0, len(screened), batch_size):
            batch = []
            for _bound, _unit, platform in screened[start:start + batch_size]:
                candidate, reject = self._evaluate_platform(
                    subtask, platform, dep_ready, check_return=False)
                if candidate is None:
                    rejects[platform.unit_id] = reject
                    continue
                batch.append((candidate, platform))
            reuse = self._handoff_units(subtask.parent_task_id)
            batch.sort(key=lambda item: (bool(reuse) and item[1].unit_id not in reuse,
                                        item[0][0], item[0][1]))
            for candidate, platform in batch:
                ok, reject = self._confirm_candidate(
                    subtask, platform, candidate)
                if not ok:
                    rejects[platform.unit_id] = reject
                    continue
                best = candidate
                break
            if best is not None:
                break
        return best, rejects

    def _aggregate_rejections(self, rejects: Dict[str, Tuple[str, str]],
                              subtask: Optional[Subtask] = None):
        if not rejects:
            return "NO_CAPABILITY", "没有可用平台"
        if subtask is not None and subtask.pinned_unit in rejects:
            reason, detail = rejects[subtask.pinned_unit]
            return reason, "%s: %s" % (subtask.pinned_unit, detail)
        if subtask is not None and subtask.pinned_class:
            class_rejects = {
                unit_id: failure
                for unit_id, failure in rejects.items()
                if (
                    self._platform(unit_id) is not None
                    and self._platform(unit_id).platform_class
                    == subtask.pinned_class
                )
            }
            if class_rejects:
                rejects = class_rejects
        relevant = {unit_id: failure for unit_id, failure in rejects.items()
                    if failure[0] != 'PINNED'}
        if relevant:
            # Expected rejections from the other three quota classes cannot
            # obscure the actual failure of the required class.
            rejects = relevant
        executable = {unit_id: failure for unit_id, failure in rejects.items()
                      if failure[0] not in ('NO_CAPABILITY', 'PAYLOAD', 'STATUS')}
        if executable:
            # Ineligible aircraft must not mask the route failure of ground
            # vehicles which actually satisfy this seat's capability gate.
            rejects = executable
        counts = {}
        for reason, _ in rejects.values():
            counts[reason] = counts.get(reason, 0) + 1
        scheduling = [r for r in ("WINDOW", "ENDURANCE") if r in counts]
        if scheduling:
            chosen = scheduling[0]
        elif set(counts) == {"COORDINATION"}:
            chosen = "COORDINATION"
        else:
            chosen = None
            for reason in ("NO_CAPABILITY", "PAYLOAD", "STATUS", "NO_GO",
                           "NO_ROUTE", "COORDINATION"):
                if reason in counts:
                    chosen = reason
                    break
            if chosen is None:
                chosen = max(counts, key=counts.get)
        details = []
        for unit_id in sorted(rejects):
            reason, detail = rejects[unit_id]
            if reason == chosen:
                details.append("%s: %s" % (unit_id, detail))
        return chosen, "; ".join(details[:3])

    def _unassign(self, subtask: Subtask, reason: str, detail: str) -> None:
        access_error=(self.scenario.meta or {}).get('task_access_failures',{}).get(subtask.subtask_id)
        if access_error and reason in ('NO_GO','NO_ROUTE'):detail=access_error+'；'+detail
        self.unassigned.append({
            "subtask_id": subtask.subtask_id,
            "parent_task_id": subtask.parent_task_id,
            "task_type": subtask.task_type,
            "reason": reason,
            "detail": detail,
        })
        self.conflicts.append(Conflict(
            conflict_id="CF-%03d" % (len(self.conflicts) + 1),
            type=reason_to_conflict_type(reason),
            subtask_ids=[subtask.subtask_id],
            detected_at_s=0.0,
            action="REPORT_UNRESOLVED",
            resolved=False,
            reason=detail,
        ))
        self.explain.append("%s 未分配: %s (%s)"
                            % (subtask.subtask_id, reason, detail))

    def _topological_order(self) -> List[Subtask]:
        subtask_map = {s.subtask_id: s for s in self.subtasks}
        indegree = {}
        successors = {s.subtask_id: [] for s in self.subtasks}
        for subtask in self.subtasks:
            deps = [d for d in subtask.depends_on if d in subtask_map]
            indegree[subtask.subtask_id] = len(deps)
            for dep_id in deps:
                successors[dep_id].append(subtask.subtask_id)
        heap = []
        response_tasks={task.task_id for task in self.scenario.tasks
            if task.task_type=='T-SEC' and any(not x.get('authorized') and not x.get('compliance')
                for x in task.params.get('intruders') or [])}
        def key(item):
            rank=(0 if item.role.startswith('gate:') else 1) if item.parent_task_id in response_tasks else 0
            return (item.priority,item.window_end_s,rank,item.subtask_id)
        for subtask in self.subtasks:
            if indegree[subtask.subtask_id] == 0:
                heapq.heappush(heap,key(subtask))
        order = []
        while heap:
            _, _, _, subtask_id = heapq.heappop(heap)
            order.append(subtask_map[subtask_id])
            for nxt in successors[subtask_id]:
                indegree[nxt] -= 1
                if indegree[nxt] == 0:
                    item = subtask_map[nxt]
                    heapq.heappush(heap,key(item))
        if len(order) != len(self.subtasks):
            remaining = sorted(sid for sid, deg in indegree.items() if deg > 0)
            raise PlanningError("子任务依赖存在环: %s" % ", ".join(remaining))
        return order
