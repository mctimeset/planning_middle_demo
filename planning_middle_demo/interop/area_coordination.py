"""Normalize the executable coordination graph for five-area task bundles.

New showcase inputs carry the graph explicitly in the task protocol:

* reconnaissance ``coverage_reached`` activates patrol and key-point hold;
* security ``control_established`` activates assault.

Older frozen messages contain the same five task types but leave every
``depends_on`` and ``after_event`` field empty.  For that exact shape only, the
runtime derives the same graph without rewriting the frozen wire message.
Authored dependencies that differ from this canonical graph are left alone.

The runtime report always says whether the graph was authored or inferred,
which events shared state, and which platforms actually crossed areas in the
later wave.
"""
from __future__ import annotations

from copy import deepcopy
from typing import Any, Dict, Optional


FIVE_TASK_TYPES = {"T-RCN", "T-PTL", "T-SEC", "T-HLD", "T-ASL"}


def _rule(source_task_id: str, kind: str) -> Dict[str, str]:
    return {"task_id": source_task_id, "kind": kind}


def _same_rule(value: Any, expected: Dict[str, str]) -> bool:
    return (
        isinstance(value, dict)
        and value.get("task_id") == expected["task_id"]
        and value.get("kind") == expected["kind"]
    )


def _canonical_edges(tasks):
    by_type = {task.task_type: task for task in tasks}
    recon = by_type["T-RCN"]
    security = by_type["T-SEC"]
    return [
        (recon, by_type["T-PTL"], _rule(recon.task_id, "coverage_reached")),
        (recon, by_type["T-HLD"], _rule(recon.task_id, "coverage_reached")),
        (security, by_type["T-ASL"],
         _rule(security.task_id, "control_established")),
    ]


def derive_legacy_five_area_coordination(
    scenario: Any, data: Optional[Dict[str, Any]] = None
) -> Optional[Dict[str, Any]]:
    """Return and apply one five-area coordination graph when it is canonical.

    The only mutating case is the exact legacy shape with no authored graph.
    Explicit canonical links are preserved.  Any other dependency graph is
    treated as caller-owned input and is not replaced.
    """
    tasks = list(getattr(scenario, "tasks", ()) or ())
    if len(tasks) != 5 or {task.task_type for task in tasks} != FIVE_TASK_TYPES:
        return None

    edges = _canonical_edges(tasks)
    has_authored_graph = any(
        getattr(task, "depends_on", ())
        or (getattr(task, "params", {}) or {}).get("after_event")
        or (getattr(task, "params", {}) or {}).get("advance_gate")
        or (getattr(task, "params", {}) or {}).get("wave")
        or (getattr(task, "params", {}) or {}).get("wave_on_failure")
        for task in tasks
    )
    authored_canonical = all(
        list(getattr(target, "depends_on", ()) or ()) == [source.task_id]
        and _same_rule((getattr(target, "params", {}) or {}).get(
            "after_event"), rule)
        for source, target, rule in edges
    )
    if has_authored_graph and not authored_canonical:
        return None

    if not authored_canonical:
        for source, target, rule in edges:
            target.params = dict(target.params or {})
            target.params["after_event"] = deepcopy(rule)
            target.depends_on = [source.task_id]

    # These gates are runtime scheduling metadata.  The canonical task
    # dependencies above remain the wire contract.
    for source in {source.task_id: source for source, _target, _rule in edges}.values():
        source.params = dict(source.params or {})
        source.params.setdefault(
            "advance_gate",
            {
                "kind": "key",
                "tasks": [source.task_id],
                "on_failure": "block",
            },
        )

    policy = {
        "mode": ("authored_area_linkage" if authored_canonical
                 else "derived_execution_linkage"),
        "reason": (
            "输入已按五类任务协议声明跨区域事件和资源接替"
            if authored_canonical else
            "冻结输入含五类任务但任务依赖和事件规则均为空；"
            "运行时按任务类型与现有协议补出跨区域执行联动"
        ),
        "source_inference_not_wire_mutation": not authored_canonical,
        "links": [
            {
                "link_id": "AREA-LINK:%s->%s" % (
                    source.task_id, target.task_id),
                "source_task_id": source.task_id,
                "target_task_id": target.task_id,
                "event_kind": rule["kind"],
                "dependency": True,
                "resource_handoff_after_source_success": True,
            }
            for source, target, rule in edges
        ],
    }
    scenario.meta = dict(getattr(scenario, "meta", {}) or {})
    scenario.meta["area_coordination"] = deepcopy(policy)

    # The simulation's v2 adapter owns the behavior dictionaries and task
    # graph.  Keep those runtime copies aligned with the typed Scenario so the
    # coordinator, wave book, and behavior adapter observe the same contract.
    if isinstance(data, dict):
        jobs = {
            str(job.get("job_id")): job
            for job in (data.get("jobs") or ())
            if isinstance(job, dict)
        }
        for source, target, rule in edges:
            target_job = jobs.get(target.task_id)
            if target_job is not None:
                behavior = target_job.setdefault("_behavior", {})
                behavior["after_event"] = deepcopy(rule)
        for source in {source.task_id: source for source, _target, _rule in edges}.values():
            source_job = jobs.get(source.task_id)
            if source_job is not None:
                behavior = source_job.setdefault("_behavior", {})
                behavior["advance_gate"] = deepcopy(
                    source.params["advance_gate"])
        meta = data.setdefault("_meta", {})
        meta["area_coordination"] = deepcopy(policy)
    return policy
