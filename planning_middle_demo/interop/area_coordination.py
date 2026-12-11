"""Derive executable cross-area links for legacy five-task showcase inputs.

Older frozen messages could contain all five task types while leaving every
``depends_on`` and ``after_event`` field empty.  That is a valid standalone
task bundle, but it cannot demonstrate cross-area execution.  This adapter is
limited to that exact content shape: one each of the five delivered task
types, no authored dependency, and no authored activation rule.  It then
derives the same two runtime contracts a coordinated message would express:

* a security-area ``control_established`` event activates the assault task;
* the security task's successful terminal state releases the assault wave,
  allowing actually released platforms to transfer across areas.

The original frozen message remains unchanged; the derived policy and its
provenance are carried in the runtime report.
"""
from __future__ import annotations

from copy import deepcopy
from typing import Any, Dict, Optional


FIVE_TASK_TYPES = {"T-RCN", "T-PTL", "T-SEC", "T-HLD", "T-ASL"}


def derive_legacy_five_area_coordination(
    scenario: Any, data: Optional[Dict[str, Any]] = None
) -> Optional[Dict[str, Any]]:
    """Apply one explicit event and resource handoff to a legacy full bundle."""
    tasks = list(getattr(scenario, "tasks", ()) or ())
    if len(tasks) != 5 or {task.task_type for task in tasks} != FIVE_TASK_TYPES:
        return None
    if any(getattr(task, "depends_on", ()) for task in tasks):
        return None
    if any((getattr(task, "params", {}) or {}).get("after_event")
           for task in tasks):
        return None

    security = next(task for task in tasks if task.task_type == "T-SEC")
    assault = next(task for task in tasks if task.task_type == "T-ASL")
    rule = {
        "task_id": security.task_id,
        "kind": "control_established",
    }

    # The event gates the assault's readiness before its cohort is dispatched.
    assault.params = dict(assault.params or {})
    assault.params["after_event"] = deepcopy(rule)
    assault.depends_on = [security.task_id]
    # Release the resource-reuse wave on the source task's terminal success,
    # rather than requiring unrelated areas to finish first.
    security.params = dict(security.params or {})
    security.params["advance_gate"] = {
        "kind": "key",
        "tasks": [security.task_id],
        "on_failure": "block",
    }

    policy = {
        "mode": "derived_execution_linkage",
        "reason": (
            "冻结输入含五类任务但任务依赖和事件规则均为空；"
            "运行时按任务类型与现有协议补出跨区域执行联动"
        ),
        "source_inference_not_wire_mutation": True,
        "links": [{
            "link_id": "AREA-LINK:%s->%s" % (
                security.task_id, assault.task_id),
            "source_task_id": security.task_id,
            "target_task_id": assault.task_id,
            "event_kind": rule["kind"],
            "dependency": True,
            "resource_handoff_after_source_success": True,
        }],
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
        source_job = jobs.get(security.task_id)
        target_job = jobs.get(assault.task_id)
        if target_job is not None:
            behavior = target_job.setdefault("_behavior", {})
            behavior["after_event"] = deepcopy(rule)
        if source_job is not None:
            behavior = source_job.setdefault("_behavior", {})
            behavior["advance_gate"] = deepcopy(
                security.params["advance_gate"])
        meta = data.setdefault("_meta", {})
        meta["area_coordination"] = deepcopy(policy)
    return policy
