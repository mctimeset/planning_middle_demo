# -*- coding: utf-8 -*-
"""执行期任务指标核验：把行为审计事件映射到五项任务指标。

规划期指标是代理（缺哨门区数、计划占用区间等）；执行期用真实事件核验：
    T-ASL → effect_achieved（效果达成时刻）
    T-RCN → coverage_reached / report_sent（覆盖达成时刻）
    T-SEC → breach / containment_result（未授权进入且未被拦截数）
    T-PTL → checkpoint_visited（检查点实际到访）
    T-HLD → hold_result.control_hold_ratio（控制在位时长比例）
缺证据时保留规划代理并标 proxy，不把缺失当 0。
"""

import math
from types import SimpleNamespace
from typing import Any, Dict, List, Optional

from .cost import CostModel, PTL_VISIT_RADIUS_M


def _items(rows: List[Dict[str, Any]]) -> List[SimpleNamespace]:
    items = []
    for row in rows:
        items.append(SimpleNamespace(
            role=row.get("role") or "",
            start_s=float(row.get("start_s") or 0.0),
            end_s=float(row.get("end_s") or 0.0),
            path_length_m=float(row.get("path_length_m") or 0.0),
            path=row.get("path") or [],
            target=row.get("target") or {},
        ))
    return items


def _job_events(audit, kind: str) -> Dict[str, List[Dict[str, Any]]]:
    found: Dict[str, List[Dict[str, Any]]] = {}
    for row in audit or []:
        if row.get("kind") != "behavior_event":
            continue
        event = row.get("event") or {}
        if event.get("kind") != kind:
            continue
        job_id = event.get("job_id") or row.get("job_id")
        if not job_id:
            continue
        merged = dict(event)
        merged["_sim_s"] = row.get("sim_s")
        found.setdefault(job_id, []).append(merged)
    return found


def _dispatch_start(audit) -> Dict[str, float]:
    starts: Dict[str, float] = {}
    for row in audit or []:
        if row.get("kind") == "job_dispatched":
            job_id = row.get("job_id")
            moment = float(row.get("sim_s") or 0.0)
            if job_id and (job_id not in starts or moment < starts[job_id]):
                starts[job_id] = moment
    return starts


def execution_task_metrics(scenario, audit, assignments,
                           job_status: Optional[Dict[str, str]] = None
                           ) -> Dict[str, Any]:
    """按任务汇总执行期指标；assignments 为已绑定下发的计划分配行。"""
    model = CostModel(scenario, objective="timeliness")
    by_task: Dict[str, List[Dict[str, Any]]] = {}
    for row in assignments or []:
        by_task.setdefault(row.get("parent_task_id"), []).append(row)
    effects = _job_events(audit, "effect_achieved")
    reports = _job_events(audit, "report_sent")
    containment = _job_events(audit, "containment_result")
    holds = _job_events(audit, "hold_result")
    visits = _job_events(audit, "checkpoint_visited")
    starts = _dispatch_start(audit)
    actual_visits={};sampled_jobs=set()
    patrol_points={task.task_id:[(p[0]*model.scale,p[1]*model.scale)
                   for p in model.metric_context(task.task_id).get('checkpoints',[])]
                   for task in scenario.tasks if task.task_type=='T-PTL'}
    for row in audit or []:
        event=row.get('event') or {};job=event.get('job_id')
        if event.get('kind')!='behavior_samples' or job not in patrol_points:continue
        for sample in event.get('samples') or []:
            if sample.get('phase')!='巡逻':continue
            sampled_jobs.add(job);visited=actual_visits.setdefault(job,set())
            for pose in (sample.get('agents') or {}).values():
                for index,point in enumerate(patrol_points[job]):
                    if index not in visited and math.dist(point,pose[:2])<=PTL_VISIT_RADIUS_M:visited.add(index)
    job_status = job_status or {}
    result = {}
    for task in scenario.tasks:
        rows = by_task.get(task.task_id, [])
        extra: Dict[str, Any] = {}
        if task.task_type == "T-ASL":
            events = effects.get(task.task_id) or []
            if events:
                extra["achieved"] = True
                order = starts.get(task.task_id)
                effect_s = max(float(e.get("_sim_s") or 0.0) for e in events)
                assault = [r for r in rows if (r.get("role") or "") == "assault"]
                pool = assault or rows
                if order is not None and pool:
                    distance = max(float(r.get("path_length_m") or 0.0)
                                   for r in pool)
                    span = max(effect_s - order, 1e-6)
                    extra["execution_speed_mps"] = distance / span
            elif job_status.get(task.task_id) == "failed":
                extra["achieved"] = False
        elif task.task_type == "T-RCN":
            events = reports.get(task.task_id) or []
            reached = [e for e in events if e.get("coverage_reached_at_s") is not None]
            if reached:
                event = reached[-1]
                start = starts.get(task.task_id, 0.0)
                # report_sent.t and coverage_reached_at_s share the behavior clock.
                origin=float(event.get('_sim_s') or 0)-float(event.get('t') or 0)
                end = origin+float(event['coverage_reached_at_s'])
                extra["coverage_time_s"] = max(0.0, end - start)
                extra["coverage_reached"] = True
                extra["time_ref_s"] = max(1.0,float(task.window_end_s))
            elif events:
                extra["coverage_reached"] = False
        elif task.task_type == "T-SEC":
            events = containment.get(task.task_id) or []
            if events:
                metrics = events[-1].get("metrics") or {}
                violations = metrics.get("unauthorized_entries")
                if violations is not None:
                    gates = task.params.get("gates")
                    gate_count = len(gates) if isinstance(gates, list) else 0
                    extra["violations"] = float(violations)
                    extra["reference_count"] = max(1, gate_count)
        elif task.task_type == "T-PTL":
            events = visits.get(task.task_id) or []
            context = model.metric_context(task.task_id)
            checkpoints = context.get("checkpoints") or []
            if task.task_id in sampled_jobs:
                extra['visited_count']=len(actual_visits.get(task.task_id,set()))
                extra['checkpoint_count']=len(checkpoints)
            elif events and checkpoints:
                scale = float(scenario.cell_size_m)
                points = [(p[0] * scale, p[1] * scale) for p in checkpoints]
                visited = set()
                for event in events:
                    target = event.get("target")
                    if not target:
                        continue
                    point = (float(target[0]), float(target[1]))
                    for index, checkpoint in enumerate(points):
                        if math.dist(point, checkpoint) <= PTL_VISIT_RADIUS_M:
                            visited.add(index)
                extra["visited_count"] = len(visited)
                extra["checkpoint_count"] = len(points)
        elif task.task_type == "T-HLD":
            events = holds.get(task.task_id) or []
            if events:
                metrics = events[-1].get("metrics") or {}
                ratio = metrics.get("control_hold_ratio")
                if ratio is not None:
                    extra["control_ratio"] = float(ratio)
        metric = model.task_metric(task.task_type, _items(rows),
                                   task.task_id, extra=extra or None)
        metric["execution_evidence"] = bool(extra)
        result[task.task_id] = metric
    return result
