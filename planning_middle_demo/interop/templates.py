# -*- coding: utf-8 -*-
"""五类任务的分解规则（T-RCN / T-SEC / T-PTL / T-HLD / T-ASL）。

沿用 M2 的槽位思路：一个父任务按“区域竖条 / 路线分段 / 入口点 / 阵位点”
拆成若干可独立执行的单平台子任务；父任务依赖在末尾展开为子任务之间的
完成到开始依赖。T-ASL 额外按侦察/突击/评估三类角色拆槽位，打击与效果
判定仍由执行层承担。
"""

import copy
import math
from dataclasses import replace

from typing import Any, Dict, List, Optional, Sequence, Tuple

from .errors import PlanningError
from .geometry import bbox, point_in_polygon, polygon_centroid
from .message import CLASS_RANGES, target_point, target_points
from .model import Platform, Scenario, Subtask, Task

Point = Tuple[float, float]
POLYGON_KEYS = ("area", "sector", "patrol_area", "defense_area")


def count_capable(platforms: Sequence[Platform], required: Dict[str, int]) -> int:
    return sum(1 for p in platforms
               if p.status == "READY"
               and all(int(p.capabilities.get(code, 0)) >= int(level)
                       for code, level in required.items()))


def as_point(value) -> Point:
    if isinstance(value, dict) and "x" in value and "y" in value:
        return (float(value["x"]), float(value["y"]))
    if isinstance(value, (list, tuple)) and len(value) in (2,3):
        return (float(value[0]), float(value[1]))
    raise PlanningError("无法解析点目标: %r" % (value,))


def as_polygon(value) -> List[Point]:
    if isinstance(value, dict):
        value = value.get("polygon")
    if not isinstance(value, (list, tuple)) or len(value) < 3:
        raise PlanningError("区域目标至少需要 3 个点")
    return [as_point(p) for p in value]


def as_route(value) -> List[Point]:
    if not isinstance(value, (list, tuple)) or len(value) < 2:
        raise PlanningError("路线目标至少需要 2 个航点")
    return [as_point(p) for p in value]


def task_polygon(task: Task, keys: Sequence[str]) -> Optional[List[Point]]:
    for key in keys:
        if key in task.target:
            return as_polygon(task.target[key])
        if key in task.params:
            return as_polygon(task.params[key])
    return None


def task_route(task: Task) -> Optional[List[Point]]:
    if "route" in task.target:
        return as_route(task.target["route"])
    if "route" in task.params:
        return as_route(task.params["route"])
    return None


def task_point(task: Task, keys: Sequence[str]) -> Optional[Point]:
    for key in keys:
        if key in task.target:
            return as_point(task.target[key])
        if key in task.params:
            return as_point(task.params[key])
    return None


def _coordination(task: Task) -> List[str]:
    value = task.params.get("coordination", [])
    if isinstance(value, str):
        return [value]
    if isinstance(value, list):
        return [str(v) for v in value]
    return []


def _split_bbox(polygon: Sequence[Sequence[float]], n: int) -> List[List[Point]]:
    if n <= 1:
        return [[(float(p[0]), float(p[1])) for p in polygon]]
    x0, y0, x1, y1 = bbox(polygon)
    width = (x1 - x0) / n
    if abs(width) < 1e-9:
        return [[(float(p[0]), float(p[1])) for p in polygon]]
    strips = []
    for i in range(n):
        left = x0 + i * width
        right = x0 + (i + 1) * width
        strips.append([(left, y0), (right, y0), (right, y1), (left, y1)])
    return strips


def _split_route(route: Sequence[Sequence[float]], n: int) -> List[List[Point]]:
    pts = [(float(p[0]), float(p[1])) for p in route]
    if n <= 1 or len(pts) <= 2:
        return [pts]
    n = min(n, len(pts) - 1)
    cuts = [int(round(i * (len(pts) - 1) / float(n))) for i in range(n + 1)]
    cuts[0], cuts[-1] = 0, len(pts) - 1
    for i in range(1, len(cuts)):
        if cuts[i] <= cuts[i - 1]:
            cuts[i] = cuts[i - 1] + 1
    segments = []
    for i in range(n):
        a, b = cuts[i], min(cuts[i + 1], len(pts) - 1)
        segment = pts[a:b + 1]
        if len(segment) >= 2:
            segments.append(segment)
    return segments or [pts]


def _perimeter_samples(polygon: Sequence[Sequence[float]], n: int) -> List[Point]:
    pts = [(float(p[0]), float(p[1])) for p in polygon]
    if len(pts) > 1 and pts[0] == pts[-1]:
        pts = pts[:-1]
    if n <= 1:
        return [polygon_centroid(pts)]
    n = min(n, len(pts))
    step = len(pts) / float(n)
    return [pts[int(i * step)] for i in range(n)]


def _make_subtask(task: Task, index: int, target: Dict, duration_s: float,
                  coordination: Optional[List[str]] = None,
                  window: Optional[Tuple[float, float]] = None) -> Subtask:
    start, end = window if window else (task.window_start_s, task.window_end_s)
    return Subtask(
        subtask_id="%s-S%d" % (task.task_id, index),
        parent_task_id=task.task_id,
        index=index,
        task_type=task.task_type,
        target=target,
        required_capabilities=dict(task.required_capabilities),
        duration_s=float(duration_s),
        window_start_s=float(start),
        window_end_s=float(end),
        priority=task.priority,
        payload_required_kg=float(task.params.get("payload_required_kg",0.0) or 0.0),
        sensor_required=dict(task.params.get("sensor_required") or {}),
        endurance_required_s=float(task.params.get("endurance_required_s",0.0) or 0.0),
        motion_required=dict(task.params.get("motion_required") or {}),
        coordination=list(coordination or []),
        role="",
        fit_window=bool(task.params.get("_fit_window", False)),
    )


def _units_for_split(task: Task, platforms: Sequence[Platform], limit: int = 4) -> int:
    """可拆分的槽位数：能力可达平台数，再受 allow_split / max_units 约束。

    M2 的区域/路线拆分不读 max_units，会出现“拆出 4 段但任务上限 2 台”
    的矛盾；这里显式取上限，避免生成超出兵力约束的槽位。
    """
    n = count_capable(platforms, task.required_capabilities)
    if not task.allow_split:
        return 1
    mix = task.params.get('platform_mix') or {}
    if isinstance(mix, dict) and mix.get('mode') == 'quota':
        limit = max(limit, task.min_units)
    n = max(1, min(n, limit))
    if task.max_units is not None:
        n = min(n, int(task.max_units))
    return max(1, n)


def _decompose_rcn(task: Task, platforms: Sequence[Platform]) -> List[Subtask]:
    duration = float(task.params.get("duration_s", 120.0))
    if duration <= 0:
        raise PlanningError("%s.duration_s 必须大于 0" % task.task_id)
    coordination = _coordination(task)
    # Search deadline is an execution-stage limit. Travel is scheduled against
    # the outer task window; conflating the two rejected work before dispatch.
    planning_deadline = task.window_end_s

    def apply_deadline(slots: List[Subtask]) -> List[Subtask]:
        for slot in slots:
            slot.window_end_s = planning_deadline
        return slots

    if "search_points" in task.params or "search_starts" in task.params:
        slots = []
        starts = recon_start_points(task)
        for index, (unit, point) in enumerate(starts, 1):
            slot = _make_subtask(task, index, {"point": list(point)}, duration,
                                 coordination=coordination)
            # ``search_starts`` names the geographic sector a slot covers.
            # Its legacy unit key is only the preferred platform for that
            # sector; a busy preferred unit must not serialize the whole
            # reconnaissance task while capable units sit idle.
            slot.preferred_unit = str(unit or "")
            slot.role = "search:%d" % index
            slots.append(slot)
        return apply_deadline(slots)

    raw_list = task.target.get("target_list", task.params.get("target_list"))
    if raw_list is not None:
        if not isinstance(raw_list, (list, tuple)) or not raw_list:
            raise PlanningError("%s.target_list 不能为空" % task.task_id)
        return apply_deadline([
            _make_subtask(task, i + 1, {"point": list(as_point(p))},
                          duration, coordination=coordination)
            for i, p in enumerate(raw_list)])

    route = task_route(task)
    if route is not None:
        segments = _split_route(route, _units_for_split(task, platforms))
        return apply_deadline([
            _make_subtask(task, i + 1,
                          {"route": [list(p) for p in seg]},
                          duration, coordination=coordination)
            for i, seg in enumerate(segments)])

    area = task_polygon(task, ("area", "sector"))
    if area is not None:
        strips = _split_bbox(area, _units_for_split(task, platforms))
        slots = []
        for index, strip in enumerate(strips, 1):
            slot = _make_subtask(
                task, index,
                {"area": {"polygon": [list(p) for p in strip]}},
                duration, coordination=coordination)
            slot.role = "search:%d" % index
            slots.append(slot)
        return apply_deadline(slots)

    raise PlanningError("%s（T-RCN）缺少 area / route / target_list" % task.task_id)


SEC_ROLE_KEYS = ("boundary", "gate", "intercept", "reserve", "air")
SEC_DEFAULT_ROLES = {"boundary": 2, "gate": 1, "intercept": 1,
                     "reserve": 0, "air": 0}


def _sec_roles(task: Task) -> Dict[str, int]:
    """占位组/门哨/机动拦截组/预备队的台数（1028 §2.2.3 兵力组成）。

    4.1 原生输入用 ``params.roles`` 显式给出；未给出时按入口/边界段自动配：
    有入口点就"每入口 1 台 + 剩余做边界段 + 至少 1 台机动拦截"。
    """
    raw = task.params.get("roles")
    if isinstance(raw, dict) and raw:
        roles = {}
        for key in SEC_ROLE_KEYS:
            value = raw.get(key, 0)
            if isinstance(value, bool) or not isinstance(value, (int, float)):
                raise PlanningError("%s.roles.%s 必须是整数" % (task.task_id, key))
            roles[key] = max(0, int(value))
        unknown = [k for k in raw if k not in SEC_ROLE_KEYS]
        if unknown:
            raise PlanningError("%s.roles 含未知角色 %s（可选 %s）"
                                % (task.task_id, unknown, "/".join(SEC_ROLE_KEYS)))
        if sum(roles.values()) <= 0:
            raise PlanningError("%s.roles 台数合计必须大于 0" % task.task_id)
        return roles
    gates = task.params.get("gates") or []
    gate_count = len(gates) if isinstance(gates, list) else 0
    if gate_count:
        return {"boundary": 0, "gate": gate_count, "intercept": 1,
                "reserve": 0, "air": 0}
    return dict(SEC_DEFAULT_ROLES)


def _sec_gates(task: Task) -> List[Dict]:
    """通道口列表：``{gate_id, point, width, direction, authorized_classes}``。"""
    raw = task.params.get("gates")
    if raw is None:
        return []
    if not isinstance(raw, (list, tuple)) or not raw:
        raise PlanningError("%s.gates 必须是非空数组" % task.task_id)
    gates = []
    for index, item in enumerate(raw):
        if not isinstance(item, dict) or "point" not in item:
            raise PlanningError("%s.gates[%d] 必须给出 point" % (task.task_id, index))
        point = as_point(item["point"])
        direction = item.get("direction") or [0.0, 1.0]
        if not isinstance(direction, (list, tuple)) or len(direction) != 2:
            raise PlanningError("%s.gates[%d].direction 必须是 [dx, dy]"
                                % (task.task_id, index))
        gates.append(dict(
            gate_id=str(item.get("gate_id") or "G%d" % (index + 1)),
            point=[point[0], point[1]],
            width=float(item.get("width", 12.0)),
            direction=[float(direction[0]), float(direction[1])],
        ))
    return gates


def _decompose_sec(task: Task, platforms: Sequence[Platform]) -> List[Subtask]:
    """T-SEC 分解：边界段占位 + 通道哨位 + 机动拦截 + 预备队（1028 §2.2）。

    与旧版"只按入口点摆人"的差别：
      * 有 ``roles`` 时按角色出兵，边界段按**弧长均分**，占位点从段中点向
        区域内缩 ``standoff_m``（与执行层同一套几何，见 containment_geom）；
      * 目标点仍写成 4.2 契约里的 ``{"point": [x, y]}``，角色写在
        ``Subtask.role`` / ``Assignment.role``，不往 target 里塞私有字段；
      * 未给 roles 的旧输入（入口点/包围采样）保持原样，不改变历史样例语义。
    """
    duration = float(task.params.get("hold_duration_s",
                                     task.params.get("duration_s", 600.0)))
    if duration <= 0:
        raise PlanningError("%s.duration_s 必须大于 0" % task.task_id)
    coordination = _coordination(task)
    area = task_polygon(task, ("area", "defense_area", "sector"))
    if area is None:
        raise PlanningError("%s（T-SEC）缺少 area" % task.task_id)

    if task.params.get("roles") or task.params.get("gates"):
        import containment_geom as geom
        polygon = geom.as_polygon([[float(p[0]), float(p[1])] for p in area])
        roles = _sec_roles(task)
        if task.max_units is not None:
            # 兵力上限优先保证"有人在位"：先减预备队与空中监视，再减边界段，
            # 最后减门哨；机动拦截组保留（否则拦阻义务无人承担）。
            limit = max(1, int(task.max_units))
            for key in ("reserve", "air", "boundary", "gate"):
                while roles[key] > 0 and sum(roles.values()) > limit:
                    roles[key] -= 1
        if sum(roles.values()) <= 0:
            roles["boundary"] = 1
        standoff = float(task.params.get("standoff_m", 12.0))
        gates = _sec_gates(task)
        reserve_post = task.params.get("reserve_post")
        intercept_post = task.params.get("intercept_post")
        center = geom.polygon_center(polygon)

        items: List[Tuple[Dict[str, Any], str]] = []
        boundary_count = roles["boundary"]
        if boundary_count:
            posts = geom.sector_posts(polygon, boundary_count, standoff=standoff)
            for post in posts:
                items.append(({"point": list(post["post"])},
                              "boundary:%d/%d" % (post["index"], boundary_count)))
        for index, gate in enumerate(gates[:roles["gate"]]):
            arc = geom.arc_of_point(polygon, gate['point'])['s']
            point, _ = geom.point_at(polygon, arc,
                                    float(task.params.get('gate_standoff_m', 6.0)))
            items.append(({"point": list(point)}, "gate:%s" % gate["gate_id"]))
        for _ in range(max(0, roles["gate"] - len(gates))):
            items.append(({"point": list(center)}, "gate:unassigned"))
        for _ in range(roles["intercept"]):
            items.append(({"point": [float(v) for v in
                                     (intercept_post or center)]},
                          "intercept:standby"))
        for _ in range(roles["reserve"]):
            spot = reserve_post or [center[0], center[1] - standoff]
            items.append(({"point": [float(v) for v in spot]}, "reserve:standby"))
        air_caps = task.params.get("air_capabilities") or {"RCN": 2}
        air_unit = task.params.get("air_unit")
        for _ in range(roles["air"]):
            # 空中监视/中继：绕封控区上方盘旋，传感器覆盖整块区域。
            # 席位按 air_unit 固定或用 air_capabilities 限定，避免被地面平台
            # 拿了"空中席位"（地面平台没有高度层，飞不上去）。
            items.append(({"point": [float(v) for v in center]}, "air:watch"))
        subtasks = []
        for index, (target, role) in enumerate(items):
            subtask = _make_subtask(task, index + 1, target, duration,
                                    coordination=coordination)
            subtask.role = role
            if role.startswith("air:"):
                subtask.required_capabilities = dict(air_caps)
                subtask.required_domain = "air"
                if air_unit:
                    subtask.preferred_unit = str(air_unit)
            subtasks.append(subtask)
        return subtasks

    entry_points = task.params.get("entry_points", task.target.get("entry_points"))
    if entry_points:
        if not isinstance(entry_points, (list, tuple)) or not entry_points:
            raise PlanningError("%s.entry_points 不能为空" % task.task_id)
        points = [as_point(p) for p in entry_points]
    else:
        points = _perimeter_samples(area, _units_for_split(task, platforms))
    return [_make_subtask(task, i + 1, {"point": list(p)}, duration,
                          coordination=coordination)
            for i, p in enumerate(points)]


def recon_starts(task: Task):
    """校验专项侦察的分区起点，规划和执行使用同一份分配。"""
    import containment_geom as geom
    area = task_polygon(task, ("area",))
    raw = task.params["search_starts"]
    if not area or not isinstance(raw, dict) or len(raw) != task.min_units:
        raise PlanningError("%s 需要区域和与兵力匹配的侦察起点" % task.task_id)
    starts = {unit: as_point(point) for unit, point in raw.items()}
    if len(set(starts.values())) != len(starts) or not all(
            geom.inside(area, point) for point in starts.values()):
        raise PlanningError("%s 的侦察起点须互异且位于区域内" % task.task_id)
    return starts


def recon_start_points(task: Task):
    if "search_points" not in task.params:
        return list(recon_starts(task).items())
    raw = task.params["search_points"]
    if not isinstance(raw, list) or len(raw) != task.min_units:
        raise PlanningError("%s 的侦察起点数须与最少平台数一致" % task.task_id)
    candidate = replace(task, params=dict(task.params, search_starts={
        str(index): point for index, point in enumerate(raw, 1)
    }))
    return [(None, point) for point in recon_starts(candidate).values()]


def _decompose_ptl(task: Task, platforms: Sequence[Platform]) -> List[Subtask]:
    duration = float(task.params.get("duration_s", 300.0))
    if duration <= 0:
        raise PlanningError("%s.duration_s 必须大于 0" % task.task_id)
    coordination = _coordination(task)
    if task.params.get("handover_points"):
        coordination = list(dict.fromkeys(coordination + ["handover"]))

    if patrol_has_loop(task):
        _, checkpoints, _ = patrol_loop(task)
        # 固定任务所需起巡位，缺员由调度器报告，重规划时也不缩编。
        count = task.min_units
        if count > len(checkpoints):
            raise PlanningError("%s 的巡逻检查点不足以分配起巡位" % task.task_id)
        start_units = task.params.get("start_units")
        if start_units is not None and (
                not isinstance(start_units, list) or len(start_units) != count
                or not all(unit is None or isinstance(unit, str) and unit for unit in start_units)
                or len(set(unit for unit in start_units if unit)) != sum(bool(unit) for unit in start_units)):
            raise PlanningError("%s 的手动起巡位需要使用不同的平台，每个起巡位也可选择自动分配" % task.task_id)
        coordination = list(dict.fromkeys(coordination + ["simultaneous_arrival"]))
        slots = []
        for index, point in enumerate(checkpoints[:count]):
            slot = _make_subtask(task, index + 1, {"point": list(point)},
                                 duration, coordination=coordination)
            slot.role = "patrol:%d" % (index + 1)
            if start_units:
                slot.preferred_unit = start_units[index] or ""
            slots.append(slot)
        return slots

    route = task_route(task)
    if route is not None:
        segments = _split_route(route, _units_for_split(task, platforms))
        return [_make_subtask(task, i + 1, {"route": [list(p) for p in seg]},
                              duration, coordination=coordination)
                for i, seg in enumerate(segments)]

    area = task_polygon(task, ("patrol_area", "area"))
    if area is not None:
        strips = _split_bbox(area, _units_for_split(task, platforms))
        return [_make_subtask(task, i + 1,
                              {"patrol_area": {"polygon": [list(p) for p in s]}},
                              duration, coordination=coordination)
                for i, s in enumerate(strips)]

    point = task_point(task, ("point", "key_point"))
    if point is not None:
        return [_make_subtask(task, 1, {"point": list(point)}, duration,
                              coordination=coordination)]

    raise PlanningError("%s（T-PTL）缺少 route / patrol_area / point" % task.task_id)


def patrol_has_loop(task: Task) -> bool:
    params = task.params
    return (bool(params.get("follow_boundary")) or "checkpoints" in params
            or (any(key in params for key in ("sensor_radius_m", "observation_target",
                                               "_workbench_patrol"))
                and any(key in task.target for key in ("route", "patrol_area", "area"))))


def _evenly_spaced_loop_points(checkpoints: Sequence[Point],
                               count: int) -> List[Point]:
    """沿闭环等弧长加密航点，保持顺序并把平台从同一点错开。"""
    if count <= len(checkpoints):
        return [tuple(point) for point in checkpoints]
    segments = []
    perimeter = 0.0
    for start, end in zip(checkpoints, list(checkpoints[1:]) + [checkpoints[0]]):
        length = math.hypot(end[0] - start[0], end[1] - start[1])
        if length <= 1e-9:
            continue
        segments.append((perimeter, perimeter + length, start, end))
        perimeter += length
    if perimeter <= 1e-9:
        raise PlanningError("巡逻闭环长度必须大于 0")
    points = []
    for index in range(count):
        distance_along = perimeter * index / float(count)
        for start_distance, end_distance, start, end in segments:
            if distance_along <= end_distance + 1e-9:
                fraction = ((distance_along - start_distance)
                            / (end_distance - start_distance))
                points.append((
                    round(start[0] + (end[0] - start[0]) * fraction, 6),
                    round(start[1] + (end[1] - start[1]) * fraction, 6),
                ))
                break
    unique = list(dict.fromkeys(points))
    if len(unique) < len(points) and perimeter > 1e-9:
        # 极小区域 + 大航点数时 6 位小数舍入可能撞点。按可用分辨率
        # 收敛航点数（性能与可执行性上界），保持等弧长与确定性。
        max_count = max(len(checkpoints), int(perimeter / 1e-4))
        if max_count < count:
            return _evenly_spaced_loop_points(checkpoints, max_count)
    return unique


def patrol_layout_key(task: Task):
    """Bind derived patrol stations to the authored geometry and crew."""
    area = task_polygon(task, ("patrol_area", "area"))
    return dict(area=[list(point) for point in area] if area else [],
                count=task.min_units,
                inset=float(task.params.get('patrol_lane_inset_m', 0.0) or 0.0),
                mix=copy.deepcopy(task.params.get('platform_mix')),
                sensor=copy.deepcopy(task.params.get('sensor_radius_m')),
                overlap=task.params.get('patrol_coverage_overlap'),
                localization_error=task.params.get(
                    'patrol_localization_error_m'),
                intruder_speed=task.params.get(
                    'patrol_intruder_speed_mps'),
                revisit_s=(float(task.params['patrol_revisit_s'])
                           if task.params.get('patrol_revisit_s') else None))


def _patrol_sensor_radius(task: Task) -> Optional[float]:
    """巡逻布局用的探测半径：标量或 ground/air 分类表取较小值。

    取较小值保证最弱传感器也能在推导间距内覆盖；未配置返回 None，
    保持旧的"区域顶点/等弧长加密"语义（明确默认兼容策略）。
    """
    raw = task.params.get('sensor_radius_m')
    if isinstance(raw, dict):
        values = [float(value) for value in raw.values()
                  if isinstance(value, (int, float)) and value > 0]
        return min(values) if values else None
    if isinstance(raw, (int, float)) and raw > 0:
        return float(raw)
    return None


def derive_patrol_layout(task: Task, polygon: Sequence[Point]) -> Optional[Dict]:
    """按探测半径/周长/重叠率/复查周期推导巡逻检查点数量与间距。

    几何依据：相邻检查点沿边界弧长间隔 d 时，两个半径 r 的探测盘
    在边界弦上的重叠率 ≈ 1 - d/(2r)。重叠率缺省由定位误差推导
    （误差消耗扫描带边缘，内切半径 r-e，等价 o=e/r）；也可显式
    patrol_coverage_overlap 覆盖。复查周期缺省取入侵目标穿越探测
    直径的时间 2r/v_intruder，也可显式 patrol_revisit_s 覆盖；
    显式复查周期保留旧的加密语义。点数上界 512（性能上界），
    确定性、可复现。
    """
    radius = _patrol_sensor_radius(task)
    if radius is None or len(polygon) < 3:
        return None
    import containment_geom as geom
    perimeter = geom.perimeter(geom.as_polygon(
        [[float(p[0]), float(p[1])] for p in polygon]))
    if perimeter <= 1e-6:
        return None
    configured_overlap = task.params.get('patrol_coverage_overlap')
    error = float(task.params.get('patrol_localization_error_m') or 0.0)
    if error <= 0.0:
        # 缺省定位误差取 1 m 与 10% 探测半径的较大者：它代表航点
        # 实际可达位置相对标称位置的保守偏差。
        error = max(1.0, 0.10 * radius)
    if configured_overlap is None:
        # 定位误差消耗扫描带边缘：保证内切半径为 r-e，等价重叠率 e/r。
        overlap = min(0.8, max(0.0, error / radius))
        overlap_source = 'localization_error'
    else:
        overlap = float(configured_overlap)
        overlap_source = 'configured'
    if not 0.0 <= overlap < 1.0:
        raise PlanningError('%s.patrol_coverage_overlap 须在 [0,1) 内'
                            % task.task_id)
    spacing = 2.0 * radius * (1.0 - overlap)
    if spacing <= 1e-6:
        return None
    count = int(math.ceil(perimeter / spacing))
    count = max(count, int(task.min_units), 3)
    revisit_s = task.params.get('patrol_revisit_s')
    intruder_speed = max(0.1, float(
        task.params.get('patrol_intruder_speed_mps') or 10.0))
    if revisit_s:
        revisit_source = 'configured'
    else:
        # 复查周期 = 入侵目标以最大速度穿越探测直径的时间。
        revisit_s = 2.0 * radius / intruder_speed
        revisit_source = 'intruder_crossing'
    speed = float(task.params.get('patrol_speed_mps')
                  or task.params.get('air_patrol_speed_mps') or 0.0)
    revisit_bound = None
    if revisit_s and speed > 0 and revisit_source == 'configured':
        # 显式复查周期保留旧的加密语义（兼容冻结输入）。
        cycles = max(1, int(task.params.get('cycles', 1)))
        # 每平台单圈可用弧长；n 台错相位共同覆盖时按周长/n 对比。
        per_platform = speed * float(revisit_s) / cycles
        crew = max(1, int(task.min_units))
        revisit_bound = perimeter / max(per_platform, 1e-6) * crew
        count = max(count, int(math.ceil(revisit_bound)))
    revisit_feasible = None
    if speed > 0.0:
        crew = max(1, int(task.min_units))
        loop_time = perimeter / max(speed * crew, 1e-6)
        revisit_feasible = bool(loop_time <= float(revisit_s) + 1e-9)
    capped = count >= 512
    count = min(count, 512)
    # 6 位小数舍入的航点分辨率上界：间距小于 1e-4 m 时点位会撞重，
    # 收敛到可表示的最大点数（同时保持等弧长）。
    count = min(count, max(3, int(perimeter / 1e-4)))
    effective_spacing = perimeter / count
    achieved_overlap = max(0.0, 1.0 - effective_spacing / (2.0 * radius))
    return dict(count=count,
                spacing_m=round(effective_spacing, 3),
                perimeter_m=round(perimeter, 3),
                sensor_radius_m=round(radius, 3),
                target_overlap=round(overlap, 3),
                overlap_source=overlap_source,
                localization_error_m=round(error, 3),
                achieved_overlap=round(achieved_overlap, 3),
                revisit_s=round(float(revisit_s), 3) if revisit_s else None,
                revisit_source=revisit_source,
                intruder_speed_mps=round(intruder_speed, 3),
                revisit_feasible=revisit_feasible,
                capped=bool(capped))


def patrol_loop(task: Task):
    """读取有序巡逻点，供规划与执行共用。"""
    import containment_geom as geom
    area = task_polygon(task, ("patrol_area", "area"))
    route = task_route(task)
    follow_boundary = task.params.get("follow_boundary") or "checkpoints" not in task.params
    closed_route = route is not None and len(route) > 2 and route[0] == route[-1]
    if route is not None:
        checkpoints = route[:-1] if closed_route else route
    elif follow_boundary:
        checkpoints = area or []
    else:
        checkpoints = target_points({"route": task.params["checkpoints"]})
    cycles = task.params.get("cycles", 1)
    lane_inset = max(0.0, float(task.params.get("patrol_lane_inset_m", 0.0) or 0.0))
    layout = (derive_patrol_layout(task, area)
              if route is None and follow_boundary and area else None)
    if follow_boundary and area and lane_inset > 0:
        seat_count = max(len(checkpoints), task.min_units)
        if layout is not None:
            seat_count = max(seat_count, layout['count'])
        checkpoints = [
            tuple(post["post"]) for post in geom.sector_posts(
                area, seat_count, standoff=lane_inset)
        ]
        if len(set(checkpoints)) != len(checkpoints):
            # 顶点防挤挪动（sector_posts 的角点回避）在高密度小内缩环上
            # 会把相邻两段的中点挪到同一位置。改用纯等弧长内缩采样：
            # 不挪角点、间距均匀、确定性，点数与布局推导一致。
            perimeter = geom.perimeter(geom.as_polygon(
                [[float(p[0]), float(p[1])] for p in area]))
            sampled = []
            for index in range(seat_count):
                point, _ = geom.point_at(
                    area, perimeter * index / float(seat_count), lane_inset)
                sampled.append((round(point[0], 6), round(point[1], 6)))
            if len(set(sampled)) == len(sampled):
                checkpoints = sampled
            else:
                checkpoints = list(dict.fromkeys(checkpoints))
    elif follow_boundary and area:
        wanted = (layout['count'] if layout is not None
                  else int(task.min_units))
        if wanted > len(checkpoints):
            checkpoints = _evenly_spaced_loop_points(checkpoints, wanted)
    if (route is None and follow_boundary and area
            and isinstance(task.params.get('_auto_patrol_layout'), dict)
            and task.params.get('_auto_patrol_layout') == patrol_layout_key(task)):
        prepared = task.params.get('_auto_patrol_checkpoints')
        if isinstance(prepared, list) and len(prepared) == len(checkpoints):
            checkpoints = [as_point(point) for point in prepared]
            # Match start placement: a boundary-following patrol may retain
            # vertices and edge points when only its blocked stations move.
            if not all(point_in_polygon(point, area) for point in checkpoints):
                raise PlanningError('%s 的自动起巡点须位于巡逻区内' % task.task_id)
    if len(checkpoints) < (2 if route is not None else 3) or len(set(checkpoints)) != len(checkpoints):
        raise PlanningError("%s 的巡逻航点或区域顶点不足，且各点须互不重复" % task.task_id)
    if route is None and (not area or (
            not follow_boundary and not all(geom.inside(area, p) for p in checkpoints))):
        raise PlanningError("%s 的巡逻检查点须位于巡逻区内" % task.task_id)
    if type(cycles) is not int or cycles < 1:
        raise PlanningError("%s.cycles 必须是正整数" % task.task_id)
    if route is not None and not closed_route:
        # An open route returns along its original legs.
        checkpoints = checkpoints + checkpoints[-2:0:-1]
    if layout is not None:
        # 审计字段：布局推导依据随任务参数透传（下划线私有键，不进
        # 4.1 契约），工作台/测试可核对点数与间距的来源。
        task.params['_patrol_layout_audit'] = dict(layout)
    return area, checkpoints, cycles


HLD_ROLE_KEYS = ("post", "reserve", "support", "relay", "air")
# 兵力上限裁剪顺序：阵位最后裁，否则"裁完没人守要点"（任务书 §9.4）。
# 空中观察席排在预备队之后、阵位之前：它是加强手段，不是守点的前提。
HLD_CROP_ORDER = ("support", "relay", "reserve", "air")


def _hld_threats(task: Task) -> List[Dict[str, Any]]:
    """威胁方向清单：``[{id, bearing_deg, width_deg}]``（0°=北，顺时针）。"""
    raw = task.params.get("threat_directions")
    if raw is None:
        return []
    if not isinstance(raw, (list, tuple)):
        raise PlanningError("%s.threat_directions 必须是数组" % task.task_id)
    threats = []
    for index, item in enumerate(raw):
        if not isinstance(item, dict) or "bearing_deg" not in item:
            raise PlanningError("%s.threat_directions[%d] 必须给出 bearing_deg"
                                % (task.task_id, index))
        try:
            bearing = float(item["bearing_deg"])
            width = float(item.get("width_deg", 60.0))
        except (TypeError, ValueError):
            raise PlanningError("%s.threat_directions[%d] 角度必须是数字"
                                % (task.task_id, index))
        if not -360.0 <= bearing <= 720.0:
            raise PlanningError("%s.threat_directions[%d].bearing_deg 越界"
                                % (task.task_id, index))
        threats.append(dict(
            id=str(item.get("id") or "D%d" % (index + 1)),
            bearing_deg=bearing % 360.0,
            width_deg=max(0.0, min(360.0, width)),
        ))
    return threats


def hld_key_point(task: Task) -> Optional[Point]:
    """要点：``target.key_point`` / ``point`` / ``defense_area`` 重心。"""
    point = task_point(task, ("key_point", "point"))
    if point is not None:
        return point
    area = task_polygon(task, ("defense_area", "area"))
    if area is not None:
        return polygon_centroid(area)
    return None


def hld_positions(task: Task) -> List[Dict[str, Any]]:
    """阵位清单：``[{id, point, facing_deg, min_units}]``。

    规划层与执行层共用这一份（执行层通过 ``_behavior.positions`` 拿到同样的
    点与朝向）。顺序：4.1 ``params.positions`` → 旧样例 ``defense_positions``
    → 按威胁方向在要点外布点 → 要点本身一个阵位。
    """
    import containment_geom as geom

    key_point = hld_key_point(task)
    threats = _hld_threats(task)
    raw = task.params.get("positions")
    legacy = task.params.get("defense_positions",
                             task.target.get("defense_positions"))
    if raw is None and legacy is not None:
        raw = legacy
        dict_form = False
    else:
        dict_form = True
    positions: List[Dict[str, Any]] = []
    if raw is not None:
        if not isinstance(raw, (list, tuple)) or not raw:
            raise PlanningError("%s.positions 不能为空" % task.task_id)
        for index, item in enumerate(raw):
            if isinstance(item, dict):
                if "point" not in item:
                    raise PlanningError("%s.positions[%d] 必须给出 point"
                                        % (task.task_id, index))
                point = as_point(item["point"])
                position_id = str(item.get("id") or "P%d" % (index + 1))
                facing = item.get("facing_deg")
                min_units = item.get("min_units", 1)
            else:
                point = as_point(item)
                position_id = "P%d" % (index + 1)
                facing = None
                min_units = 1
            if facing is None:
                # 朝向缺省按"要点 → 阵位"的方位：面朝威胁来向、背靠要点。
                facing = (geom.facing_of(point, key_point)
                          if key_point is not None else 0.0)
            try:
                facing = float(facing) % 360.0
                min_units = max(0, int(min_units))
            except (TypeError, ValueError):
                raise PlanningError("%s.positions[%d] facing_deg/min_units 非数字"
                                    % (task.task_id, index))
            positions.append(dict(id=position_id, point=[float(point[0]),
                                                         float(point[1])],
                                  facing_deg=facing, min_units=min_units))
        return positions
    if key_point is None:
        return []
    radius = float(task.params.get("post_radius_m", 30.0))
    if threats:
        bearings = [item["bearing_deg"] for item in threats]
        for index, point in enumerate(geom.threat_posts(key_point, bearings,
                                                        radius)):
            threat = threats[index]
            positions.append(dict(
                id="P%d" % (index + 1),
                point=[float(point[0]), float(point[1])],
                facing_deg=float(threat["bearing_deg"]) % 360.0,
                min_units=1))
        return positions
    return [dict(id="P1", point=[float(key_point[0]), float(key_point[1])],
                 facing_deg=0.0, min_units=1)]


def _hld_role_counts(task: Task, position_count: int) -> Dict[str, int]:
    """各路席位台数；未给 ``roles`` 时按"阵位全员 + 无预备队"配。"""
    raw = task.params.get("roles")
    if isinstance(raw, dict) and raw:
        counts = {}
        for key in HLD_ROLE_KEYS:
            value = raw.get(key, 0)
            if isinstance(value, bool) or not isinstance(value, (int, float)):
                raise PlanningError("%s.roles.%s 必须是整数" % (task.task_id, key))
            counts[key] = max(0, int(value))
        unknown = [k for k in raw if k not in HLD_ROLE_KEYS]
        if unknown:
            raise PlanningError("%s.roles 含未知角色 %s（可选 %s）"
                                % (task.task_id, unknown, "/".join(HLD_ROLE_KEYS)))
        counts["post"] = min(counts["post"], position_count) or min(1, position_count)
        if sum(counts.values()) <= 0:
            raise PlanningError("%s.roles 台数合计必须大于 0" % task.task_id)
        return counts
    return dict(post=position_count, reserve=0, support=0, relay=0, air=0)


def _crop_hld_roles(counts: Dict[str, int], limit: int) -> Dict[str, int]:
    """按 ``support → relay → reserve → post`` 裁到兵力上限；阵位至少留 1 个。"""
    for key in HLD_CROP_ORDER:
        while counts[key] > 0 and sum(counts.values()) > limit:
            counts[key] -= 1
    while sum(counts.values()) > limit and counts["post"] > 1:
        counts["post"] -= 1
    return counts


def _widest_gap_bearing(threats: Sequence[Dict[str, Any]]) -> float:
    """威胁方向之间最大空隙的中分方位（环形威胁下放预备队用）。"""
    bearings = sorted(float(item.get("bearing_deg", 0.0)) % 360.0
                      for item in threats)
    if not bearings:
        return 180.0
    if len(bearings) == 1:
        return (bearings[0] + 180.0) % 360.0
    best_start, best_gap = bearings[-1], 0.0
    for index, bearing in enumerate(bearings):
        prev = bearings[index - 1] if index else bearings[-1] - 360.0
        gap = bearing - prev
        if gap > best_gap:
            best_gap, best_start = gap, prev
    return (best_start + best_gap / 2.0) % 360.0


def hld_stations(task: Task, key_point: Optional[Point] = None,
                 positions: Optional[Sequence[Dict[str, Any]]] = None
                 ) -> Dict[str, Any]:
    """预备队/支援/中继的位置：由威胁方向与要点推出，或用 4.1 给定点。

    返回 ``{reserve: [x, y], support: [[x, y], ...], relay: [x, y]}``。
    规划层用它摆槽位，运行层把它塞进 ``_behavior.stations``，执行层据此站位
    ——三处用同一组坐标，不再各算一份。都没有时全部回落到要点本身：宁可
    "都在要点上"，也不要凭空编一个后方坐标。
    """
    import containment_geom as geom

    if key_point is None:
        key_point = hld_key_point(task)
    if positions is None:
        positions = hld_positions(task)
    anchor = ([float(key_point[0]), float(key_point[1])]
              if key_point is not None
              else ([float(positions[0]["point"][0]),
                     float(positions[0]["point"][1])] if positions
                    else [0.0, 0.0]))
    threats = _hld_threats(task)
    standoff = task.params.get("reserve_standoff_m")
    standoff = (max(10.0, float(standoff)) if standoff is not None
                else max(10.0, float(task.params.get("post_radius_m", 30.0))))
    if len(threats) >= 3:
        # 环形威胁（≥3 个方向）没有"背后"可言：按方位角平均会把预备队摆到
        # 某个扇区里，接替/增援都要横穿阵地。改为放在要点近旁、威胁扇区之间
        # 最大空隙的方向上——四向都能就近增援，也不与阵位抢道。
        base_bearing = _widest_gap_bearing(threats)
        reserve_standoff = standoff * 0.5
    else:
        mean = (sum(item["bearing_deg"] for item in threats) / len(threats)
                if threats else 180.0)
        base_bearing = (mean + 180.0) % 360.0
        reserve_standoff = standoff
    reserve_point = task.params.get("reserve_point")
    if reserve_point is not None:
        reserve_point = list(as_point(reserve_point))
    else:
        vec = geom.compass_vector(base_bearing)
        reserve_point = [anchor[0] + vec[0] * reserve_standoff,
                         anchor[1] + vec[1] * reserve_standoff]

    roles = task.params.get("roles")
    support_roles = int(roles.get("support") or 0) if isinstance(roles, dict) else 0
    support_raw = task.params.get("support_points")
    support_points: List[List[float]] = []
    if isinstance(support_raw, (list, tuple)) and support_raw:
        support_points = [list(as_point(p)) for p in support_raw]
    elif support_roles:
        # 未给支援位时，在预备队左右各偏 40° 摆开，避免与预备队重叠。
        for offset in (40.0, -40.0, 0.0):
            vec = geom.compass_vector((base_bearing + offset) % 360.0)
            support_points.append([anchor[0] + vec[0] * standoff * 0.8,
                                   anchor[1] + vec[1] * standoff * 0.8])

    relay_raw = task.params.get("relay_point")
    relay_point = (list(as_point(relay_raw)) if relay_raw is not None
                   else list(anchor))
    result = dict(reserve=[round(v, 3) for v in reserve_point],
                support=[[round(v, 3) for v in p] for p in support_points],
                relay=[round(v, 3) for v in relay_point])
    mix = task.params.get('platform_mix') or {}
    reserve_count = int(roles.get('reserve') or 0) if isinstance(roles, dict) else 0
    if isinstance(mix, dict) and mix.get('mode') == 'quota' and reserve_count > 1:
        # Multiple devices cannot occupy one standby point. Keep the authored
        # anchor and allocate separate parking berths with the largest ground
        # footprint; random placement validates all of these derived points.
        from motion_contract import envelope
        ground = [kind for kind in mix.get('classes') or [] if kind in ('UGV','TANK')]
        spacing = 2*max((envelope(kind)['footprint_radius_m'] for kind in ground),default=3.0)+1
        occupied = [list(position['point']) for position in positions]
        slots = []
        for ring in range(reserve_count+2):
            candidates = [reserve_point] if ring == 0 else [
                [reserve_point[0]+spacing*ring*math.cos(i*math.pi/(4*ring)),
                 reserve_point[1]+spacing*ring*math.sin(i*math.pi/(4*ring))]
                for i in range(8*ring)]
            for point in candidates:
                if all(math.dist(point,old) >= spacing-1e-6 for old in occupied+slots):
                    slots.append([round(v,6) for v in point])
                    if len(slots) == reserve_count:
                        break
            if len(slots) == reserve_count:
                break
        if len(slots) != reserve_count:
            raise PlanningError('%s 无法展开独立等候席位' % task.task_id)
        result['reserve_slots'] = slots
    return result


def _decompose_hld(task: Task, platforms: Sequence[Platform]) -> List[Subtask]:
    """T-HLD 分解：阵位 + 预备队 + 支援 + 中继（1028 §2.5）。

    与旧版"只按 defense_positions 摆点"的差别：
      * 阵位语义升到 4.1 ``params.positions``（``{id, point, facing_deg,
        min_units}``），角色写 ``Subtask.role`` / ``Assignment.role``
        （``post:P1`` / ``reserve:standby`` / ``support:S1`` / ``relay:standby``）；
      * 目标点仍写 4.2 契约里的 ``{"point": [x, y]}``，不往 target 里塞私有字段；
      * 兵力上限裁剪顺序固定为 ``support → relay → reserve → post``：阵位最后裁，
        否则会出现"上限裁完没人守要点"；
      * 阵位几何与朝向由 ``containment_geom`` 统一给出（与执行层同一套角度），
        不在分解器里另写一份；
      * 旧样例（只给 ``defense_positions``）仍按点列分解，槽位数不变，只是补上
        角色与朝向，历史语义不回退。
    """
    duration = float(task.params.get("hold_duration_s",
                                     task.params.get("duration_s", 600.0)))
    if duration <= 0:
        raise PlanningError("%s.duration_s 必须大于 0" % task.task_id)
    coordination = _coordination(task)
    key_point = hld_key_point(task)
    positions = hld_positions(task)
    if not positions:
        raise PlanningError("%s（T-HLD）缺少 key_point / defense_area / positions"
                            % task.task_id)
    counts = _hld_role_counts(task, len(positions))
    if task.max_units is not None:
        _crop_hld_roles(counts, max(1, int(task.max_units)))
    stations = hld_stations(task, key_point, positions)
    reserve_point = stations["reserve"]
    support_points = stations["support"]
    relay_point = stations["relay"]

    items: List[Tuple[Dict[str, Any], str]] = []
    for index, position in enumerate(positions[:counts["post"]]):
        items.append(({"point": [float(position["point"][0]),
                                 float(position["point"][1])]},
                      "post:%s" % position["id"]))
    for index in range(counts["reserve"]):
        slots = stations.get('reserve_slots')
        point = slots[index] if slots else reserve_point
        role = 'reserve:R%d' % (index+1) if slots else 'reserve:standby'
        items.append(({"point": [float(point[0]), float(point[1])]}, role))
    for index in range(counts["support"]):
        point = support_points[index % len(support_points)] if support_points \
            else reserve_point
        items.append(({"point": [float(point[0]), float(point[1])]},
                      "support:S%d" % (index + 1)))
    for _ in range(counts["relay"]):
        items.append(({"point": [float(relay_point[0]),
                                 float(relay_point[1])]}, "relay:standby"))

    # 空中观察席（防空/对空警戒）：绕要点上空定高盘旋。席位固定到 4.1 的
    # air_unit，能力按 air_capabilities 单独要求——空中席位不能用地面平台的
    # HLD 门槛去凑，地面平台也没有高度层，飞不上去。
    air_caps = task.params.get("air_capabilities") or {"RCN": 2}
    air_unit = task.params.get("air_unit")
    air_count = int(counts.get("air") or 0)
    for _ in range(air_count):
        items.append(({"point": [float(key_point[0]), float(key_point[1])]},
                      "air:watch"))

    if not items:
        raise PlanningError("%s（T-HLD）分解后没有阵位" % task.task_id)
    subtasks = []
    for index, (target, role) in enumerate(items):
        subtask = _make_subtask(task, index + 1, target, duration,
                                coordination=coordination)
        subtask.role = role
        if role.startswith("air:"):
            subtask.required_capabilities = dict(air_caps)
            subtask.required_domain = "air"
            if air_unit:
                subtask.preferred_unit = str(air_unit)
        subtasks.append(subtask)
    return subtasks


def _asl_ring_point(center: Point, radius: float, angle: float) -> Point:
    return (float(center[0]) + float(radius) * math.cos(angle),
            float(center[1]) + float(radius) * math.sin(angle))


def _decompose_asl(task: Task, platforms: Sequence[Platform]) -> List[Subtask]:
    """T-ASL：按侦察 / 突击 / 评估三类角色拆槽位。

    - 侦察席在观察位，先到位；突击席依赖侦察席完成（指示后才发起冲击）；
    - 突击席按 ``assault_units`` 数量围绕目标均匀展开，带载荷下限；
    - 评估席前出评估观察位，与突击同时段机动，不等待突击结束；
    - 显式 ``scout_unit`` / ``assessor_unit`` 时把该槽位固定到指定平台。
    打击动作、弹药与效果判定不在本层，由执行层行为与评估接口接管。
    """
    params = task.params
    site = target_point(task.target)
    duration = float(params.get("duration_s", 140.0))
    if duration <= 0:
        raise PlanningError("%s.duration_s 必须大于 0" % task.task_id)

    scout = params.get("scout") or {"count": 1, "capabilities": {"RCN": 2},
                                    "unit": params.get("scout_unit")}
    assessor = params.get("assessor") or {"count": 1, "capabilities": {"RCN": 1},
                                          "unit": params.get("assessor_unit")}
    scout_count = int(scout.get("count", 1))
    assessor_count = int(assessor.get("count", 1))
    assault_units = int(params.get("assault_units")
                        or max(1, int(task.min_units) - scout_count - assessor_count))
    payload_required = float(params.get("payload_required", 4.0))
    objective_radius = float(params.get("objective_radius", 14.0))
    observe_radius = float(params.get("observe_radius", 25.0))
    observe_angle = float(params.get("observe_angle", 0.0))
    scout_duration = float(params.get("scout_duration_s", 10.0))
    assess_duration = float(params.get("assess_duration_s", 10.0))

    observation = _asl_ring_point(site, observe_radius, observe_angle)
    assessment_post = params.get("assessment_post")
    if assessment_post is None:
        assessment_post = _asl_ring_point(site, observe_radius, math.pi / 2.0)
    assessment_post = (float(assessment_post[0]), float(assessment_post[1]))

    items: List[Subtask] = []
    scout_ids: List[str] = []
    index = 1
    for _ in range(scout_count):
        subtask = _make_subtask(task, index, {"point": list(observation)},
                                scout_duration, coordination=_coordination(task))
        subtask.role = "scout"
        subtask.required_capabilities = dict(scout.get("capabilities") or {})
        if scout_count == 1 and scout.get("unit"):
            subtask.preferred_unit = str(scout["unit"])
        items.append(subtask)
        scout_ids.append(subtask.subtask_id)
        index += 1

    for i in range(assault_units):
        angle = 2.0 * math.pi * i / max(1, assault_units)
        target = _asl_ring_point(site, objective_radius, angle)
        subtask = _make_subtask(
            task, index, {"point": list(target)}, duration,
            coordination=list(dict.fromkeys(_coordination(task)
                                            + ["simultaneous_arrival"])))
        subtask.role = "assault"
        subtask.min_payload = payload_required
        subtask.depends_on = list(scout_ids)
        items.append(subtask)
        index += 1

    for _ in range(assessor_count):
        subtask = _make_subtask(task, index, {"point": list(assessment_post)},
                                assess_duration, coordination=_coordination(task))
        subtask.role = "assessor"
        subtask.required_capabilities = dict(assessor.get("capabilities") or {})
        if assessor_count == 1 and assessor.get("unit"):
            subtask.preferred_unit = str(assessor["unit"])
        items.append(subtask)
        index += 1

    if not items:
        raise PlanningError("%s（T-ASL）没有可执行席位" % task.task_id)
    return items


_DECOMPOSERS = {
    "T-RCN": _decompose_rcn,
    "T-SEC": _decompose_sec,
    "T-PTL": _decompose_ptl,
    "T-HLD": _decompose_hld,
    "T-ASL": _decompose_asl,
}


def _apply_slots(task: Task, items: List[Subtask]) -> List[Subtask]:
    """``params.slots``：把单点作业扩成多平台同点作业（仅运行适配器用）。

    4.1 原生的兵力数量靠区域/路线拆分或多阵位表达；基座 v2 的 crew 语义是
    “N 台平台合作同一作业”。从 v2 场景导入时用 slots 显式表达，避免凭空
    造出多个不同阵位。4.1 原生输入不会带这个参数。
    """
    slots = task.params.get("slots")
    if not isinstance(slots, int) or slots <= 1 or len(items) != 1:
        return items
    template = items[0]
    result = []
    for index in range(1, slots + 1):
        item = copy.deepcopy(template)
        item.subtask_id = "%s-S%d" % (task.task_id, index)
        item.index = index
        if "simultaneous_arrival" not in item.coordination:
            item.coordination = list(item.coordination) + ["simultaneous_arrival"]
        result.append(item)
    return result


def _apply_platform_mix(task: Task, items: List[Subtask],
                        platforms: Sequence[Platform] = ()) -> List[Subtask]:
    """Apply balanced rotation or per-class minimum quotas to free seats."""
    mix = task.params.get('platform_mix')
    if not mix:
        return items
    if isinstance(mix, dict):
        classes = mix.get('classes')
        mode = mix.get('mode', 'balanced')
    else:
        classes = mix
        mode = 'balanced'
    if mode not in ('balanced', 'quota'):
        raise PlanningError('%s.platform_mix.mode 仅支持 balanced/quota'
                            % task.task_id)
    if (not isinstance(classes, list) or not classes
            or any(not isinstance(kind, str) or kind not in CLASS_RANGES
                   for kind in classes)):
        raise PlanningError('%s.platform_mix.classes 包含无效平台种类'
                            % task.task_id)
    classes = list(dict.fromkeys(classes))
    free = [item for item in items if not item.pinned_unit
            and not item.pinned_class]
    if mode == 'balanced':
        for index, item in enumerate(free):
            item.pinned_class = classes[index % len(classes)]
        return items

    min_each = mix.get('min_each')
    required=mix.get('counts')
    if required is not None:
        if (not isinstance(required,dict) or set(required)!=set(classes)
                or any(type(n) is not int or n<1 for n in required.values())):
            raise PlanningError('%s.platform_mix.counts 须逐类给出正整数' % task.task_id)
    else:
        if type(min_each) is not int or min_each<1:
            raise PlanningError('%s.platform_mix.min_each 必须是正整数' % task.task_id)
        required={kind:min_each for kind in classes}

    def class_fits(item: Subtask, kind: str, *, ready_only=False) -> bool:
        if item.required_domain == 'air' and kind not in ('PLANE', 'QUAV'):
            return False
        if item.required_domain == 'ground' and kind not in ('UGV', 'TANK'):
            return False
        if platforms:
            from .gate import has_capabilities, sensor_ok, motion_ok
            return any(
                platform.platform_class == kind
                and (not ready_only or platform.status == 'READY')
                and has_capabilities(platform, item.required_capabilities)
                and platform.payload + 1e-6 >= item.min_payload
                and platform.payload_kg + 1e-6 >= item.payload_required_kg
                and platform.endurance_s + 1e-6 >= item.endurance_required_s
                and sensor_ok(platform, item.sensor_required)[0]
                and motion_ok(platform, item.motion_required)[0]
                for platform in platforms)
        return True

    counts = {kind: 0 for kind in classes}
    platform_map = {platform.unit_id: platform for platform in platforms}
    for item in items:
        fixed_kind = item.pinned_class
        if not fixed_kind and item.pinned_unit in platform_map:
            fixed_kind = platform_map[item.pinned_unit].platform_class
        if fixed_kind:
            if fixed_kind in counts:
                counts[fixed_kind] += 1
            if not class_fits(item, fixed_kind):
                raise PlanningError(
                    '%s.%s 的 %s 类固定平台不满足域与能力约束'
                    % (task.task_id, item.subtask_id, fixed_kind))

    remaining_required = []
    for kind in classes:
        remaining_required.extend([kind]*required[kind])
    for kind in classes:
        for _ in range(min(counts[kind], required[kind])):
            remaining_required.remove(kind)
    if len(remaining_required) > len(free):
        raise PlanningError(
            '%s.platform_mix 要求 %d 个自由席位，实际只有 %d 个'
            % (task.task_id, len(remaining_required), len(free)))

    # Assign scarce role/class combinations first through a complete matching.
    # A greedy rotation can consume all observation roles with ground classes
    # and leave only payload-requiring roles for quadrotors.
    from .assignment import hungarian
    impossible = 1e9
    # A class may have the right capability only on an OFFLINE member. The
    # old status-blind rotation could bind that class to a scarce role while
    # READY members supported a different, complete role/class matching.
    # Prefer available matches without deleting structural seats: an all-busy
    # or unavailable roster must retain its quota and concrete rejection codes.
    unavailable_cost = len(free)**2 + 1
    matrix = [[(abs(index-row) + (0 if class_fits(item, kind, ready_only=True)
                                else unavailable_cost))
               if class_fits(item, kind) else impossible
               for index, item in enumerate(free)]
              for row, kind in enumerate(remaining_required)]
    pairs = hungarian(matrix)
    if len(pairs) != len(remaining_required) or any(
            matrix[row][col] >= impossible for row, col in pairs):
        missing = next((remaining_required[row] for row, col in pairs
                        if matrix[row][col] >= impossible), '配额')
        raise PlanningError(
            '%s.platform_mix 无法为 %s 类找到满足域、能力与载荷约束的完整席位'
            % (task.task_id, missing))
    matched = []
    for row, col in pairs:
        kind = remaining_required[row]
        match = free[col]
        if not class_fits(match, kind):
            raise PlanningError(
                '%s.platform_mix 无法为 %s 类找到满足域约束的席位'
                % (task.task_id, kind))
        match.pinned_class = kind
        counts[kind] += 1
        matched.append(match)
    free = [item for item in free if item not in matched]

    for index, item in enumerate(free):
        eligible = [kind for kind in classes if class_fits(item, kind)]
        if eligible:
            item.pinned_class = eligible[index % len(eligible)]
    if task.task_type != 'T-ASL':
        # Quotas count distinct participating platforms. A complete group
        # match prevents sequential slots from reusing one device several
        # times while claiming a sixteen-platform crew.
        for item in items:
            if 'simultaneous_arrival' not in item.coordination:
                item.coordination = list(item.coordination)+['simultaneous_arrival']
    return items


def decompose(scenario: Scenario) -> List[Subtask]:
    subtasks = []
    by_task = {}
    from .scene_tasks import managed_ids
    managed = managed_ids(scenario.meta)
    for task in scenario.tasks:
        if task.task_id in managed:
            link = scenario.meta['dual_team']['bindings'][task.task_id]
            units = {100+p.robot_id:p.unit_id for p in scenario.platforms}
            units.update({r['car_id']: f"red:{r['car_id']}" for r in scenario.meta['dual_team']['red_units']})
            items = []
            for index, cid in enumerate(link['members'], 1):
                item = _make_subtask(task,index,task.target,task.params.get('hold_duration_s',task.params.get('duration_s',120)))
                item.subtask_id = f'{task.task_id}-C{cid}'
                item.pinned_unit = units[cid]
                item.role = 'scene:' + str(cid)
                items.append(item)
            by_task[task.task_id] = items
            subtasks.extend(items)
            continue
        decomposer = _DECOMPOSERS.get(task.task_type)
        if decomposer is None:
            raise PlanningError("未知任务类型: %s" % task.task_type)
        items = decomposer(task, scenario.platforms)
        items = _apply_slots(task, items)
        pins = task.params.get('_slot_units', {})
        if not isinstance(pins, dict):
            raise PlanningError('%s 的平台锁定配置无效' % task.task_id)
        keys = slot_keys(items)
        if pins.keys() - set(keys):
            raise PlanningError('%s 的席位已经变化，请重新试算并选择平台' % task.task_id)
        if pins:
            for key, item in zip(keys, items):
                if key in pins:
                    unit = pins[key]
                    if isinstance(unit, dict) and set(unit) == {'platform_class'}:
                        platform_class = unit['platform_class']
                        if not isinstance(platform_class, str) or platform_class not in CLASS_RANGES:
                            raise PlanningError('%s 的席位平台种类无效' % task.task_id)
                        item.pinned_unit = ""
                        item.pinned_class = platform_class
                        continue
                    if unit is not None and (not isinstance(unit, str) or not unit):
                        raise PlanningError('%s 的平台编号无效' % task.task_id)
                    item.pinned_unit = unit
            locked = [item.pinned_unit for item in items if item.pinned_unit]
            if len(set(locked)) != len(locked):
                raise PlanningError('%s 的各席位须使用不同的平台' % task.task_id)
        items = _apply_platform_mix(task, items, scenario.platforms)
        if not items:
            raise PlanningError("%s 分解后没有子任务" % task.task_id)
        from .ground_targets import project_ground_targets
        items = project_ground_targets(scenario, items)
        from .task_access import project_task_access
        items = project_task_access(scenario,items)
        subtasks.extend(items)
        by_task[task.task_id] = items

    for task in scenario.tasks:
        dep_subtask_ids = []
        for dep_task_id in task.depends_on:
            dep_items = by_task.get(dep_task_id)
            if not dep_items:
                raise PlanningError("%s 依赖的任务 %s 没有子任务"
                                    % (task.task_id, dep_task_id))
            dep_subtask_ids.extend(s.subtask_id for s in dep_items)
        if dep_subtask_ids:
            for subtask in by_task[task.task_id]:
                # Task-level gates add to, rather than replace, dependencies
                # that the task template already expressed between its own
                # subtasks (for example scout -> assault in T-ASL).  Replacing
                # the list would let an externally gated assault slot start
                # before its organic scouts.
                subtask.depends_on = list(dict.fromkeys(
                    list(subtask.depends_on) + dep_subtask_ids))
    return subtasks


def slot_keys(items):
    counts = {}
    keys = []
    for item in items:
        role = item.role or 'slot'
        counts[role] = counts.get(role, 0) + 1
        keys.append('%s/%d' % (role, counts[role]))
    return keys


def task_target_points(task: Task) -> List[Point]:
    return target_points(task.target)
