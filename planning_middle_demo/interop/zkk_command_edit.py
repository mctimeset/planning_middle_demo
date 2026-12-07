# -*- coding: utf-8 -*-
"""11_safe §2 人工 ZKK 命令 → 工作台“编辑配置”草稿 + 重规划输入。

命令报文只有“命令名称 / 参数类型标识 / 命令类型 / 受令装备 / 目标”五个业务
字段，工作台编辑配置却是“任务配置 / 平台配置 / 红方目标配置”三块结构。本
模块只做这一层对接：把命令翻译成与界面保存完全相同的编辑草稿（4.1 任务消息
+ 编成表 + 红方目标列表 + 运行请求），后续校验、规划、执行、归档仍走
``desktop_workflow.validate_draft`` 与工作台 worker，不新增规划规则。

三块配置的来源：

  任务配置     ``commandType.type`` → 五类任务之一（映射表在
               ``config/platform_link.json`` 的 ``manual_command.type_map``）；
               目标几何取 ``params.point`` / ``params.region``；
               席位数量取 ``commandIds`` 的台数。
  平台配置     ``commandIds`` 是 22_need 的 CarID，按编成表 ``car_id`` 或
               “阵营×100+机器人编号”换算成 ``unit_id``；受令装备置为可用，
               并用 ``params._slot_units`` 固定到具体席位（与界面“试算平台”
               写回的是同一字段）。
  红方目标配置  ``params.targetId`` → 任务的红方目标条目（突击点 / 闯入目标 /
               观察目标 / 跟踪目标），由 ``workbench_target_editor.apply_targets``
               写回任务参数，与界面保存路径一致。

坐标统一使用地图世界米制坐标，输入数值直接用于任务与路径规划。
"""
from __future__ import annotations

from copy import deepcopy
import json
import math
import re
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence, Tuple

from .console_api import (_fail, _is_number, _number, _polygon_centroid,
                          _now_iso, parse_manual_command, top_task_object)
from .errors import WireError
from .geometry import point_in_polygon
from .message import parse_message, target_point, target_z
from .platform_protocol import PlatformLinkConfig

ROOT = Path(__file__).resolve().parents[1]
REPORT_FORMAT = "zkk-command-replan/v1"
# 11_safe 表 2 的命令类型（1~6）；中文名只用于报告与任务描述。
COMMAND_TYPE_LABELS = {1: "侦察", 2: "巡逻", 3: "驻守", 4: "掩护",
                       5: "JHH", 6: "ZLL"}
COMMAND_INDEX_LABELS = {0: "掩护/JHH", 1: "驻守/ZLL", 2: "侦察/巡逻"}
TASK_KIND_LABELS = {"T-RCN": "协同侦察", "T-SEC": "区域封控", "T-PTL": "巡逻警戒",
                    "T-HLD": "要点坚守", "T-ASL": "机动突击"}
# 命令名称里没有可用拉丁字符时的任务编号后缀（中文命令名仍写进描述）。
TYPE_TOKENS = {1: "RCN", 2: "PTL", 3: "HLD", 4: "SEC", 5: "JHH", 6: "ZLL"}
# 命令类型 → 任务类型 / 目标形状 / 本地模板；可在
# ``config/platform_link.json`` 的 ``manual_command.type_map`` 整体替换。
DEFAULT_TYPE_MAP = {
    "1": dict(task_type="T-RCN", target_kind="area", demo="crossroad_recon",
              goal_name="人工侦察", duration_s=180.0),
    "2": dict(task_type="T-PTL", target_kind="patrol_area", demo="area_patrol",
              goal_name="人工巡逻", duration_s=240.0),
    "3": dict(task_type="T-HLD", target_kind="key_point", demo="key_point_hold",
              goal_name="人工驻守", duration_s=200.0, seat_radius_m=14.0),
    "4": dict(task_type="T-SEC", target_kind="defense_area",
              demo="area_containment", goal_name="人工掩护", duration_s=240.0,
              area_radius_m=45.0, target_slot="intruder"),
    "5": dict(task_type="T-ASL", target_kind="point", demo="asl_junction",
              goal_name="人工JHH", duration_s=200.0, area_radius_m=40.0,
              target_slot="assault"),
    "6": dict(task_type="T-HLD", target_kind="key_point", demo="key_point_hold",
              goal_name="人工ZLL", duration_s=200.0, seat_radius_m=14.0),
}
AIR_CLASSES = ("FWUAV", "PLANE", "QUAV")


# ---------------------------------------------------------------------------
# 报文解码与命令口径兼容
# ---------------------------------------------------------------------------
def command_object(payload: Any) -> Dict[str, Any]:
    """接受 dict / JSON 字符串 / UTF-8 字节，拒绝任何可执行文本。"""
    return top_task_object(payload)


def _strip_keys(value: Any) -> Any:
    if isinstance(value, dict):
        return {str(key).strip(): _strip_keys(item)
                for key, item in value.items()}
    if isinstance(value, list):
        return [_strip_keys(item) for item in value]
    return value


def _repair_command(envelope: Dict[str, Any],
                    config: PlatformLinkConfig) -> Optional[Dict[str, Any]]:
    """11_safe 示例报文与字段表不一致时的显式兜底，不静默改口径。

    原文表 2 规定 ``index`` 为 0/1/2、``type`` 为 1~6，但同一文档的样例写成
    ``{"comandType": {" text ": "JHH", "index": 6, "type": 0}}``（键名少一个
    m、键名带空格、index/type 与字段表相反）。这里按“命令名称 → 命令类型 →
    参数类型标识”的顺序补齐，并把修复过程写进报告；无法自洽的报文仍拒绝。
    """
    repaired = _strip_keys(deepcopy(envelope))
    if "commandType" not in repaired:
        for alias in ("comandType", "commandtype", "CommandType"):
            if isinstance(repaired.get(alias), dict):
                repaired["commandType"] = repaired.pop(alias)
                break
    if "commandIds" not in repaired:
        for alias in ("commandids", "CommandIds"):
            if isinstance(repaired.get(alias), list):
                repaired["commandIds"] = repaired.pop(alias)
                break
    if "params" not in repaired:
        for alias in ("Params", "param"):
            if isinstance(repaired.get(alias), dict):
                repaired["params"] = repaired.pop(alias)
                break
    ctype = repaired.get("commandType")
    if not isinstance(ctype, dict):
        return None
    notes: Dict[str, Any] = {}
    labels = {str(key).strip().upper(): int(key)
              for key in (config.get("manual_command.type_labels") or {})}
    labels.update({name.upper(): code
                   for code, name in COMMAND_TYPE_LABELS.items()})
    text = ctype.get("text")
    type_code = ctype.get("type")
    index = ctype.get("index")
    if not (_is_number(type_code) and int(type_code) in COMMAND_TYPE_LABELS):
        resolved = labels.get(str(text or "").strip().upper())
        if resolved is None:
            return None
        notes["type"] = "type=%r 不在 1~6，按 commandType.text=%r 取 %d" % (
            type_code, text, resolved)
        ctype["type"] = resolved
        type_code = resolved
    if not (_is_number(index) and int(index) in COMMAND_INDEX_LABELS):
        allowed = config.get("manual_command.index_to_types") or {}
        candidates = [int(key) for key, values in allowed.items()
                      if int(type_code) in [int(v) for v in values]]
        if len(candidates) != 1:
            return None
        notes["index"] = "index=%r 不在 0~2，按 type=%d 取 %d" % (
            index, int(type_code), candidates[0])
        ctype["index"] = candidates[0]
    ids = repaired.get("commandIds")
    if isinstance(ids, list) and any(isinstance(item, str) for item in ids):
        try:
            repaired["commandIds"] = [int(str(item).strip()) for item in ids]
        except (TypeError, ValueError):
            return None
        notes["commandIds"] = "commandIds 中的数字字符串已转为整数"
    if not notes:
        return None
    notes["source"] = "11_safe 样例与字段表的差异按命令名称/类型回退补齐"
    return dict(payload=repaired, notes=notes)


def parse_command(payload: Any, config: Optional[PlatformLinkConfig] = None
                  ) -> Tuple[Any, Optional[Dict[str, Any]]]:
    """严格口径优先；仅在示例与字段表冲突时用显式兜底并留痕。"""
    config = config or PlatformLinkConfig.load()
    envelope = command_object(payload)
    try:
        return parse_manual_command(envelope, config), None
    except WireError:
        repaired = _repair_command(envelope, config)
        if repaired is None:
            raise
        return (parse_manual_command(repaired["payload"], config),
                repaired["notes"])


# ---------------------------------------------------------------------------
# 几何
# ---------------------------------------------------------------------------
def _polygon_area(points: Sequence[Sequence[float]]) -> float:
    area = 0.0
    for index, point in enumerate(points):
        nxt = points[(index + 1) % len(points)]
        area += float(point[0]) * float(nxt[1]) - float(nxt[0]) * float(nxt[1])
    return abs(area) * 0.5


def _dedupe(points: Sequence[Sequence[float]]) -> List[List[float]]:
    out: List[List[float]] = []
    for point in points:
        item = [float(point[0]), float(point[1])]
        if len(point) > 2:
            item.append(float(point[2]))
        if not out or item != out[-1]:
            out.append(item)
    if len(out) > 1 and out[0] == out[-1]:
        out.pop()
    return out


def _square(center: Sequence[float], radius: float) -> List[List[float]]:
    x, y = float(center[0]), float(center[1])
    z = float(center[2]) if len(center) > 2 else 0.0
    return [[x - radius, y - radius, z], [x + radius, y - radius, z],
            [x + radius, y + radius, z], [x - radius, y + radius, z]]


def _ring(center: Sequence[float], radius: float, count: int) -> List[List[float]]:
    x, y = float(center[0]), float(center[1])
    z = float(center[2]) if len(center) > 2 else 0.0
    if count <= 1:
        return [[x,y,z]]
    return [[round(x + radius * math.cos(2.0 * math.pi * i / count), 3),
             round(y + radius * math.sin(2.0 * math.pi * i / count), 3), z]
            for i in range(count)]


def _inside_points(polygon: Sequence[Sequence[float]], count: int
                   ) -> List[List[float]]:
    """在多边形内部生成互异点（侦察起点、巡逻检查点都必须落在区域里）。"""
    xs = [float(point[0]) for point in polygon]
    ys = [float(point[1]) for point in polygon]
    span = max(max(xs) - min(xs), max(ys) - min(ys))
    center = _polygon_centroid([{"x": float(p[0]), "y": float(p[1])}
                               for p in polygon])
    z = (sum(float(p[2]) for p in polygon if len(p) > 2)
         / float(sum(1 for p in polygon if len(p) > 2))
         if any(len(p) > 2 for p in polygon) else 0.0)
    candidates: List[List[float]] = []
    steps = 9
    for iy in range(1, steps):
        for ix in range(1, steps):
            x = min(xs) + (max(xs) - min(xs)) * ix / steps
            y = min(ys) + (max(ys) - min(ys)) * iy / steps
            if point_in_polygon([x, y], [list(p) for p in polygon]):
                candidates.append([round(x, 3), round(y, 3), z])
    candidates.sort(key=lambda p: (math.hypot(p[0] - center[0], p[1] - center[1]),
                                   p[0], p[1]))
    chosen = candidates[:count]
    while len(chosen) < count:  # 极窄区域兜底：围绕重心微偏移
        index = len(chosen)
        angle = 2.0 * math.pi * index / max(1, count)
        radius = max(0.5, span * 0.05 * (1 + index // 8))
        chosen.append([round(center[0] + radius * math.cos(angle), 3),
                       round(center[1] + radius * math.sin(angle), 3), z])
    return chosen


# ---------------------------------------------------------------------------
# 地图世界坐标校验
# ---------------------------------------------------------------------------


def _world_point(point, coordinate_standard=None):
    from map_coordinates import point as checked
    return checked(point)




def _world_points(points: Sequence[Sequence[float]],
                  coordinate_standard: Dict[str, Any]) -> List[List[float]]:
    return [_world_point(point, coordinate_standard) for point in points]


# ---------------------------------------------------------------------------
# 配置映射表与基线
# ---------------------------------------------------------------------------
def type_mapping(config: PlatformLinkConfig, command_type: int) -> Dict[str, Any]:
    configured = config.get("manual_command.type_map.%d" % command_type)
    mapping = dict(DEFAULT_TYPE_MAP[str(int(command_type))])
    if isinstance(configured, dict):
        mapping.update({key: value for key, value in configured.items()
                        if value is not None})
    mapping["command_type"] = int(command_type)
    mapping["label"] = str(mapping.get("goal_name")
                           or COMMAND_TYPE_LABELS[int(command_type)])
    mapping["task_label"] = TASK_KIND_LABELS.get(
        str(mapping.get("task_type")), str(mapping.get("task_type")))
    mapping["window_margin_s"] = float(
        mapping.get("window_margin_s")
        or config.get("manual_command.window_margin_s")
        or config.get("goal_window_margin_s", 120.0) or 0.0)
    return mapping


def _load_demo(name: str) -> Tuple[Dict[str, Any], Dict[str, Any]]:
    message = json.loads((ROOT / "interop" / "scenarios" /
                          (name + ".message.json")).read_text("utf-8-sig"))
    formation = json.loads((ROOT / "interop" / "scenarios" /
                            (name + ".formation.json")).read_text("utf-8-sig"))
    return message, formation


def default_request(*, max_ticks: int) -> Dict[str, Any]:
    """与 /api/zkk/task 相同的本地演示运行参数（不接平台链路）。"""
    return dict(scenario="zkk_task", mode="normal", motion="real", avoid=True,
                behavior=True, effect_kind="damage", objective="makespan",
                planner="interop", map_id="overture_full", randomize_tasks=False,
                task_seed=1, reseed_on_run=False, live=False,
                max_ticks=int(max_ticks))


def template_base(mapping: Dict[str, Any]) -> Dict[str, Any]:
    """没有对局运行时的本地模板基线：编成表沿用同类演示，任务几何按命令。"""
    name = str(mapping["demo"])
    message, formation = _load_demo(name)
    from .demo_defaults import platform_runtime_inputs
    from .top_task_demo import prepare_formation
    from .workbench_defaults import load_defaults
    message, formation = platform_runtime_inputs(message, formation)
    formation, _ = prepare_formation(formation, load_defaults()['default_map'], place_default=True)
    message["tasks"] = []
    message["_meta"] = dict(message.get("_meta") or {})
    return dict(mode="template", run_id=None, scenario="zkk_task",
                template=name, message=message, formation=formation,
                request=None)


def tasks_of(message: Dict[str, Any]) -> List[Dict[str, Any]]:
    tasks = message.get("tasks")
    return tasks if isinstance(tasks, list) else []


def units_of(formation: Dict[str, Any]) -> List[Dict[str, Any]]:
    root = formation.get("formation") if isinstance(
        formation.get("formation"), dict) else formation
    units = root.get("units")
    return units if isinstance(units, list) else []


def car_id_of(unit: Dict[str, Any], config: PlatformLinkConfig,
              team_id: int = 1) -> int:
    """编成表平台 → 22_need CarID（显式 car_id 优先，否则按配置规则推导）。"""
    explicit = unit.get("car_id")
    if isinstance(explicit, int) and not isinstance(explicit, bool):
        return explicit
    robot = unit.get("robot_id")
    if not _is_number(robot):
        return 0
    try:
        return int(config.derive_car_id(team_id, int(robot)))
    except WireError:
        return 0


def unit_index(formation: Dict[str, Any], config: PlatformLinkConfig,
               team_id: int = 1) -> Dict[int, Dict[str, Any]]:
    index: Dict[int, Dict[str, Any]] = {}
    for unit in units_of(formation):
        car_id = car_id_of(unit, config, team_id)
        if car_id:
            index.setdefault(car_id, unit)
    return index


# ---------------------------------------------------------------------------
# 红方目标
# ---------------------------------------------------------------------------
def _point3(value: Any, path: str) -> List[float]:
    if isinstance(value, dict) and "x" in value and "y" in value:
        z = value.get("z", 0.0)
        return [float(_number(value["x"], path + ".x")),
                float(_number(value["y"], path + ".y")),
                float(_number(z, path + ".z"))]
    if isinstance(value, (list, tuple)) and len(value) >= 2:
        z = value[2] if len(value) > 2 else 0.0
        return [float(_number(value[0], path + "[0]")),
                float(_number(value[1], path + "[1]")),
                float(_number(z, path + "[2]"))]
    _fail(path, "必须是 {x, y, z} 或 [x, y, z]")


def _base_target_position(message: Dict[str, Any],
                          target_id: str) -> Optional[List[float]]:
    """基线运行的红方目标配置里是否已有该目标编号。"""
    from workbench_target_editor import editor_targets
    for entry in editor_targets(message):
        if str(entry.get("target_id")) != str(target_id):
            continue
        for key in ("point", "start"):
            value = entry.get(key)
            if isinstance(value, (list, tuple)) and len(value) >= 2:
                return _point3(value, 'target.position')
    return None


def resolve_red_target(envelope: Dict[str, Any], command: Any,
                       base: Dict[str, Any], coordinate_standard: Dict[str, Any]
                       ) -> Optional[Dict[str, Any]]:
    """确定 params.targetId 的位置：报文字段 → 平台解析结果 → 基线目标。"""
    target_id = command.target_id()
    if not target_id:
        return None
    red = envelope.get("red_target") if isinstance(
        envelope.get("red_target"), dict) else {}
    if red.get("target_id") is not None and \
            str(red.get("target_id")) != str(target_id):
        raise WireError("red_target.target_id=%r 与 params.targetId=%d 不一致"
                        % (red.get("target_id"), target_id))
    params = command.params if isinstance(command.params, dict) else {}
    candidates: List[Tuple[str, Any]] = []
    for key in ("position", "point"):
        if red.get(key) is not None:
            candidates.append(("报文 red_target." + key, red[key]))
    for key in ("target_position", "target"):
        if params.get(key) is not None:
            candidates.append(("报文 params." + key, params[key]))
    position, source = None, ""
    if candidates:
        source, value = candidates[0]
        position = _point3(value, "red_target.position")
    if position is None:
        existing = _base_target_position(base.get("message") or {},
                                         str(target_id))
        if existing is not None:
            position, source = existing, "基线运行红方目标配置"
    if position is None:
        return None
    return dict(target_id=str(target_id), position=_world_point(position, coordinate_standard),
                source_position=position, source=source,
                name=str(red.get("name") or red.get("actor_name") or
                         ("红方目标%s" % target_id)),
                platform_class=str(red.get("platform_class") or ""))


# ---------------------------------------------------------------------------
# 任务几何
# ---------------------------------------------------------------------------
def resolve_geometry(envelope: Dict[str, Any], command: Any,
                     mapping: Dict[str, Any], coordinate_standard: Dict[str, Any],
                     red_target: Optional[Dict[str, Any]]) -> Dict[str, Any]:
    params = command.params if isinstance(command.params, dict) else {}
    point: Optional[List[float]] = None
    region: Optional[List[List[float]]] = None
    if command.command_type in (1, 2):
        raw = params.get("region")
        if raw is not None:
            if not isinstance(raw, (list, tuple)) or len(raw) < 3:
                _fail("params.region", "至少需要三个点")
            region = _dedupe([_point3(item, "params.region[%d]" % index)
                              for index, item in enumerate(raw)])
            if len(region) < 3:
                _fail("params.region", "去掉重复点后少于三个顶点")
        elif params.get("point") is not None:
            point = _point3(params["point"], "params.point")
    elif params.get("point") is not None:
        point = _point3(params["point"], "params.point")
    if point is None and region is not None:
        center = _polygon_centroid([{"x": p[0], "y": p[1]} for p in region])
        z = sum(float(p[2]) for p in region) / float(len(region))
        point = [center[0], center[1], z]
    if point is None and red_target is not None:
        point = list(red_target["source_position"][:3])
        if len(point) < 3:
            point.append(0.0)
    kind = str(mapping.get("target_kind") or "area")
    radius = float(mapping.get("area_radius_m",
                               mapping.get("seat_radius_m", 45.0)) or 45.0)
    if region is None and point is None:
        _fail("params", "命令没有给出可用的点或区域，无法生成任务目标")
    local_point = _world_point(point, coordinate_standard) if point is not None else None
    local_region = _world_points(region, coordinate_standard) if region is not None else None
    if local_region is None and kind != "point":
        # 点命令按米制半径生成局部活动区域，原目标位置保持原值。
        local_region = _square(local_point, radius)
    if local_region is not None:
        local_region = _dedupe(local_region)
        area = _polygon_area(local_region)
        if not math.isfinite(area) or area <= 1e-6:
            _fail("params.region", "区域面积为 0，无法规划")
        center = _polygon_centroid([{"x": p[0], "y": p[1]}
                                    for p in local_region])
        z = (sum(float(p[2]) for p in local_region if len(p) > 2)
             / float(sum(1 for p in local_region if len(p) > 2))
             if any(len(p) > 2 for p in local_region) else 0.0)
        if local_point is None:local_point = [center[0], center[1], z]
    return dict(point=local_point, region=local_region, kind=kind,
                source_point=point, source_region=region, radius=radius)


# ---------------------------------------------------------------------------
# 任务配置
# ---------------------------------------------------------------------------
def task_id_for(command: Any, existing: Sequence[Dict[str, Any]]) -> str:
    text = re.sub(r"[^0-9A-Za-z_-]+", "", str(command.text or "")).upper()
    base = "ZKK-" + (text or TYPE_TOKENS.get(int(command.command_type), "CMD"))
    used = {str(task.get("task_id")) for task in existing}
    candidate, suffix = base, 2
    while candidate in used:
        candidate = "%s-%d" % (base, suffix)
        suffix += 1
    return candidate


def _ground_air(units: Sequence[Dict[str, Any]]) -> Tuple[List[str], List[str]]:
    ground, air = [], []
    for unit in units:
        (air if str(unit.get("platform_class")) in AIR_CLASSES
         else ground).append(str(unit.get("unit_id")))
    return ground, air


def arrival_estimate(units: Sequence[Dict[str, Any]],
                     point: Sequence[float]) -> float:
    """受令装备到点时间的保守估计（直线距离 ÷ 0.5 倍规划速度 + 编组余量）。

    只用编成表里的公开量（位置、规划速度），不读规划结果；时间窗和敌方
    试探事件时刻都以它为下限，避免“平台还在机动就被判突破阵位”。
    """
    worst = 0.0
    for unit in units:
        position = unit.get("position") or {}
        try:
            x = float(position.get("x") or 0.0)
            y = float(position.get("y") or 0.0)
        except (TypeError, ValueError):
            continue
        speed = float(unit.get("speed_mps") or 6.0)
        distance = math.hypot(x - float(point[0]), y - float(point[1]))
        worst = max(worst, distance / max(0.5, speed * 0.35))
    return round(worst + 90.0, 1)




def build_task(mapping: Dict[str, Any], task_id: str, geometry: Dict[str, Any],
               units: Sequence[Dict[str, Any]], command: Any,
               red_target: Optional[Dict[str, Any]],
               template_task: Dict[str, Any]) -> Dict[str, Any]:
    """按命令生成一条 4.1 任务；参数骨架沿用同类演示模板。"""
    task_type = str(mapping["task_type"])
    task = deepcopy(template_task)
    task["task_id"] = task_id
    task["task_type"] = task_type
    task["priority"] = int(mapping.get("priority", 3) or 3)
    task["depends_on"] = []
    duration = float(mapping.get("duration_s") or 180.0)
    margin = float(mapping.get("window_margin_s") or 0.0)
    task["window"] = {"start_s": 0.0,
                      "end_s": round(float(duration + max(0.0, margin)), 3)}
    count = max(1, len(units))
    ground, air = _ground_air(units)
    arrival = arrival_estimate(units, geometry["point"])
    # 作业时长从“到位/建立控制”起算，窗口必须再留出进场时间。
    task["window"]["end_s"] = round(
        max(task["window"]["end_s"], arrival + duration + 60.0), 3)
    params = dict(task.get("params") or {})
    params.pop("platform_mix",None)
    # 模板里与旧几何/旧红方目标绑定的参数不带到新任务，避免旧目标“复活”。
    for key in ("tracking_target", "relay_target", "observation_target",
                "intruders", "enemy_events", "search_starts", "search_points",
                "checkpoints", "handover_points", "start_units", "positions",
                "defense_positions", "gates", "entry_points", "reserve_point",
                "support_points", "air_unit", "air_capabilities", "_workbench_task",
                "_workbench_patrol", "_slot_units", "assault_units",
                "scout_unit", "assessor_unit",
                # 模板里的“剧本化”规则属于模板场景，人工命令不继承：
                # 轮换/增援/撤离/反击/敌方事件都按模板几何写死，套到新位置会
                # 让守点作业在交班判定上失败。
                "relief", "reinforce", "withdraw",
                "enemy_events", "patrol_enabled",
                "patrol_radius_m", "patrol_speed_mps", "patrol_period_s",
                "result_items"):
        params.pop(key, None)
    # 模板里的 scout/assessor 可能带旧编成表的平台编号，不能带进新任务。
    for role in ("scout", "assessor"):
        if isinstance(params.get(role), dict):
            params[role] = {key: value for key, value in params[role].items()
                            if key != "unit"}
    point = geometry["point"]
    polygon = geometry["region"]

    if task_type == "T-RCN":
        task["target"] = {"area": polygon}
        task["min_units"] = count
        task["max_units"] = count
        params["duration_s"] = duration
        params["search_limit_s"] = duration
        params["search_deadline_s"] = duration
        params["search_starts"] = {
            str(unit["unit_id"]): seat
            for unit, seat in zip(units, _inside_points(polygon, count))}
        params['_auto_search_starts'] = deepcopy(params['search_starts'])
    elif task_type == "T-PTL":
        task["target"] = {"patrol_area": polygon}
        task["min_units"] = count
        task["max_units"] = count
        params["duration_s"] = duration
        params["cycles"] = int(params.get("cycles", 1) or 1)
        params["follow_boundary"] = False
        params["checkpoints"] = _inside_points(polygon, max(3, count))
        params["start_units"] = [str(unit["unit_id"]) for unit in units]
    elif str(mapping["target_kind"]) == "key_point":  # T-HLD：驻守 / ZLL
        task["target"] = {"key_point": [point[0], point[1],
                                        point[2] if len(point) > 2 else 0.0]}
        seat_radius = float(mapping.get("seat_radius_m") or 25.0)
        posts, air_seats = list(ground), list(air)
        if not posts and air_seats:  # 只有空中力量：由该机悬停在要地上空
            posts = [air_seats.pop(0)]
        params["positions"] = [
            {"id": "P%d" % (index + 1), "point": seat, "facing_deg": 0.0,
             "min_units": 1}
            for index, seat in enumerate(_ring(point, seat_radius, len(posts)))]
        params["roles"] = {"post": len(posts), "reserve": 0, "support": 0,
                           "relay": 0, "air": len(air_seats)}
        params["hold_duration_s"] = duration
        params["hold_criteria"] = str(params.get("hold_criteria") or "quantity")
        if params["hold_criteria"]=="quantity":params.pop("min_key_point_coverage",None)
        # 允许一个阵位被压制/轮换：命令指定的台数就是全部兵力，没有预备队，
        # 把下限写成“全员在位”会让一次试探就判成控制权丧失。
        params["min_on_post"] = max(1, len(posts) - 1) if posts else 1
        params["post_radius_m"] = seat_radius
        params["assembly_point"] = [round(point[0] + seat_radius * 1.6, 3),
                                    round(point[1] - seat_radius * 1.6, 3),
                                    point[2] if len(point) > 2 else 0.0]
        # 人工命令的结束就是“守住规定时长”：不继承模板的撤离流程，
        # 否则会在撤离判定上把已完成的守点作业判成超时。
        params["withdraw"] = {"allowed": False}
        # 阵内反击授权：命令未另给交战规则时，按模板默认允许在位自卫；
        # 没有授权时每次试探都会直接压制阵位，三台兵力守不住下限。
        params["counter_attack"] = {
            "authorized": True,
            "max_range_m": max(70.0, seat_radius * 4.0),
            "allowed_in_position": True}
        params["enemy_events"] = []
        if air_seats:
            params["air_unit"] = air_seats[0]
        task["min_units"] = count
        task["max_units"] = count
    elif str(mapping["target_kind"]) == "defense_area":  # T-SEC：掩护
        task["target"] = {"defense_area": polygon}
        params["roles"] = {"boundary": len(ground), "gate": 0, "intercept": 0,
                           "reserve": 0, "air": len(air)}
        if sum(params["roles"].values()) <= 0:
            params["roles"]["boundary"] = 1
        params["hold_duration_s"] = duration
        # 人工命令没有“前序封控建立”事件，闯入目标按任务时钟出场；
        # 否则封控作业会一直等一个不会到来的触发条件。
        params["target_start_mode"] = "task_clock"
        params["control_objective"] = str(params.get("control_objective")
                                          or "deny_entry")
        params["control_level"] = str(params.get("control_level") or "block")
        standoff = float(params.get("standoff_m", 12.0) or 12.0)
        params["assembly_point"] = [round(point[0], 3),
                                    round(point[1] - standoff * 2.0, 3),
                                    point[2] if len(point) > 2 else 0.0]
        params["intercept_post"] = [round(point[0], 3), round(point[1], 3),
                                    point[2] if len(point) > 2 else 0.0]
        params["withdraw"] = {"allowed": False}
        if air:
            params["air_unit"] = air[0]
        task["min_units"] = count
        task["max_units"] = count
    else:  # T-ASL：JHH
        z = point[2] if len(point) > 2 else 0.0
        task["target"] = {"point": [point[0], point[1], z]}
        min_units = max(3, count)
        task["min_units"] = min_units
        task["max_units"] = min_units
        params["duration_s"] = duration
        params["attack_window"] = [0.0, float(duration)]
        objective_radius = float(params.get("objective_radius") or 14.0)
        params["staging_center"] = [
            round(point[0] - objective_radius * 2.2, 3),
            round(point[1] - objective_radius * 1.6, 3), z]
        params["assessment_post"] = [
            round(point[0] + objective_radius * 1.8, 3),
            round(point[1] + objective_radius * 1.2, 3), z]
        if red_target is not None:
            params["target_id"] = str(red_target["target_id"])
            params["object_label"] = red_target["name"]
    params["_zkk_command"] = {
        "battle_id": command.battle_id, "team_id": command.team_id,
        "text": command.text, "index": command.index,
        "type": command.command_type, "commandIds": list(command.command_ids),
        "params": deepcopy(command.params), "label": mapping["label"],
    }
    task["params"] = params
    task["description"] = ("人工ZKK命令 %s（type=%d / index=%d）· %s · 受令装备 %s"
                           % (mapping["label"], command.command_type,
                              command.index, task_id,
                              ",".join(str(v) for v in command.command_ids)))
    return task


def apply_command_timing(message: Dict[str, Any], formation: Dict[str, Any],
                         task: Dict[str, Any], mapping: Dict[str, Any],
                         units: Sequence[Dict[str, Any]]) -> float:
    """根据到位时间估计保留任务执行窗口。"""
    duration = float(mapping.get("duration_s") or 180.0)
    planned = None  # The execution planner computes obstacle-aware arrival once.
    point = next(iter((task.get("target") or {}).values()), [0.0, 0.0])
    if isinstance(point, dict):
        point = point.get("polygon") or [0.0, 0.0]
    if isinstance(point, list) and point and isinstance(point[0], (list, tuple)):
        xs = [float(item[0]) for item in point]
        ys = [float(item[1]) for item in point]
        point = [sum(xs) / len(xs), sum(ys) / len(ys)]
    if not (isinstance(point, (list, tuple)) and len(point) >= 2):
        point = [0.0, 0.0]
    geometric = arrival_estimate(units, point)
    # 预检使用几何估计与执行余量；完整路径仅由运行规划器计算。
    arrival = max(geometric, float(planned or 0.0))
    end = max(float(task["window"]["end_s"]), arrival + duration + 240.0)
    task["window"]["end_s"] = round(end, 3)
    return float(arrival)


# ---------------------------------------------------------------------------
# 席位固定（平台配置）
# ---------------------------------------------------------------------------
def _unit_is_air(unit: Dict[str, Any]) -> bool:
    return str(unit.get("platform_class")) in AIR_CLASSES


def seat_pins(message: Dict[str, Any], formation: Dict[str, Any],
              task: Dict[str, Any], units: Sequence[Dict[str, Any]],
              config: PlatformLinkConfig) -> Dict[str, Any]:
    """把受令装备固定到该任务的席位（与界面“试算平台”写回同义）。"""
    from dataclasses import replace
    from .gate import gate_platform
    from .templates import decompose, slot_keys

    scenario = parse_message(message, formation)
    subtasks = decompose(scenario)
    slots = [slot for slot in subtasks if slot.parent_task_id == task["task_id"]]
    keys = slot_keys(slots)
    platforms = {platform.unit_id: platform for platform in scenario.platforms}
    pins: Dict[str, str] = {}
    assigned: List[Dict[str, Any]] = []
    free = list(range(len(slots)))

    def rank(index: int, unit: Dict[str, Any]) -> Tuple[int, int, int]:
        role = str(slots[index].role or "")
        air_slot = role.startswith("air")
        family_ok = 0 if (air_slot == _unit_is_air(unit)) else 1
        if task["task_type"] == "T-ASL":
            order = 0 if role.startswith("assault") else (
                1 if role == "scout" else 2)
        else:
            order = 0
        return (family_ok, order, index)

    for unit in units:
        platform = platforms.get(str(unit["unit_id"]))
        if platform is None:
            raise WireError("受令装备 %s 不在编成表中" % unit.get("unit_id"))
        choice = None
        reasons = []
        for index in sorted(free, key=lambda item: rank(item, unit)):
            unpinned = replace(slots[index], pinned_unit="", pinned_class="")
            ok, code, detail = gate_platform(platform, unpinned, scenario)
            if ok:
                choice = index
                break
            reasons.append((index, code, detail))
        if choice is None:
            raise WireError(
                "受令装备 %s（CarID %s）不满足该命令任务的任何席位要求：%s"
                % (unit.get("unit_id"), car_id_of(unit, config),
                   "席位已用尽" if not free else
                   "能力/载荷/续航闸门未通过 %s" % (reasons,)))
        free.remove(choice)
        pins[keys[choice]] = str(unit["unit_id"])
        assigned.append(dict(slot=keys[choice], role=slots[choice].role,
                             unit_id=str(unit["unit_id"]),
                             car_id=car_id_of(unit, config)))
    return dict(pins=pins, assigned=assigned,
                slots=[dict(key=key, role=slot.role)
                       for key, slot in zip(keys, slots)])


# ---------------------------------------------------------------------------
# 红方目标配置
# ---------------------------------------------------------------------------
def red_target_entries(mapping: Dict[str, Any], task: Dict[str, Any],
                       red_target: Optional[Dict[str, Any]],
                       geometry: Dict[str, Any]) -> List[Dict[str, Any]]:
    """命令目标 → 红方目标配置条目（与界面“红方目标配置”的字段一一对应）。"""
    slot = str(mapping.get("target_slot") or "")
    if not slot or red_target is None:
        return []
    point = red_target["position"]
    z = float(point[2]) if len(point) > 2 else 0.0
    xyz = [float(point[0]), float(point[1]), z]
    approach = max(10.0, float(geometry.get("radius") or 30.0))
    start = [xyz[0], xyz[1] - approach * 2.0]
    entry: Dict[str, Any] = dict(slot=slot, task_id=task["task_id"],
                                 target_id=str(red_target["target_id"]))
    if slot == "assault":
        entry.update(kind="point", object_label=red_target["name"], point=xyz)
    elif slot == "intruder":
        # 掩护：被掩护目标在区域中心，闯入目标由南侧接近，便于判定封控效果。
        entry.update(start=start, goal=xyz[:2], speed_mps=2.5, t_start_s=0,
                     authorized=False, compliance=True)
    elif slot == "observation":
        entry.update(start=start, goal=xyz[:2], speed_mps=2.0)
    elif slot == "tracking":
        entry.update(start=start, goal=xyz[:2], speed_mps=3.0, move_after_s=0,
                     track_outside_s=20, track_until_stop=True,
                     move_after_contact=True, stop_orbit_s=18)
    return [entry]


# ---------------------------------------------------------------------------
# 主导出
# ---------------------------------------------------------------------------
def _default_red_target(base: Dict[str, Any], command: Any) -> Dict[str, Any]:
    """11_safe 只给 targetId 时的默认目标：取基线任务目标点。

    真实目标坐标应在工作台“红方目标配置”里修改；这里只保证命令能建立、
    能预览，不把本地默认点当成上级正式坐标。
    """
    message = base.get("message") if isinstance(base, dict) else None
    tasks = (message or {}).get("tasks") or []
    point = [0.0, 0.0, 0.0]
    for task in tasks:
        target = task.get("target") if isinstance(task, dict) else None
        if not isinstance(target, dict):
            continue
        try:
            xy = target_point(target)
            point = [float(xy[0]), float(xy[1]), float(target_z(target))]
            break
        except (WireError, TypeError, ValueError, KeyError):
            continue
    target_id = str(command.target_id() or "0")
    return dict(target_id=target_id, position=list(point),
                source_position=list(point), source="默认基线任务目标点",
                name="默认目标%s" % target_id, platform_class="")


def build_command_edit(payload: Any, *, base: Optional[Dict[str, Any]] = None,
                       config: Optional[PlatformLinkConfig] = None
                       ) -> Dict[str, Any]:
    """命令 → 编辑配置草稿（任务 + 平台 + 红方目标 + 运行请求）。

    ``base`` 由工作台给出（当前对局运行的初始配置快照）；不给时使用同类本地
    模板，便于 CLI 与单元测试独立使用。
    """
    from workbench_target_editor import apply_targets

    config = config or PlatformLinkConfig.load()
    envelope = command_object(payload)
    command, normalization = parse_command(envelope, config)
    mapping = type_mapping(config, command.command_type)
    if base is None:
        base = template_base(mapping)
    active=(base.get("message") or {}).get("console",{})
    if active.get("battle_id") and str(active["battle_id"])!=command.battle_id:raise WireError("battle_id 与基线运行不一致")
    if active.get("team_id") and active["team_id"]!=command.team_id:raise WireError("team_id 与基线运行不一致")
    message = deepcopy(base.get("message") or {})
    formation = deepcopy(base.get("formation") or {})
    formation.setdefault('meta', {})['interface_world_coordinates'] = True
    message.setdefault("tasks", [])
    from map_coordinates import STANDARD
    coordinate_standard = dict(STANDARD)
    red_target = resolve_red_target(envelope, command, base, coordinate_standard)
    if command.command_type==4 and red_target is None:
        raise WireError('params.targetId=%s 尚无位置记录，请先在目标配置中登记该目标' % command.target_id())
    if str(mapping.get("target_slot") or "") == "assault" and red_target is None:
        # 11_safe 表 2 只给 params.targetId；严格按样例上报时用基线任务目标点
        # 作为默认值，用户可在工作台“红方目标配置”里改成真实坐标。
        red_target = _default_red_target(base, command)
        # 基线任务目标和命令目标共用地图世界坐标。
        red_target["source_position"] = _world_point(
            red_target["position"], coordinate_standard)
        normalization = dict(normalization or {})
        normalization["red_target"] = (
            "未提供 red_target.position，暂用基线任务目标点 %s；"
            "请在编辑配置的红方目标中修改"
            % ([round(v, 3) for v in red_target["position"]],))
    index = unit_index(formation, config, command.team_id)
    missing = [car_id for car_id in command.command_ids if car_id not in index]
    if missing:
        raise WireError(
            "commandIds 中的 CarID %s 未在编成/平台状态中登记；已登记示例 %s"
            % (",".join(str(v) for v in missing),
               ",".join(str(v) for v in sorted(index)[:12])))
    units = [index[car_id] for car_id in command.command_ids]
    for unit in units:
        if unit.get("status")=="BUSY":unit["status"] = "READY"
    geometry = resolve_geometry(envelope, command, mapping, coordinate_standard, red_target)
    template_message, _ = _load_demo(str(mapping["demo"]))
    template_task = (template_message.get("tasks") or [{}])[0]
    existing = tasks_of(message)
    # 同一命令名称（text）的旧任务由本次命令替代，避免任务无限累积；
    # 先剔除再取编号，重复下发同一条命令时任务编号保持不变。
    replaced = [str(item.get("task_id")) for item in existing
                if isinstance(item.get("params"), dict)
                and isinstance(item["params"].get("_zkk_command"), dict)
                and str(item["params"]["_zkk_command"].get("text", "")).upper()
                == str(command.text).upper()]
    remaining = [item for item in existing
                 if str(item.get("task_id")) not in replaced]
    task_id = task_id_for(command, remaining)
    task = build_task(mapping, task_id, geometry, units, command, red_target,
                      template_task)
    tasks = remaining + [task]
    targets = red_target_entries(mapping, task, red_target, geometry)
    skip = [str(item.get("task_id")) for item in tasks
            if item.get("task_id") != task_id]
    message["tasks"] = apply_targets(tasks, targets, skip_task_ids=skip)
    message["message_id"] = "zkk-command-%s" % task_id
    message["source"] = "ADJUST"
    if not message.get("issued_at"):
        message["issued_at"] = _now_iso()
    meta = dict(message.get("_meta") or {})
    meta["zkk_command"] = dict(
        command=dict(battle_id=command.battle_id, team_id=command.team_id,
                     text=command.text, index=command.index,
                     type=command.command_type, label=mapping["label"],
                     commandIds=list(command.command_ids),
                     params=deepcopy(command.params)),
        normalization=normalization,
        base=dict(mode=base.get("mode"), run_id=base.get("run_id"),
                  template=base.get("template")),
        red_target=red_target)
    message["_meta"] = meta
    seats = seat_pins(message, formation, task, units, config)
    for item in message["tasks"]:
        if item.get("task_id") == task_id:
            item["params"] = dict(item.get("params") or {},
                                  _slot_units=seats["pins"])
    # 与编辑配置保存同一套校验：4.1 契约 + 任务分解（含席位固定）。
    from .templates import decompose
    arrival = apply_command_timing(message, formation, task, mapping, units)
    decompose(parse_message(message, formation))
    margin = float(config.get("manual_command.max_ticks_margin_s", 150.0) or 0.0)
    end = max(float(item.get("window", {}).get("end_s") or 0.0)
              for item in message["tasks"])
    base_request = base.get("request") if isinstance(base.get("request"),
                                                     dict) else None
    max_ticks = max(int((base_request or {}).get("max_ticks") or 700),
                    int(min(1200, max(700, math.ceil(end + margin)))))
    scenario = str(base.get("scenario") or "zkk_task")
    request = dict(base_request or default_request(max_ticks=max_ticks))
    # 沿用基线的地图：基线跑在城市地图上时，命令任务必须落在同一张地图里。
    request.update(scenario=scenario,
                   map_id=request.get("map_id", "source"),
                   randomize_tasks=False, reseed_on_run=False, live=False,
                   max_ticks=max_ticks)
    if request["map_id"] != "source":
        from .urban_maps import _map_items
        from map_coordinates import validate_message
        validate_message(message, _map_items(request["map_id"])["bounds"])
    report = build_report(command, mapping, normalization, base, coordinate_standard,
                          geometry, red_target, units, task, seats, targets,
                          replaced, config, arrival)
    return dict(command=dict(battle_id=command.battle_id,
                             team_id=command.team_id, text=command.text,
                             index=command.index, type=command.command_type,
                             label=mapping["label"],
                             commandIds=list(command.command_ids),
                             params=deepcopy(command.params)),
                message=message, formation=formation, request=request,
                targets=targets,
                edit=dict(source_run=base.get("run_id"),
                          tasks=message["tasks"],
                          units=units_of(formation), targets=targets),
                adaptation=report)


def build_report(command, mapping, normalization, base, coordinate_standard, geometry,
                 red_target, units, task, seats, targets, replaced,
                 config: PlatformLinkConfig,
                 arrival: Optional[float] = None) -> Dict[str, Any]:
    """对接报告：每个 11_safe 字段 → 编辑配置字段的落点与告警。"""
    warnings: List[str] = []
    required = max(3, len(units)) if mapping["task_type"] == "T-ASL" else len(units)
    if required > len(units):
        warnings.append("命令只指定 %d 台受令装备，%s 至少需要 %d 台，"
                        "其余席位由规划器在可用平台中分配"
                        % (len(units), mapping["task_label"], required))
    if normalization:
        warnings.append("报文与 11_safe 字段表存在差异，已按命令名称回退识别："
                        + "；".join(str(value) for key, value in
                                   normalization.items() if key != "source"))
    if red_target is not None and not red_target["source"].startswith("报文"):
        warnings.append("目标位置取自%s，未由平台实时上报" % red_target["source"])
    # 受令装备若已被本轮其他任务的席位固定占用，两轮任务会并发抢同一批平台。
    occupied = {}
    for item in tasks_of(base.get("message") or {}):
        pins = (item.get("params") or {}).get("_slot_units")
        if isinstance(pins, dict):
            for unit_id in pins.values():
                if isinstance(unit_id, str):
                    occupied.setdefault(unit_id, str(item.get("task_id")))
    conflicts = [dict(unit_id=unit.get("unit_id"),
                      task_id=occupied[str(unit.get("unit_id"))])
                 for unit in units
                 if str(unit.get("unit_id")) in occupied
                 and occupied[str(unit.get("unit_id"))] != task["task_id"]]
    if conflicts:
        warnings.append("受令装备 %s 同时固定在本轮任务 %s 的席位上，"
                        "两条任务会并发占用同一批平台"
                        % ("、".join(row["unit_id"] for row in conflicts),
                           "、".join(sorted({row["task_id"] for row in conflicts}))))
    return dict(
        format=REPORT_FORMAT, simulation_only=True,
        battle_id=command.battle_id, team_id=command.team_id,
        command=dict(text=command.text, index=command.index,
                     index_label=COMMAND_INDEX_LABELS.get(command.index, ""),
                     type=command.command_type,
                     type_label=COMMAND_TYPE_LABELS[command.command_type],
                     commandIds=list(command.command_ids),
                     params=deepcopy(command.params)),
        normalization=normalization,
        base=dict(mode=base.get("mode"), run_id=base.get("run_id"),
                  scenario=base.get("scenario"),
                  template=base.get("template") or mapping["demo"],
                  task_count=len(tasks_of(base.get("message") or {}))),
        coordinate=dict(standard=coordinate_standard,
                        source_point=geometry["source_point"],
                        source_region=geometry["source_region"],
                        local_point=geometry["point"],
                        local_region=geometry["region"],
                        note="JSON坐标直接作为地图世界坐标使用"),
        mapping=dict(task_type=mapping["task_type"],
                     task_label=mapping["task_label"],
                     target_kind=mapping["target_kind"],
                     task_id=task["task_id"], replaced=replaced),
        sections=dict(
            task=dict(task_id=task["task_id"], task_type=mapping["task_type"],
                      label=mapping["task_label"],
                      target=deepcopy(task["target"]),
                      window=deepcopy(task["window"]),
                      min_units=task["min_units"],
                      max_units=task.get("max_units"),
                      arrival_s=arrival,
                      seats=[item["key"] for item in seats["slots"]],
                      pinned={item["slot"]: item["unit_id"]
                              for item in seats["assigned"]}),
            platform=[dict(car_id=car_id_of(unit, config), unit_id=unit.get("unit_id"),
                           robot_id=unit.get("robot_id"),
                           platform_class=unit.get("platform_class"),
                           status=unit.get("status"),
                           seat=next((row["slot"] for row in seats["assigned"]
                                      if row["unit_id"] == unit.get("unit_id")),
                                     None))
                      for unit in units],
            red_target=deepcopy(targets)),
        seats=seats["assigned"], red_target=red_target, warnings=warnings,
        note="仿真上行：命令按编辑配置的同一保存路径生成新运行；"
             "本报告记录接口字段、任务输入和执行入口")
