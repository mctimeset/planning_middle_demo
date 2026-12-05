# -*- coding: utf-8 -*-
"""11_safe《ZKK 与 AI 服务器接口说明》的四个 HTTP 接口。

本模块只做“接口口径”的接收、映射和响应构造，不绑定具体 Web 框架；
``interop.gateway`` 用标准库 http.server 把它暴露成 HTTP 端点，测试和
工作台也可以直接调用这些函数。

四个接口与落点：

  1. 顶级任务下发（POST）  → 4.1 任务消息（schema 0.3）
     ``goal_type`` 1~5 映射到本项目五类任务，映射表在
     ``config/platform_link.json`` 的 ``goal_type_map``，可按联调确认调整。

  2. 人工 ZKK 命令下发（POST）→ A2U / A2UAV 平台指令
     ``commandType.index`` 决定 params 形状，``commandType.type`` 决定
     动作；受令装备 ``commandIds`` 即 22_need 的 CarID。

  3. 概要信息请求（GET）   → 红蓝双方力量、当前顶级任务、据点信息
  4. 详细信息请求（GET）   → 概要信息 + 关键事件（发现/伤害/JHH/丢失视野）

口径说明（与 11_safe 原文的差异都显式记录，不静默改）：

  * 11_safe 表 3 把红蓝方放在 ``data.red`` / ``data.blue``，响应示例却放在
    ``data.command`` 下。本实现按**字段表**把 ``data.red`` / ``data.blue``
    放在 data 一级，并保留 ``data.command={}``（原文注明未使用）。
  * 概要示例序号为 ``seg_no``，详细示例为 ``seq_no``；两个接口各按原文。
  * 示例中 ``goal_id`` 是数字、表格是 string；本实现原样回传收到的形式，
    不强制转换。
  * 示例中的 ``infol``/``info1``、``targetld`` 等拼写差异按字段表取
    ``info1``、``targetId``；输入同时接受两种拼写。
"""

from __future__ import annotations

import copy
import json
import math
from dataclasses import dataclass
from datetime import datetime, timezone
from typing import Any, Dict, List, Optional, Sequence

from .errors import WireError
from .message import TASK_TYPES
from .platform_protocol import (PlatformLink, PlatformLinkConfig,
                                normalize_base)

TOP_TASK_REQUIRED = ("battle_id", "team_id", "goal_id", "goal_type",
                     "area_points")
MANUAL_COMMAND_REQUIRED = ("battle_id", "team_id", "commandType",
                           "commandIds", "params")
GOAL_TYPE_LABELS = {1: "编队机动", 2: "协同侦查", 3: "协同DJJ",
                    4: "要地DKK", 5: "巡逻值守"}


def top_task_object(payload: Any) -> Dict[str, Any]:
    """Accept an HTTP-decoded object or one JSON string, never executable text."""
    if isinstance(payload, bytes):
        try:
            payload = payload.decode('utf-8-sig')
        except UnicodeDecodeError:
            _fail('top_task', '报文必须是 UTF-8 JSON')
    if isinstance(payload, str):
        try:
            payload = json.loads(payload.lstrip('\ufeff'))
        except ValueError:
            _fail('top_task', '不是合法 JSON；area_points 中的点须使用 {"x":...,"y":...,"z":...}，不能使用圆括号')
    if not isinstance(payload, dict):
        _fail('top_task', '报文必须是 JSON 对象')
    return payload


def _fail(path: str, message: str) -> None:
    raise WireError("%s: %s" % (path, message))


def _is_number(value: Any) -> bool:
    return isinstance(value, (int, float)) and not isinstance(value, bool)


def _number(value: Any, path: str, *, integer: bool = False,
            minimum: Optional[float] = None,
            maximum: Optional[float] = None) -> Any:
    if not _is_number(value) or not math.isfinite(float(value)):
        _fail(path, "必须是有限数字，实际为 %r" % (value,))
    if integer:
        if float(value) != int(value):
            _fail(path, "必须是整数，实际为 %r" % (value,))
        number: Any = int(value)
    else:
        number = float(value)
    if minimum is not None and float(number) < minimum:
        _fail(path, "不能小于 %s" % minimum)
    if maximum is not None and float(number) > maximum:
        _fail(path, "不能大于 %s" % maximum)
    return number


def _string(value: Any, path: str, *, allow_empty: bool = False) -> str:
    if not isinstance(value, str):
        _fail(path, "必须是字符串，实际为 %r" % (value,))
    if not allow_empty and not value.strip():
        _fail(path, "不能为空")
    return value


def _point(value: Any, path: str) -> Dict[str, float]:
    point = normalize_base(value, path)
    return point


def _polygon_centroid(points: Sequence[Dict[str, float]]) -> List[float]:
    if not points:
        _fail("area_points", "至少需要一个点")
    area = 0.0
    cx = 0.0
    cy = 0.0
    for index, point in enumerate(points):
        nxt = points[(index + 1) % len(points)]
        cross = point["x"] * nxt["y"] - nxt["x"] * point["y"]
        area += cross
        cx += (point["x"] + nxt["x"]) * cross
        cy += (point["y"] + nxt["y"]) * cross
    if abs(area) < 1e-9:
        return [sum(p["x"] for p in points) / len(points),
                sum(p["y"] for p in points) / len(points)]
    area *= 0.5
    return [cx / (6.0 * area), cy / (6.0 * area)]


def _polygon_centroid_z(points: Sequence[Dict[str, float]]) -> float:
    if not points:
        return 0.0
    return sum(float(point.get("z", 0.0)) for point in points) / float(len(points))


def _inside_polygon(point: Sequence[float],
                    polygon: Sequence[Sequence[float]]) -> bool:
    if len(polygon) < 3:
        return False
    x, y = float(point[0]), float(point[1])
    inside = False
    for index in range(len(polygon)):
        x1, y1 = float(polygon[index][0]), float(polygon[index][1])
        x2, y2 = (float(polygon[(index + 1) % len(polygon)][0]),
                  float(polygon[(index + 1) % len(polygon)][1]))
        if ((y1 > y) != (y2 > y)) and \
                x < (x2 - x1) * (y - y1) / ((y2 - y1) or 1e-12) + x1:
            inside = not inside
    return inside


def _now_iso() -> str:
    return datetime.now(timezone.utc).isoformat(timespec="seconds").replace(
        "+00:00", "Z")


# ---------------------------------------------------------------------------
# 顶级任务
# ---------------------------------------------------------------------------
@dataclass
class TopTask:
    battle_id: str
    team_id: int
    goal_id: str
    goal_type: int
    area_points: List[Dict[str, float]]
    goal_name: str = ""
    task_type: str = ""
    received_at: str = ""

    def to_dict(self) -> Dict[str, Any]:
        return {
            "battle_id": self.battle_id,
            "team_id": self.team_id,
            "goal_id": self.goal_id,
            "goal_type": self.goal_type,
            "area_points": [dict(point) for point in self.area_points],
            "goal_name": self.goal_name,
            "task_type": self.task_type,
            "received_at": self.received_at,
        }

    def target(self, target_kind: str) -> Dict[str, Any]:
        points = [dict(point) for point in self.area_points]
        if target_kind in ("area", "patrol_area", "defense_area", "sector"):
            return {target_kind: points}
        center = _polygon_centroid(points)
        center_z = _polygon_centroid_z(points)
        if target_kind == "target_list":
            return {"target_list": points}
        if target_kind == "key_point":
            return {"key_point": [center[0], center[1], center_z]}
        if target_kind == "point":
            return {"point": [center[0], center[1], center_z]}
        _fail("goal_type_map.target_kind", "未知目标类型 %r" % target_kind)
        return {}

    def to_message(self, config: PlatformLinkConfig, *,
                   issued_at: Optional[str] = None) -> Dict[str, Any]:
        mapping = config.get("goal_type_map.%d" % self.goal_type)
        if not isinstance(mapping, dict):
            _fail("goal_type", "没有配置 goal_type=%d 的任务映射"
                  % self.goal_type)
        task_type = str(mapping.get("task_type") or "")
        if task_type not in TASK_TYPES:
            _fail("goal_type_map.%d.task_type" % self.goal_type,
                  "必须是 %s 之一" % "/".join(TASK_TYPES))
        target_kind = str(mapping.get("target_kind") or "area")
        duration = float(mapping.get("duration_s", 180.0) or 180.0)
        # 11_safe 的顶级任务只给任务类型和区域，没有给截止时刻。窗口至少
        # 要覆盖“作业时长 + 进场时间”，否则平台一律因 WINDOW 被拒；这里
        # 留出可配置的余量，真实联调可由上级另给 deadline 覆盖。
        window_margin = float(mapping.get(
            "window_margin_s", config.get("goal_window_margin_s", 120.0)) or 0.0)
        params = copy.deepcopy(mapping.get("params") or {})
        params.setdefault("duration_s", duration)
        if task_type == "T-PTL":
            params.setdefault("follow_boundary", True)
            params.setdefault("cycles", 1)
        if task_type == "T-ASL":
            params.setdefault("effect", "damage")
            params.setdefault("payload_required", 4.0)
            params.setdefault("required_level", 6.0)
            params.setdefault("required_duration", 10.0)
        min_units = int(mapping.get("min_units", 1) or 1)
        if task_type == "T-ASL":
            min_units = max(3, min_units)
        max_units = mapping.get("max_units")
        if max_units is not None:
            max_units = int(max_units)
        task = {
            "task_id": self.goal_id,
            "task_type": task_type,
            "priority": int(mapping.get("priority", 3) or 3),
            "target": self.target(target_kind),
            "window": {"start_s": 0.0,
                       "end_s": float(duration + max(0.0, window_margin))},
            "required_capabilities": dict(
                mapping.get("required_capabilities") or {}),
            "min_units": min_units,
            "max_units": max_units,
            "params": params,
            "description": "11_safe goal_type=%d（%s）"
                           % (self.goal_type, self.goal_name or ""),
        }
        return {
            "schema_version": "0.3",
            "message_id": "zkk-%s" % self.goal_id,
            "issued_at": issued_at or _now_iso(),
            "source": "UPPER",
            "tasks": [task],
            # 11_safe 的关联字段随原始输入保留；4.1 解析器不会把它当成
            # 任务字段，运行时据此生成 battle_id/team_id/CarID。
            "console": {
                "battle_id": self.battle_id,
                "team_id": self.team_id,
                "goal_id": self.goal_id,
                "goal_type": self.goal_type,
                "goal_name": self.goal_name,
                "task_type": task_type,
                "area_points": [dict(point) for point in self.area_points],
            },
        }

    def to_scenario(self, formation: Any, config: PlatformLinkConfig):
        from .message import parse_message
        return parse_message(self.to_message(config), formation)


def parse_top_task(payload: Any, config: Optional[PlatformLinkConfig] = None) -> TopTask:
    """校验并归一化 11_safe 顶级任务下发报文。"""
    config = config or PlatformLinkConfig.load()
    payload = top_task_object(payload)
    # 有些网关会把业务体包在 data/payload 里；只接受一层包装，避免猜结构。
    for wrapper in ("task", "data", "payload"):
        if wrapper in payload and isinstance(payload[wrapper], dict) \
                and not any(key in payload for key in TOP_TASK_REQUIRED):
            payload = payload[wrapper]
            break
    missing = [key for key in TOP_TASK_REQUIRED if key not in payload]
    if missing:
        _fail("top_task", "缺少字段 %s" % ", ".join(missing))
    battle = payload["battle_id"]
    if _is_number(battle):
        battle = str(_number(battle, "battle_id", integer=True))
    battle_id = _string(battle, "battle_id")
    team_id = _number(payload["team_id"], "team_id", integer=True)
    if team_id not in (1, 2):
        _fail("team_id", "只能是 1（蓝方）或 2（红方），实际为 %r" % team_id)
    goal = payload["goal_id"]
    if _is_number(goal):
        goal = str(_number(goal, "goal_id", integer=True))
    goal_id = _string(goal, "goal_id")
    goal_type = _number(payload["goal_type"], "goal_type", integer=True)
    if goal_type not in (1, 2, 3, 4, 5):
        _fail("goal_type", "只能是 1~5，实际为 %r" % goal_type)
    raw_points = payload["area_points"]
    if not isinstance(raw_points, (list, tuple)) or len(raw_points) < 3:
        _fail("area_points", "至少需要三个任务目标点")
    points = [_point(item, "area_points[%d]" % index)
              for index, item in enumerate(raw_points)]
    # 有些导控台会重复首点闭合多边形；规划/巡逻环要求顶点互异，这里去掉
    # 重复的闭合点，不改变区域几何。
    if len(points) >= 2 and points[0] == points[-1]:
        points = points[:-1]
    if len(points) < 3:
        _fail("area_points", "去掉闭合重复点后少于三个任务目标点")
    vertices = [(p['x'], p['y']) for p in points]
    if len(set(vertices)) != len(vertices):
        _fail('area_points', '除末点可重复首点外，区域顶点不能重复')
    ox, oy = vertices[0]
    twice_area = sum((a[0]-ox)*(b[1]-oy) - (b[0]-ox)*(a[1]-oy)
                     for a,b in zip(vertices, vertices[1:]+vertices[:1]))
    if not math.isfinite(twice_area) or abs(twice_area) <= 1e-9:
        _fail('area_points', '区域必须具有非零有限面积，不能全部共线或形成相消的交叉区域')
    mapping = config.get("goal_type_map.%d" % goal_type) or {}
    return TopTask(
        battle_id=battle_id, team_id=team_id, goal_id=goal_id,
        goal_type=goal_type, area_points=points,
        goal_name=str(mapping.get("goal_name") or GOAL_TYPE_LABELS[goal_type]),
        task_type=str(mapping.get("task_type") or ""),
        received_at=_now_iso())


# ---------------------------------------------------------------------------
# 人工 ZKK 命令
# ---------------------------------------------------------------------------
@dataclass
class ManualCommand:
    battle_id: str
    team_id: int
    text: str
    index: int
    command_type: int
    command_ids: List[int]
    params: Dict[str, Any]
    type_label: str = ""

    def to_dict(self) -> Dict[str, Any]:
        return {
            "battle_id": self.battle_id,
            "team_id": self.team_id,
            "commandType": {"text": self.text, "index": self.index,
                            "type": self.command_type},
            "commandIds": list(self.command_ids),
            "params": copy.deepcopy(self.params),
            "type_label": self.type_label,
        }

    def target_point(self) -> Optional[List[float]]:
        if "point" in self.params:
            point = normalize_base(self.params["point"], "params.point")
            return [point["x"], point["y"], point["z"]]
        region = self.params.get("region")
        if isinstance(region, (list, tuple)) and len(region) >= 3:
            points = [_point(item, "params.region[%d]" % index)
                      for index, item in enumerate(region)]
            center = _polygon_centroid(points)
            return [center[0], center[1], 0.0]
        if "targetId" in self.params or "targetld" in self.params:
            return None
        return None

    def target_id(self) -> int:
        raw = self.params.get("targetId", self.params.get("targetld"))
        if raw is None:
            return 0
        return int(_number(raw, "params.targetId", integer=True, minimum=0))

    def to_frames(self, link: PlatformLink, now: float = 0) -> List[Dict[str, Any]]:
        """把一条人工命令翻译成按 CarID 的 A2U/A2UAV 帧。"""
        config = link.config
        speed_ratio = float(config.get("manual_command.default_speed_ratio",
                                       0.6) or 0.6)
        default_speed = float(config.get("summary.default_speed_mps", 6.0) or 0.0)
        point = self.target_point()
        target_id = self.target_id()
        frames: List[Dict[str, Any]] = []
        for car_id in self.command_ids:
            record = link.record_for_car_id(car_id)
            if record is None:
                raise WireError("commandIds 中的 CarID %d 未在编成/平台状态中登记"
                                % car_id)
            speed = max(0.0, (record.speed or default_speed) * speed_ratio)
            current = list(record.position)
            if self.index in (1, 2) and point is not None:
                goal = [float(point[0]), float(point[1]),
                        float(point[2]) if len(point) > 2 else 0.0]
            else:
                goal = current
            yaw = PlatformLink._yaw_towards(current[:2], goal[:2],
                                            record.yaw_rad)
            if self.index == 0:
                # 掩护/JHH：不改变位置；UGV 发零速度（显式停止语义），
                # UAV 带开火字段。22_need 的 A2U 没有开火字段，目标只
                # 记录在平台状态与 11_safe 概要的 target_id 中。
                speed = 0.0
            if record.family == "ugv":
                body: Dict[str, Any] = {
                    "CarlD": record.car_id,
                    "ControlType": int(config.get("frames.control_type", 1) or 1),
                    "MoveDirection": round(
                        link.yaw_to_direction(record.yaw_rad
                                              if self.index == 0 else yaw), 3),
                    "MoveSpeed": round(speed, 3),
                }
            else:
                body = {
                    "CarID": record.car_id,
                    "MoveTags": [{"x": float(goal[0]), "y": float(goal[1]),
                                  "z": float(goal[2])}],
                    "IsBack": False,
                    "Speed": round(speed, 3),
                    "DefaultState": bool(abs(float(goal[2])) <= 1e-9),
                    "SetHight": round(float(goal[2]), 3),
                    "Identify": bool(self.command_type in
                                     (config.get("manual_command.uav_identify_types")
                                      or [])),
                }
                if self.index == 0 and self.command_type == int(
                        config.get("manual_command.jhh_type", 5) or 5):
                    body["Fire"] = True
                    body["TagID"] = int(target_id)
                elif target_id:
                    body["TagID"] = int(target_id)
            record.command_type = self.text
            record.command_text = str(self.type_label or self.text)
            record.target_id = int(target_id)
            if self.index in (1, 2) and point is not None:
                record.target_position = [float(goal[0]), float(goal[1]),
                                          float(goal[2])]
            frame = link.enqueue(
                "A2U" if record.family == "ugv" else "A2UAV", record, body,
                now=now, source="manual",
                extra={"command_type": self.text,
                       "command_text": self.type_label,
                       "manual_index": self.index,
                       "manual_type": self.command_type,
                       "target_id": int(target_id),
                       "battle_id": self.battle_id,
                       "team_id": self.team_id})
            frames.append(frame)
        return frames


def parse_manual_command(payload: Any,
                         config: Optional[PlatformLinkConfig] = None) -> ManualCommand:
    """校验并归一化 11_safe 人工 ZKK 命令报文。"""
    config = config or PlatformLinkConfig.load()
    if not isinstance(payload, dict):
        _fail("command", "报文必须是 JSON 对象")
    for wrapper in ("data", "payload"):
        if wrapper in payload and isinstance(payload[wrapper], dict) \
                and not any(key in payload for key in MANUAL_COMMAND_REQUIRED):
            payload = payload[wrapper]
            break
    missing = [key for key in MANUAL_COMMAND_REQUIRED if key not in payload]
    if missing:
        _fail("command", "缺少字段 %s" % ", ".join(missing))
    battle = payload["battle_id"]
    if _is_number(battle):
        battle = str(_number(battle, "battle_id", integer=True))
    battle_id = _string(battle, "battle_id")
    team_id = _number(payload["team_id"], "team_id", integer=True)
    if team_id not in (1, 2):
        _fail("team_id", "只能是 1（蓝方）或 2（红方）")
    command_type_raw = payload["commandType"]
    if not isinstance(command_type_raw, dict):
        _fail("commandType", "必须是对象")
    text = _string(command_type_raw.get("text"), "commandType.text")
    index = _number(command_type_raw.get("index"), "commandType.index",
                    integer=True)
    if index not in (0, 1, 2):
        _fail("commandType.index", "只能是 0/1/2，实际为 %r" % index)
    command_type = _number(command_type_raw.get("type"), "commandType.type",
                           integer=True)
    if command_type not in (1, 2, 3, 4, 5, 6):
        _fail("commandType.type", "只能是 1~6，实际为 %r" % command_type)
    # type 是命令语义的唯一依据；index 保留在报文中，但不再决定参数形状。
    semantic_index = (0 if command_type in (4, 5)
                      else 1 if command_type in (3, 6)
                      else 2)
    command_ids = payload["commandIds"]
    if not isinstance(command_ids, (list, tuple)) or not command_ids:
        _fail("commandIds", "必须是非空整数数组")
    ids = [_number(value, "commandIds[%d]" % i, integer=True, minimum=1)
           for i, value in enumerate(command_ids)]
    if len(set(ids)) != len(ids):
        _fail("commandIds", "受令装备不能重复")
    params = payload["params"]
    if not isinstance(params, dict):
        _fail("params", "必须是对象")
    params = copy.deepcopy(params)
    if semantic_index == 0:
        if "targetId" not in params and "targetld" not in params:
            _fail("params.targetId", "type=%d（掩护/JHH）必须给出目标装备"
                  % command_type)
        _number(params.get("targetId", params.get("targetld")),
                "params.targetId", integer=True, minimum=0)
    elif semantic_index == 1:
        if "point" not in params:
            _fail("params.point", "type=%d（驻守/ZLL）必须给出 point"
                  % command_type)
        normalize_base(params["point"], "params.point")
    else:
        region = params.get("region")
        if region is None:
            if "point" in params:
                normalize_base(params["point"], "params.point")
            else:
                _fail("params.region", "type=%d（侦察/巡逻）必须给出 region 或 point"
                      % command_type)
        else:
            if not isinstance(region, (list, tuple)) or len(region) < 3:
                _fail("params.region", "至少需要三个点")
            for point_index, point in enumerate(region):
                normalize_base(point, "params.region[%d]" % point_index)
    labels = config.get("manual_command.type_labels") or {}
    return ManualCommand(
        battle_id=battle_id, team_id=team_id, text=text, index=index,
        command_type=command_type, command_ids=[int(v) for v in ids],
        params=params, type_label=str(labels.get(str(command_type)) or ""))


# ---------------------------------------------------------------------------
# 概要 / 详细信息响应
# ---------------------------------------------------------------------------
def _top_dict(top_task: Any) -> Optional[Dict[str, Any]]:
    if top_task is None:
        return None
    if hasattr(top_task, "to_dict"):
        return top_task.to_dict()
    if isinstance(top_task, dict):
        return dict(top_task)
    return None


def _goal_payload(top: Optional[Dict[str, Any]]) -> Optional[Dict[str, Any]]:
    if not top:
        return None
    points = top.get("area_points") or []
    return {
        "goal_id": top.get("goal_id"),
        "goal_type": top.get("goal_type"),
        "goal_name": top.get("goal_name") or GOAL_TYPE_LABELS.get(
            int(top.get("goal_type") or 0), ""),
        "area_points": [dict(point) for point in points],
    }


def _side_block(link: PlatformLink, team_id: int, top: Optional[Dict[str, Any]],
                polygon: Optional[List[List[float]]],
                bounds: Optional[Sequence[float]],
                formation_id: int) -> Dict[str, Any]:
    records = [record for record in sorted(link.records.values(),
                                           key=lambda item: item.car_id)
               if record.team_id == team_id]
    actor_source = str(link.config.get("summary.actor_id_source", "robot_no"))
    items = []
    inarea = 0
    for record in records:
        position = list(record.position)
        inside = bool(polygon and _inside_polygon(position, polygon))
        if inside:
            inarea += 1
        actor_id = record.car_id
        if actor_source == "robot_no" and record.robot_no is not None:
            actor_id = int(record.robot_no)
        item: Dict[str, Any] = {
            "formation_id": record.formation_id if record.formation_id is not None
            else formation_id,
            "actor_id": actor_id,
            # 22_need 的 CarID 与 11_safe 的 actor_id 不保证同一编码；
            # 两个都给出，联调方按自己的映射选取，不在代码里强行相等。
            "car_id": record.car_id,
            "team_id": record.team_id,
            "actor_name": record.name,
            "actor_type": record.actor_type,
            "alive_state": 0 if record.alive else 1,
            "command_type": record.command_text or record.command_type or "",
            "target_id": int(record.target_id or 0),
            "position": [round(position[0], 3), round(position[1], 3),
                         round(position[2], 3)],
            "inarea": inside,
        }
        if record.target_position:
            item["target_position"] = [round(v, 3)
                                       for v in record.target_position[:3]]
        if bounds and len(bounds) == 4:
            minx, miny, maxx, maxy = [float(v) for v in bounds]
            width = maxx - minx or 1.0
            height = maxy - miny or 1.0
            item["left"] = round((position[0] - minx) / width * 100.0, 3)
            item["top"] = round((maxy - position[1]) / height * 100.0, 3)
            if record.target_position:
                item["target_left"] = round(
                    (record.target_position[0] - minx) / width * 100.0, 3)
                item["target_top"] = round(
                    (maxy - record.target_position[1]) / height * 100.0, 3)
        items.append(item)
    side_label = "我方" if team_id == 1 else "对方"
    goal = None
    if top and int(top.get("team_id") or 0) == team_id:
        goal = _goal_payload(top)
    info = ("当前%s力量 %d/%d 存活。" % (side_label, sum(
        1 for item in items if item["alive_state"] == 0), len(items))
        if items else "当前%s态势未知。" % side_label)
    info1 = ""
    if top:
        info1 = "%s：%s。" % (side_label, top.get("goal_name")
                              or GOAL_TYPE_LABELS.get(
                                  int(top.get("goal_type") or 0), ""))
    return {
        "info": info,
        "info1": info1,
        "current_top_goal": goal,
        "list": items,
        "alivesize": sum(1 for item in items if item["alive_state"] == 0),
        "totalsize": len(items),
        "inareasize": inarea,
    }


def build_summary(link: PlatformLink, top_task: Any = None, *,
                  now: Optional[float] = None,
                  current_time: Optional[str] = None,
                  control_mode: Optional[str] = None,
                  command_png: Optional[str] = None,
                  stronghold: Optional[Dict[str, Any]] = None) -> Dict[str, Any]:
    """构造 11_safe 概要信息响应（图 4 / 表 3~表 4）。"""
    config = link.config
    top = _top_dict(top_task) or _top_dict(link.top_task)
    polygon = None
    if top:
        points = top.get("area_points") or []
        if len(points) >= 3:
            polygon = [[float(point["x"]), float(point["y"])] for point in points]
    bounds = config.get("summary.map_bounds")
    formation_id = int(config.get("summary.formation_id", 1) or 1)
    if current_time is None:
        seconds = int(now if now is not None else link.sim_s)
        current_time = "%02d:%02d" % (seconds // 60, seconds % 60)
    if control_mode is None:
        control_mode = str(config.get("summary.control_mode", "intelligent"))
    if command_png is None:
        command_png = str(config.get("summary.command_png", ""))
    if stronghold is None:
        stronghold = copy.deepcopy(config.get("summary.stronghold") or {})
    if isinstance(stronghold, dict) and not stronghold.get("position") and polygon:
        center = _polygon_centroid([{"x": point[0], "y": point[1], "z": 0.0}
                                    for point in polygon])
        stronghold["position"] = [round(center[0], 3), round(center[1], 3), 0.0]
    return {
        "success": True,
        "data": {
            "battle_id": link.battle_id,
            "seg_no": link.seq,
            "states": [],
            "command": {},
            "blue": _side_block(link, 1, top, polygon, bounds, formation_id),
            "red": _side_block(link, 2, top, polygon, bounds, formation_id),
            "StrongholdInfo": stronghold,
            "current_time": current_time,
            "control_mode": control_mode,
            "commandPng": command_png,
        },
    }


def build_detail(link: PlatformLink, top_task: Any = None, *,
                 since_seq: int = 0, now: Optional[float] = None,
                 current_time: Optional[str] = None,
                 control_mode: Optional[str] = None,
                 command_png: Optional[str] = None,
                 stronghold: Optional[Dict[str, Any]] = None) -> Dict[str, Any]:
    """构造 11_safe 详细信息响应（图 5 / 表 5）。

    ``since_seq`` 是上次响应已返回的事件条数；只返回其后的新事件，避免
    对局中反复拉取全量历史。
    """
    start = max(0, int(since_seq or 0))
    events = []
    for event in link.events[start:]:
        row = {
            "event_id": event.get("event_id"),
            "event_type": int(event.get("event_type") or 0),
            "event_time": event.get("event_time"),
            "origin_actor_id": int(event.get("origin_actor_id") or 0),
            "origin_actor_name": event.get("origin_actor_name") or "",
            "origin_team_id": int(event.get("origin_team_id") or 0),
            "target_actor_id": int(event.get("target_actor_id") or 0),
            "target_actor_name": event.get("target_actor_name") or "",
            "target_team_id": int(event.get("target_team_id") or 0),
        }
        if row["event_type"] == 2:
            row["damage"] = int(event.get("damage") or 0)
        events.append(row)
    summary = build_summary(link, top_task, now=now,
                            current_time=current_time,
                            control_mode=control_mode,
                            command_png=command_png,
                            stronghold=stronghold)
    data = summary["data"]
    return {
        "success": True,
        "data": {
            "battle_id": link.battle_id,
            "seq_no": len(link.events),
            "next_seq": len(link.events),
            "states": [],
            "events": events,
            # “包含 command 接口的所有信息”：把概要 data 原样放在
            # data.command 下，同时保留一级 blue/red，兼容两种读法。
            "command": data,
            "blue": data["blue"],
            "red": data["red"],
            "StrongholdInfo": data["StrongholdInfo"],
            "current_time": data["current_time"],
            "control_mode": data["control_mode"],
            "commandPng": data["commandPng"],
        },
    }


def success_payload(**fields: Any) -> Dict[str, Any]:
    return dict({"success": True}, **fields)


def error_payload(message: str, **fields: Any) -> Dict[str, Any]:
    return dict({"success": False, "error": message}, **fields)
