# -*- coding: utf-8 -*-
"""平台通信协议适配层（22_need.docx）。

本模块把《通信协议消息定义文档》（22_need）中与无人平台直接相关的六类
业务消息做成可校验、可收发、可回写运行状态的接口：

    平台 → 指控（接收）
        UploadCarlnfo   上传车辆数据（无人车）
        UploadUAVInfo   上传无人机数据（无人机）
        UpHit           击中伤害来源
        UpEnd           对局结束
    指控 → 平台（下发）
        A2U             下发车辆指令（无人车）
        A2UAV           下发无人机指令（无人机）

边界写死在这里，避免把“文档里的字段”说成“已经联调”：

  * 字段名、拼写、范围照 22_need 原表。原文的 ``CarlD``/``CarID`` 两种
    拼写都接收，发出时按原表；``CurrentDistacne``、``TaglsEnemy`` 等原文
    拼写作为规范名，常见写法只作为输入别名。
  * 22_need 引用了 ``Base``、``RectCoord``、``BulletType``、``WorkState``、
    ``GearAndControl``、``Weather``，但没有给出枚举全集；本层按整数原样
    透传，不擅自补枚举值。唯一例外是 ``Base``：按“x/y/z 三分量”解析，
    这是来源文档中唯一能确认的结构。
  * 22_need 没有规定单位、坐标系和 CarID 编码。本模块把这些全部做成
    ``config/platform_link.json`` 的可配置项：默认 ``CarID = 阵营×100 +
    机器人编号``（与文档示例 101/201 一致），默认场景坐标即米、正北为 0°、
    顺时针增大。真实联调只需改配置，不改消息代码。
  * 本地 MockFleet 仍是运动替身。本层可以把替身的位姿/弹药/电量合成
    22_need 上报，用于验证接收链路；也可以由外部直接 ``ingest()`` 真实
    报文。两条路都走同一套校验和状态回写，不另写一份“演示版解析”。

时间口径：``sim_s`` 是本层仿真秒（整数或浮点），不是服务器时间；
``event_time`` 按配置的 ``event_time_base + sim_s`` 生成，仅用于 11_safe
详细信息接口的展示。
"""

from __future__ import annotations

import copy
import json
import math
from dataclasses import dataclass, field
from datetime import datetime, timedelta
from pathlib import Path
from typing import Any, Dict, Iterable, List, Optional, Sequence, Tuple

from .errors import WireError

from types import SimpleNamespace
platform_params = SimpleNamespace(LEGACY_ALIASES={'TANK':'MBT','PLANE':'FWUAV'},
    normalize=lambda value: {'TANK':'MBT','PLANE':'FWUAV'}.get(str(value).upper(),str(value).upper()))

PROTOCOL = "platform-link/2026-11"

MESSAGE_TYPES = ("UploadCarlnfo", "UploadUAVInfo", "UpHit", "UpEnd", "A2U", "A2UAV")
INBOUND_TYPES = ("UploadCarlnfo", "UploadUAVInfo", "UpHit", "UpEnd")
OUTBOUND_TYPES = ("A2U", "A2UAV")

DEFAULT_CONFIG_PATH = Path(__file__).resolve().parent.parent / "config" / "platform_link.json"

# 22_need 的四个公共类型只确认到“三分量”与“四个角点”，这里只做结构
# 归一化，不补枚举。
DEFAULT_CONFIG: Dict[str, Any] = {
    "format": "platform-link-config/v1",
    "source_documents": ["11_safe.docx", "22_need.docx"],
    "battle_id": "1753071234",
    "team_id": 1,
    "red_team_id": 2,
    "client_id": "ai-server",
    "car_id": {
        "rule": "team_prefix",
        "team_stride": 100,
        "explicit_field": "car_id",
        "allow_explicit": True,
    },
    "class_bindings": {
        "UGV": {"family": "ugv", "inbound": "UploadCarlnfo", "outbound": "A2U",
                "actor_type": 0},
        "MBT": {"family": "ugv", "inbound": "UploadCarlnfo", "outbound": "A2U",
                "actor_type": 0},
        "FWUAV": {"family": "uav", "inbound": "UploadUAVInfo", "outbound": "A2UAV",
                  "actor_type": 0},
        "QUAV": {"family": "uav", "inbound": "UploadUAVInfo", "outbound": "A2UAV",
                 "actor_type": 0},
    },
    "frames": {
        # 22_need 只写“0~360”，没有写零方向。默认取正北 0°、顺时针增大，
        # 与同文档 WindDir 的口径一致；场景坐标 x 向东、y 向北。
        "zero_axis": "north",
        "clockwise": True,
        "speed_scale": 1.0,
        "control_type": 1,
        "steer_wheel": 0.0,
        "default_uav_altitude_m": 0.0,
        "identify_by_default": False,
        "identify_jtypes": ["recon", "patrol"],
    },
    "telemetry": {
        "coordinate_mode": "scene",
        "strict_battle_id": True,
        "auto_register_unknown": True,
        "gasoline_from_battery": True,
        "sync_battery_from_fuel": True,
        "sync_ammo": True,
        "zero_fuel_is_dead": False,
        "detection_dedupe_m": 5.0,
        "local_telemetry": {
            "emit_ugv": True,
            "emit_uav": True,
            "forward_targets": False,
        },
    },
    "goal_window_margin_s": 120.0,
    "goal_type_map": {
        "1": {"task_type": "T-SEC", "target_kind": "area", "goal_name": "编队机动",
              "priority": 3, "min_units": 2, "max_units": None,
              "duration_s": 160.0, "params": {}},
        "2": {"task_type": "T-RCN", "target_kind": "area", "goal_name": "协同侦查",
              "priority": 3, "min_units": 2, "max_units": None,
              "duration_s": 180.0, "params": {}},
        "3": {"task_type": "T-ASL", "target_kind": "point", "goal_name": "协同DJJ",
              "priority": 3, "min_units": 3, "max_units": None,
              "duration_s": 140.0,
              "params": {"effect": "damage", "payload_required": 4.0,
                         "required_level": 6.0, "required_duration": 10.0}},
        "4": {"task_type": "T-HLD", "target_kind": "point", "goal_name": "要地DKK",
              "priority": 3, "min_units": 1, "max_units": None,
              "duration_s": 180.0, "params": {}},
        "5": {"task_type": "T-PTL", "target_kind": "patrol_area",
              "goal_name": "巡逻值守", "priority": 3, "min_units": 2,
              "max_units": None, "duration_s": 180.0,
              "params": {"follow_boundary": True, "cycles": 1}},
    },
    "manual_command": {
        "index_to_types": {"0": [4, 5], "1": [3, 6], "2": [1, 2]},
        "type_labels": {"1": "侦察", "2": "巡逻", "3": "驻守", "4": "掩护",
                        "5": "JHH", "6": "ZLL"},
        "default_speed_ratio": 0.6,
        "uav_identify_types": [1, 2],
        "jhh_type": 5,
    },
    "command_labels": {
        "patrol": "巡逻",
        "recon": "侦察",
        "blockade": "封控",
        "hold": "坚守",
        "assault": "突击",
        "T-PTL": "巡逻值守",
        "T-RCN": "协同侦查",
        "T-SEC": "区域封控",
        "T-HLD": "要点坚守",
        "T-ASL": "机动突击",
    },
    "summary": {
        "control_mode": "intelligent",
        "command_png": "/static/img/command.png",
        "formation_id": 1,
        "actor_id_source": "robot_no",
        "default_speed_mps": 6.0,
        "stronghold": {
            "red_occupy_time": 0,
            "blue_occupy_time": 0,
            "stronghold_scope": 0,
            "occupy_victory_time": 0,
            "position": None,
        },
        "map_bounds": None,
        "event_time_base": "2026-07-29T16:35:21",
    },
    "max_events": 5000,
    "max_outbox": 100000,
}


def _deep_merge(base: Dict[str, Any], override: Optional[Dict[str, Any]]) -> Dict[str, Any]:
    out = copy.deepcopy(base)
    for key, value in (override or {}).items():
        if isinstance(value, dict) and isinstance(out.get(key), dict):
            out[key] = _deep_merge(out[key], value)
        else:
            out[key] = copy.deepcopy(value)
    return out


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
        _fail(path, "不能小于 %s，实际为 %r" % (minimum, value))
    if maximum is not None and float(number) > maximum:
        _fail(path, "不能大于 %s，实际为 %r" % (maximum, value))
    return number


def _boolean(value: Any, path: str) -> bool:
    if type(value) is not bool:
        _fail(path, "必须是布尔值，实际为 %r" % (value,))
    return value


def _string(value: Any, path: str, *, allow_empty: bool = False) -> str:
    if not isinstance(value, str):
        _fail(path, "必须是字符串，实际为 %r" % (value,))
    if not allow_empty and not value.strip():
        _fail(path, "不能为空")
    return value


def normalize_base(value: Any, path: str) -> Dict[str, float]:
    """Base：按 x/y/z 三分量解析；接受 ``{x,y,z}`` 或 ``[x,y,z]``。"""
    if isinstance(value, dict):
        if "x" not in value or "y" not in value:
            _fail(path, "Base 至少需要 x、y；z 缺省为 0")
        x = _number(value.get("x"), path + ".x")
        y = _number(value.get("y"), path + ".y")
        z = _number(value.get("z", 0.0), path + ".z")
        return {"x": x, "y": y, "z": z}
    if isinstance(value, (list, tuple)) and len(value) in (2, 3):
        x = _number(value[0], path + "[0]")
        y = _number(value[1], path + "[1]")
        z = _number(value[2], path + "[2]") if len(value) == 3 else 0.0
        return {"x": x, "y": y, "z": z}
    _fail(path, "Base 必须是 {x, y, z} 或 [x, y, z]")
    return {}  # pragma: no cover


def normalize_rect(value: Any, path: str) -> Dict[str, Dict[str, float]]:
    """RectCoord：PointA~PointD 四个角点。"""
    if isinstance(value, dict):
        keys = ("PointA", "PointB", "PointC", "PointD")
        missing = [key for key in keys if key not in value]
        if missing:
            _fail(path, "RectCoord 缺少 %s" % ", ".join(missing))
        return {key: normalize_base(value[key], "%s.%s" % (path, key))
                for key in keys}
    if isinstance(value, (list, tuple)) and len(value) == 4:
        return {"Point%s" % chr(ord("A") + index):
                normalize_base(point, "%s[%d]" % (path, index))
                for index, point in enumerate(value)}
    _fail(path, "RectCoord 必须是 {PointA..PointD} 或四个点的数组")
    return {}  # pragma: no cover


# ---------------------------------------------------------------------------
# 字段表：名称、类型、必填、范围
#
# kind: int / float / bool / base / rect / base_list / int_list / bool_list
# ---------------------------------------------------------------------------
_FIELD_SPECS: Dict[str, Dict[str, Any]] = {
    "UploadCarlnfo": {
        "required": ("CarlD", "Coordinate"),
        "aliases": {"CarlD": ("CarID",), "CarID": ("CarlD",),
                    "WindPoWer": ("WindPower",),
                    "TaglsEnemy": ("TagsEnemy",)},
        "fields": {
            "CarlD": ("int", {"minimum": 1}),
            "TagDistance": ("float", {}),
            "TagSpeed": ("float", {}),
            "TagAngle": ("base", {}),
            "Weather": ("int", {}),
            "WindPoWer": ("int", {}),
            "WindDir": ("int", {"minimum": 0, "maximum": 360}),
            "Terrain": ("int", {}),
            "MissionArea": ("rect", {}),
            "Gear": ("int", {}),
            "Bullets": ("int_list", {}),
            "BulletType": ("int", {}),
            "MainCapacity": ("int", {"minimum": 0}),
            "SmokeState": ("int", {"minimum": 0}),
            "GrenadeState": ("int", {"minimum": 0}),
            "Gasoline": ("float", {}),
            "HitChassis": ("float", {"minimum": 0, "maximum": 100}),
            "HitTurret": ("float", {"minimum": 0, "maximum": 100}),
            "HitLeftTrack": ("float", {"minimum": 0, "maximum": 100}),
            "HitRightTrack": ("float", {"minimum": 0, "maximum": 100}),
            "MoveSpeed": ("float", {}),
            "RototeSpeed": ("float", {}),
            "MoveDirection": ("base", {}),
            "WheelSpeed": ("float", {}),
            "Acceleration": ("float", {}),
            "Coordinate": ("base", {}),
            "IsCrash": ("bool", {}),
            "TurretH": ("float", {}),
            "TurretV": ("float", {}),
            "PanoramicSightH": ("float", {}),
            "PanoramicSightV": ("float", {}),
            "IsAi": ("bool", {}),
            "battle_id": ("int", {}),
            "MaxSpeed": ("float", {}),
            "MaxTurretV": ("float", {}),
            "MaxPanoramicSightV": ("float", {}),
            "TagPositions": ("base_list", {}),
            "TaglsEnemy": ("bool_list", {}),
        },
    },
    "A2U": {
        "required": ("CarlD", "ControlType", "MoveDirection", "MoveSpeed"),
        "aliases": {"CarlD": ("CarID",), "CarID": ("CarlD",)},
        "fields": {
            "CarlD": ("int", {"minimum": 1}),
            "ControlType": ("int", {"minimum": 1, "maximum": 2}),
            "MoveDirection": ("float", {"minimum": 0, "maximum": 360}),
            "MoveSpeed": ("float", {}),
            "SteerWheel": ("float", {"minimum": -1, "maximum": 1}),
            "Accelerograph": ("float", {"minimum": 0, "maximum": 1}),
            "Brake": ("float", {"minimum": 0, "maximum": 1}),
            "GearOrControl": ("int", {}),
            "Light": ("int", {"minimum": 0}),
            "TurretY": ("float", {}),
            "TurretX": ("float", {}),
            "PanoramicSightH": ("float", {}),
            "PanoramicSightV": ("float", {}),
            "WorkState": ("int", {}),
            "BulletSwitch": ("int", {}),
            "SmokeState": ("int", {}),
            "Grenade": ("int", {}),
            "OtherParameter": ("int", {}),
            "WorkState_Che": ("int", {}),
        },
    },
    "UploadUAVInfo": {
        "required": ("CarID", "Coordinate"),
        "aliases": {"CarID": ("CarlD",), "CarlD": ("CarID",),
                    "CurrentDistacne": ("CurrentDistance",)},
        "fields": {
            "CarID": ("int", {"minimum": 1}),
            "Coordinate": ("base", {}),
            "Vector": ("base", {}),
            "Acceleration": ("base", {}),
            "Attitude": ("base", {}),
            "RemainingFuelPercent": ("float", {"minimum": 0, "maximum": 100}),
            "IsWorking": ("bool", {}),
            "LeftMissileCount": ("int", {"minimum": 0}),
            "RightMissileCount": ("int", {"minimum": 0}),
            "IdentifiedID": ("int_list", {}),
            "CurrentDistacne": ("float", {"minimum": 0}),
            "NextTargetPoint": ("int", {}),
            "IsAlControl": ("bool", {}),
            "ReservedParam1": ("int", {}),
            "ReservedParam2": ("int", {}),
            "ReservedParam3": ("int", {}),
            "ReservedParam4": ("int", {}),
        },
    },
    "A2UAV": {
        "required": ("CarID", "MoveTags", "Speed"),
        "aliases": {"CarID": ("CarlD",), "CarlD": ("CarID",)},
        "fields": {
            "CarID": ("int", {"minimum": 1}),
            "MoveTags": ("base_list", {}),
            "IsBack": ("bool", {}),
            "Speed": ("float", {}),
            "DefaultState": ("bool", {}),
            "SetHight": ("float", {}),
            "Identify": ("bool", {}),
            "ThermalEffect": ("bool", {}),
            "TagID": ("int", {}),
            "Fire": ("bool", {}),
            "ReservedParam1": ("int", {}),
            "ReservedParam2": ("int", {}),
        },
    },
    "UpHit": {
        "required": ("CarID", "Damage", "Attack_CarlD", "BulletType", "IsDead"),
        "aliases": {"CarID": ("CarlD",), "CarlD": ("CarID",),
                    "Attack_CarlD": ("Attack_CarID",)},
        "fields": {
            "CarID": ("int", {"minimum": 1}),
            "Damage": ("float", {"minimum": 0}),
            "Attack_CarlD": ("int", {"minimum": 0}),
            "BulletType": ("int", {}),
            "IsDead": ("bool", {}),
        },
    },
    "UpEnd": {
        "required": ("State",),
        "aliases": {},
        "fields": {"State": ("int", {})},
    },
}


def _normalize_field(kind: str, value: Any, path: str,
                     options: Dict[str, Any]) -> Any:
    if kind == "int":
        return _number(value, path, integer=True,
                       minimum=options.get("minimum"),
                       maximum=options.get("maximum"))
    if kind == "float":
        return _number(value, path,
                       minimum=options.get("minimum"),
                       maximum=options.get("maximum"))
    if kind == "bool":
        return _boolean(value, path)
    if kind == "base":
        return normalize_base(value, path)
    if kind == "rect":
        return normalize_rect(value, path)
    if kind == "base_list":
        if not isinstance(value, (list, tuple)):
            _fail(path, "必须是 Base 数组")
        return [normalize_base(item, "%s[%d]" % (path, index))
                for index, item in enumerate(value)]
    if kind == "int_list":
        if not isinstance(value, (list, tuple)):
            _fail(path, "必须是整数数组")
        return [_number(item, "%s[%d]" % (path, index), integer=True)
                for index, item in enumerate(value)]
    if kind == "bool_list":
        if not isinstance(value, (list, tuple)):
            _fail(path, "必须是布尔数组")
        return [_boolean(item, "%s[%d]" % (path, index))
                for index, item in enumerate(value)]
    _fail(path, "未知字段类型 %r" % kind)
    return None  # pragma: no cover


def normalize_message(msg_type: str, payload: Any, *,
                      partial: bool = False) -> Dict[str, Any]:
    """按 22_need 字段表校验并归一化一条业务消息。

    ``partial=True`` 时不要求必填字段，供状态回写/查询构造器使用；
    未知字段保留在 ``_extra`` 中而不是丢弃，便于对接方逐步确认。
    """
    if msg_type not in _FIELD_SPECS:
        raise WireError("未知平台消息类型: %r（可选 %s）"
                        % (msg_type, "/".join(MESSAGE_TYPES)))
    if not isinstance(payload, dict):
        _fail(msg_type, "消息体必须是对象")
    spec = _FIELD_SPECS[msg_type]
    fields: Dict[str, Any] = {}
    extra: Dict[str, Any] = {}
    consumed = set()
    for name, (kind, options) in spec["fields"].items():
        path = "%s.%s" % (msg_type, name)
        value = None
        present = False
        if name in payload:
            value, present = payload[name], True
        else:
            for alias in spec["aliases"].get(name, ()):
                if alias in payload:
                    if present:
                        other = payload[alias]
                        if other != value:
                            _fail(path, "字段 %s 与别名 %s 同时出现且取值不同"
                                  % (name, alias))
                    value, present = payload[alias], True
        if present:
            fields[name] = _normalize_field(kind, value, path, options)
            consumed.add(name)
            consumed.update(spec["aliases"].get(name, ()))
        elif not partial and name in spec["required"]:
            _fail(path, "缺少必填字段（22_need 字段表要求）")
    for key, value in payload.items():
        if key not in consumed and not str(key).startswith("_"):
            extra[key] = value
    if extra:
        fields["_extra"] = extra
    return fields


# ---------------------------------------------------------------------------
# 配置
# ---------------------------------------------------------------------------
class PlatformLinkConfig:
    """平台接口配置。缺省值在代码内，文件只覆盖需要调整的项。"""

    def __init__(self, data: Optional[Dict[str, Any]] = None,
                 path: Optional[str] = None):
        self.path = str(path) if path else None
        self.data = _deep_merge(DEFAULT_CONFIG, data or {})

    @classmethod
    def load(cls, path: Optional[str] = None,
             overrides: Optional[Dict[str, Any]] = None,
             use_default_file: bool = True) -> "PlatformLinkConfig":
        data: Dict[str, Any] = {}
        source = Path(path) if path else DEFAULT_CONFIG_PATH
        if path and not source.is_file():
            raise WireError("平台接口配置不存在: %s" % source)
        if (path or use_default_file) and source.is_file():
            try:
                data = json.loads(source.read_text(encoding="utf-8-sig"))
            except (OSError, ValueError) as exc:
                raise WireError("平台接口配置读取失败 %s: %s" % (source, exc))
        if overrides:
            data = _deep_merge(data, overrides)
        return cls(data, path=str(source) if (path or use_default_file) else None)

    def get(self, path: str, default: Any = None) -> Any:
        node: Any = self.data
        for key in path.split("."):
            if not isinstance(node, dict) or key not in node:
                return default
            node = node[key]
        return node

    def binding_for(self, platform_class: str) -> Dict[str, Any]:
        bindings = self.data.get("class_bindings") or {}
        default = {"family": "ugv", "inbound": "UploadCarlnfo",
                   "outbound": "A2U", "actor_type": 0}
        canonical = platform_params.normalize(platform_class) or platform_class
        entry = bindings.get(canonical)
        if entry is None:
            # 旧运行/旧配置可能仍写 TANK/PLANE/WING，读入时归一化，避免
            # 固定翼被当成无人车（family 默认 ugv）而发错报文。
            for legacy, target in platform_params.LEGACY_ALIASES.items():
                if target == canonical and legacy in bindings:
                    entry = bindings[legacy]
                    break
        return dict(default, **dict(entry or {}))

    def family_for(self, platform_class: str) -> str:
        return str(self.binding_for(platform_class).get("family") or "ugv")

    def outbound_for(self, platform_class: str) -> str:
        return str(self.binding_for(platform_class).get("outbound") or "A2U")

    def inbound_for(self, platform_class: str) -> str:
        return str(self.binding_for(platform_class).get("inbound")
                    or "UploadCarlnfo")

    def derive_car_id(self, team_id: int, robot_no: Optional[int]) -> int:
        rule = str(self.get("car_id.rule", "team_prefix"))
        stride = int(self.get("car_id.team_stride", 100) or 100)
        if robot_no is None:
            _fail("car_id", "缺少 robot_no，无法推导 CarID")
        if rule == "team_prefix":
            return int(team_id) * stride + int(robot_no)
        if rule == "team_offset":
            # 阵营连续编号：蓝方 1~50，红方 51~100；仍保持整数且不重复。
            return (int(team_id) - 1) * stride + int(robot_no)
        if rule == "robot_no":
            return int(robot_no)
        if rule == "explicit":
            _fail("car_id", "配置要求显式 car_id，但该平台没有给出")
        _fail("car_id.rule", "未知规则 %r" % rule)
        return 0  # pragma: no cover

    def split_car_id(self, car_id: int) -> Tuple[int, Optional[int]]:
        """CarID → (阵营, 机器人序号)。反推不了时返回 (0, None)。"""
        stride = int(self.get("car_id.team_stride", 100) or 100)
        rule = str(self.get("car_id.rule", "team_prefix"))
        car_id = int(car_id)
        if rule == "team_prefix" and car_id >= stride:
            return car_id // stride, car_id % stride
        if rule == "team_offset" and car_id >= 1:
            return (car_id - 1) // stride + 1, (car_id - 1) % stride + 1
        if rule == "robot_no":
            return int(self.get("team_id", 1)), car_id
        return 0, None

    def battle_id_int(self) -> int:
        text = str(self.get("battle_id", ""))
        digits = "".join(ch for ch in text if ch.isdigit())
        return int(digits) if digits else 0


# ---------------------------------------------------------------------------
# 平台状态
# ---------------------------------------------------------------------------
@dataclass
class PlatformRecord:
    car_id: int
    team_id: int = 1
    robot_no: Optional[int] = None
    platform_class: str = ""
    family: str = "ugv"
    unit_id: str = ""
    name: str = ""
    actor_type: int = 0
    formation_id: Optional[int] = None
    pid: str = ""
    position: List[float] = field(default_factory=lambda: [0.0, 0.0, 0.0])
    yaw_rad: float = 0.0
    speed: float = 0.0
    alive: bool = True
    death_source: str = ""
    ammo: Optional[int] = None
    gasoline: Optional[float] = None
    fuel_percent: Optional[float] = None
    damage: Dict[str, float] = field(default_factory=dict)
    targets: List[Dict[str, Any]] = field(default_factory=list)
    identified: List[int] = field(default_factory=list)
    command_type: str = ""
    command_text: str = ""
    target_id: int = 0
    target_position: Optional[List[float]] = None
    next_target_point: Optional[int] = None
    last_sim_s: float = 0.0
    last_upload: str = ""
    fresh: bool = False
    team_explicit: bool = False
    raw: Dict[str, Any] = field(default_factory=dict)

    def to_dict(self) -> Dict[str, Any]:
        return {
            "car_id": self.car_id,
            "team_id": self.team_id,
            "robot_no": self.robot_no,
            "platform_class": self.platform_class,
            "family": self.family,
            "unit_id": self.unit_id,
            "name": self.name,
            "actor_type": self.actor_type,
            "formation_id": self.formation_id,
            "position": list(self.position),
            "yaw_rad": round(self.yaw_rad, 6),
            "speed": round(self.speed, 4),
            "alive": self.alive,
            "death_source": self.death_source,
            "ammo": self.ammo,
            "gasoline": self.gasoline,
            "fuel_percent": self.fuel_percent,
            "damage": dict(self.damage),
            "targets": [dict(item) for item in self.targets],
            "identified": list(self.identified),
            "command_type": self.command_type,
            "command_text": self.command_text,
            "target_id": self.target_id,
            "target_position": list(self.target_position)
            if self.target_position else None,
            "next_target_point": self.next_target_point,
            "last_sim_s": round(self.last_sim_s, 3),
            "last_upload": self.last_upload,
        }


# ---------------------------------------------------------------------------
# 平台接口
# ---------------------------------------------------------------------------
class PlatformLink:
    """22_need 六类消息的收发、状态回写和 11_safe 响应数据源。"""

    def __init__(self, config: Optional[Any] = None, *,
                 battle_id: Optional[str] = None,
                 team_id: Optional[int] = None):
        if isinstance(config, PlatformLinkConfig):
            self.config = config
        elif isinstance(config, dict):
            self.config = PlatformLinkConfig(config)
        else:
            self.config = PlatformLinkConfig.load(config)
        self.battle_id = str(battle_id if battle_id is not None
                             else self.config.get("battle_id", ""))
        self.team_id = int(team_id if team_id is not None
                           else self.config.get("team_id", 1))
        self.records: Dict[int, PlatformRecord] = {}
        self.by_robot: Dict[int, int] = {}
        self.outbox: List[Dict[str, Any]] = []
        self.events: List[Dict[str, Any]] = []
        self.hits: List[Dict[str, Any]] = []
        self.match: Dict[str, Any] = {"ended": False, "state": None,
                                      "at_s": None}
        self.seq = 0
        self.inbound_count = 0
        self.outbound_count = 0
        self.dropped_events = 0
        self.local_errors = 0
        self.top_task: Optional[Dict[str, Any]] = None
        self.console: Dict[str, Any] = {}
        self.sim_s = 0
        self.record_inbound = False
        self.inbound_log: List[Dict[str, Any]] = []
        self._event_seq = 0
        self._death_pending: List[str] = []

    # ---------------- 注册 ----------------
    def register(self, *, car_id: Optional[int] = None,
                 robot_no: Optional[int] = None,
                 team_id: Optional[int] = None,
                 platform_class: str = "",
                 unit_id: str = "", name: str = "",
                 actor_type: Optional[int] = None,
                 formation_id: Optional[int] = None,
                 pid: str = "", position: Optional[Sequence[float]] = None,
                 yaw_rad: float = 0.0, speed: float = 0.0,
                 team_explicit: bool = False) -> PlatformRecord:
        binding = self.config.binding_for(platform_class)
        team = int(team_id if team_id is not None else
                   (self.console.get("team_id") or self.team_id))
        if car_id is None:
            car_id = self.config.derive_car_id(team, robot_no)
        try:
            car_id = int(car_id)
        except (TypeError, ValueError):
            _fail("car_id", "必须是正整数，实际为 %r" % (car_id,))
        if car_id <= 0:
            _fail("car_id", "必须是正整数，实际为 %r" % (car_id,))
        if car_id in self.records:
            existing = self.records[car_id]
            if robot_no is not None and existing.robot_no not in (None, robot_no):
                _fail("car_id", "CarID %d 已注册为机器人 %s，不能再注册为 %s"
                      % (car_id, existing.robot_no, robot_no))
            return existing
        if robot_no is not None:
            if robot_no in self.by_robot:
                _fail("robot_no", "机器人编号 %d 已注册为 CarID %d"
                      % (robot_no, self.by_robot[robot_no]))
            self.by_robot[int(robot_no)] = car_id
        family = str(binding.get("family") or "ugv")
        record = PlatformRecord(
            car_id=car_id, team_id=team, robot_no=robot_no,
            platform_class=platform_class, family=family,
            unit_id=unit_id or ("robot_%03d" % robot_no if robot_no else ""),
            name=name or unit_id or str(car_id),
            actor_type=int(actor_type if actor_type is not None
                           else binding.get("actor_type", 0) or 0),
            formation_id=formation_id, pid=pid,
            position=[float(v) for v in (position or [0.0, 0.0, 0.0])][:3],
            yaw_rad=float(yaw_rad), speed=float(speed),
            team_explicit=bool(team_explicit))
        while len(record.position) < 3:
            record.position.append(0.0)
        self.records[car_id] = record
        return record

    def record_for_car_id(self, car_id: int) -> Optional[PlatformRecord]:
        return self.records.get(int(car_id))

    def record_for_pid(self, pid: str) -> Optional[PlatformRecord]:
        for record in self.records.values():
            if record.pid == pid:
                return record
        return None

    def set_top_task(self, top_task: Any) -> None:
        """登记 11_safe 顶级任务；兼容 TopTask 对象与 plain dict。"""
        if hasattr(top_task, "to_dict"):
            data = top_task.to_dict()
        elif isinstance(top_task, dict):
            data = dict(top_task)
        else:
            raise WireError("top_task 必须是 TopTask 或对象")
        self.top_task = data
        self.console = dict(data)
        if data.get("battle_id") is not None:
            self.battle_id = str(data["battle_id"])
        if data.get("team_id") is not None:
            self.team_id = int(data["team_id"])
        for record in self.records.values():
            if not record.team_explicit:
                record.team_id = self.team_id

    # ---------------- 方向换算 ----------------
    def yaw_to_direction(self, yaw_rad: float) -> float:
        """项目 yaw（+x 为 0，逆时针）→ 22_need MoveDirection（0~360）。"""
        deg = math.degrees(float(yaw_rad))
        zero_axis = str(self.config.get("frames.zero_axis", "north")).lower()
        clockwise = bool(self.config.get("frames.clockwise", True))
        if zero_axis == "north":
            # 正北 0°、顺时针时：yaw=90°（正北）→0°，yaw=0°（正东）→90°。
            deg = 90.0 - deg
            if not clockwise:
                deg = -deg
        elif zero_axis == "east":
            if clockwise:
                deg = -deg
        else:
            _fail("frames.zero_axis", "只支持 east/north")
        return deg % 360.0

    def direction_to_yaw(self, direction_deg: float) -> float:
        deg = float(direction_deg) % 360.0
        zero_axis = str(self.config.get("frames.zero_axis", "north")).lower()
        clockwise = bool(self.config.get("frames.clockwise", True))
        if zero_axis == "north":
            if not clockwise:
                deg = -deg
            deg = 90.0 - deg
        elif zero_axis == "east":
            if clockwise:
                deg = -deg
        else:
            _fail("frames.zero_axis", "只支持 east/north")
        return math.atan2(math.sin(math.radians(deg)),
                          math.cos(math.radians(deg)))

    # ---------------- 指令下发 ----------------
    def dispatch(self, commands: Iterable[Any], now: float = 0) -> List[Dict[str, Any]]:
        """middle-demo/v2 指令 → A2U / A2UAV 帧，并追加到 outbox。"""
        frames: List[Dict[str, Any]] = []
        for wire in commands or []:
            if not isinstance(wire, dict):
                continue
            command = wire.get("command") if "command" in wire else wire
            if not isinstance(command, dict):
                continue
            frame = self.encode_command(command, now=now,
                                        run_id=wire.get("run_id", ""),
                                        plan_id=wire.get("plan_id", ""))
            if frame is not None:
                frames.append(frame)
        return frames

    def encode_command(self, command: Dict[str, Any], now: float = 0,
                       run_id: str = "", plan_id: str = "") -> Optional[Dict[str, Any]]:
        delivery = dict(command.get("delivery") or {})
        pid = str(command.get("worker_id") or "")
        record = self.record_for_pid(pid) if pid else None
        if record is None and delivery:
            record = self._record_from_delivery(delivery)
        if record is None:
            raise WireError("平台接口：指令 %r 找不到对应平台（worker_id=%r）"
                            % (command.get("command_id"), pid))
        action = str(command.get("action") or "start")
        task = dict(command.get("task") or {})
        goal, altitude = self._goal_of(task, delivery)
        current = list(record.position)
        if goal is None:
            goal = [current[0], current[1], current[2]]
        speed = float(delivery.get("speed") or record.speed or 0.0)
        speed *= float(self.config.get("frames.speed_scale", 1.0) or 1.0)
        if action == "cancel":
            speed = 0.0
        if speed <= 0 and action == "start":
            # 文档没有“平台默认速度”字段；缺省按配置的演示速度，避免
            # 发一条 0 速度的开工指令被平台理解成“原地不动”。
            speed = float(self.config.get("summary.default_speed_mps", 6.0) or 0.0)
        yaw = self._yaw_towards(current[:2], goal[:2], record.yaw_rad)
        direction = self.yaw_to_direction(yaw)
        msg_type = self.config.outbound_for(record.platform_class)
        jtype = str(task.get("jtype") or task.get("task_type") or "")
        target_id = 0
        if task.get("target_id") is not None:
            try:
                target_id = int(task.get("target_id") or 0)
            except (TypeError, ValueError):
                target_id = 0
        if msg_type == "A2U":
            body: Dict[str, Any] = {
                "CarlD": record.car_id,
                "ControlType": int(self.config.get("frames.control_type", 1) or 1),
                "MoveDirection": round(direction % 360.0, 3),
                "MoveSpeed": round(max(0.0, speed), 3),
            }
            steer = self.config.get("frames.steer_wheel")
            if steer is not None:
                body["SteerWheel"] = round(float(steer), 3)
        else:
            identify = self._identify_for(task, jtype, action)
            body = {
                "CarID": record.car_id,
                "MoveTags": [{"x": float(goal[0]), "y": float(goal[1]),
                              "z": float(altitude)}],
                "IsBack": False,
                "Speed": round(max(0.0, speed), 3),
                "DefaultState": bool(abs(float(altitude)) <= 1e-9),
                "SetHight": round(float(altitude), 3),
                "Identify": bool(identify),
            }
            fire = bool(task.get("fire") or task.get("params", {}).get("fire"))
            if fire or (action == "cancel" and False):
                body["Fire"] = bool(fire)
                body["TagID"] = int(target_id)
        record.command_type = jtype or action
        label = self.config.get("command_labels.%s" % jtype) if jtype else None
        record.command_text = str(task.get("command_text") or label
                                  or jtype or action)
        if target_id:
            record.target_id = target_id
        if action == "cancel":
            record.command_type = ""
            record.command_text = ""
        frame = self._frame(msg_type, record, body, now=now,
                            source="plan", command=command,
                            run_id=run_id, plan_id=plan_id)
        return frame

    @staticmethod
    def _goal_of(task: Dict[str, Any],
                 delivery: Dict[str, Any]) -> Tuple[Optional[List[float]], float]:
        goal = task.get("goal")
        if isinstance(goal, dict):
            x = goal.get("x", delivery.get("pos", [0, 0])[0])
            y = goal.get("y", delivery.get("pos", [0, 0])[1])
            z = goal.get("z", task.get("altitude", 0.0)) or 0.0
            return [float(x), float(y), float(z)], float(z)
        position = task.get("position")
        if isinstance(position, (list, tuple)) and len(position) >= 2:
            z = float(task.get("altitude", 0.0) or 0.0)
            return [float(position[0]), float(position[1]), z], z
        return None, float(task.get("altitude", 0.0) or 0.0)

    @staticmethod
    def _yaw_towards(current: Sequence[float], goal: Sequence[float],
                     fallback: float) -> float:
        dx = float(goal[0]) - float(current[0])
        dy = float(goal[1]) - float(current[1])
        if abs(dx) <= 1e-9 and abs(dy) <= 1e-9:
            return float(fallback)
        return math.atan2(dy, dx)

    def _identify_for(self, task: Dict[str, Any], jtype: str,
                      action: str) -> bool:
        if action == "cancel":
            return False
        if task.get("identify") is not None:
            return bool(task.get("identify"))
        if jtype in (self.config.get("frames.identify_jtypes") or []):
            return True
        return bool(self.config.get("frames.identify_by_default", False))

    def _record_from_delivery(self, delivery: Dict[str, Any]) -> PlatformRecord:
        robot_no = delivery.get("robot_no")
        if robot_no is None:
            raise WireError("平台接口：delivery 缺少 robot_no，无法建立 CarID 映射")
        platform_class = str(delivery.get("kind") or "")
        pid = str(delivery.get("pid") or ("rover_%02d" % int(robot_no)))
        return self.register(
            robot_no=int(robot_no), platform_class=platform_class,
            name=pid,
            pid=pid,
            position=[float(delivery.get("pos", [0, 0])[0]),
                      float(delivery.get("pos", [0, 0])[1]), 0.0],
            speed=float(delivery.get("speed") or 0.0))

    def _frame(self, msg_type: str, record: PlatformRecord,
               body: Dict[str, Any], *, now: float, source: str,
               command: Optional[Dict[str, Any]] = None,
               run_id: str = "", plan_id: str = "") -> Dict[str, Any]:
        normalized = normalize_message(msg_type, body)
        self.seq += 1
        self.outbound_count += 1
        frame: Dict[str, Any] = {
            "protocol": PROTOCOL,
            "seq": self.seq,
            "client_id": str(self.config.get("client_id", "ai-server")),
            "object_id": record.car_id,
            "msg_type": msg_type,
            "battle_id": self.battle_id,
            "team_id": record.team_id,
            "sim_s": round(float(now), 3),
            "source": source,
            "msg": normalized,
        }
        if command:
            for key in ("command_id", "job_id", "attempt", "action"):
                if command.get(key) is not None:
                    frame[key] = command.get(key)
            if run_id:
                frame["run_id"] = run_id
            if plan_id:
                frame["plan_id"] = plan_id
        self.outbox.append(frame)
        if len(self.outbox) > int(self.config.get("max_outbox", 100000) or 100000):
            del self.outbox[:len(self.outbox) // 2]
        return frame

    def enqueue(self, msg_type: str, record: PlatformRecord,
                body: Dict[str, Any], *, now: float = 0,
                source: str = "manual",
                extra: Optional[Dict[str, Any]] = None) -> Dict[str, Any]:
        """把一条人工/外部指令放进下发队列（11_safe 人工 ZKK 命令用）。"""
        frame = self._frame(msg_type, record, body, now=now, source=source)
        if extra:
            frame.update({key: value for key, value in extra.items()
                          if value is not None})
        return frame

    # ---------------- 上报接收 ----------------
    def ingest(self, message: Any, now: Optional[float] = None,
               msg_type: Optional[str] = None) -> Dict[str, Any]:
        """接收一条（或一组）22_need 消息，更新状态并返回处理结果。"""
        if isinstance(message, (list, tuple)):
            return {"applied": [self.ingest(item, now=now, msg_type=msg_type)
                                for item in message]}
        if now is None and isinstance(message, dict) \
                and message.get("sim_s") is not None:
            try:
                now = float(message["sim_s"])
            except (TypeError, ValueError):
                raise WireError("平台消息 sim_s 必须是数字")
        stamp = self.sim_s if now is None else float(now)
        self.sim_s = max(self.sim_s, stamp)
        msg_type, payload, envelope = self._unwrap(message, msg_type)
        normalized = normalize_message(msg_type, payload)
        battle = envelope.get("battle_id", payload.get("battle_id"))
        if battle is not None and self.config.get("telemetry.strict_battle_id", True):
            if str(battle) != str(self.battle_id):
                raise WireError("%s.battle_id=%r 与当前对局 %r 不一致"
                                % (msg_type, battle, self.battle_id))
        self.inbound_count += 1
        if self.record_inbound:
            self.inbound_log.append({"sim_s": stamp, "msg_type": msg_type,
                                     "msg": normalized})
            if len(self.inbound_log) > 2000:
                del self.inbound_log[:1000]
        effects = self._apply(msg_type, normalized, stamp)
        result = {"msg_type": msg_type, "sim_s": stamp,
                  "applied": True, "effects": effects,
                  "car_id": self._car_id_of(normalized)}
        return result

    def _unwrap(self, message: Any,
                msg_type: Optional[str]) -> Tuple[str, Dict[str, Any],
                                                  Dict[str, Any]]:
        if not isinstance(message, dict):
            raise WireError("平台消息必须是对象")
        envelope: Dict[str, Any] = {}
        payload: Any = message
        if isinstance(message.get("msg"), dict):
            envelope = dict(message)
            payload = message["msg"]
            msg_type = (msg_type or message.get("msg_type")
                        or message.get("type"))
        elif msg_type is None and isinstance(message.get("type"), str) \
                and message["type"] in MESSAGE_TYPES:
            envelope = dict(message)
            payload = message.get("data") or message.get("payload") or {}
            msg_type = message["type"]
        elif msg_type is None and len(message) == 1:
            key = next(iter(message))
            if key in MESSAGE_TYPES and isinstance(message[key], dict):
                payload = message[key]
                msg_type = key
        if msg_type is None:
            msg_type = self.infer_type(payload)
        if msg_type not in MESSAGE_TYPES:
            raise WireError("无法识别平台消息类型；可用 msg_type 显式指定 %s"
                            % "/".join(MESSAGE_TYPES))
        if not isinstance(payload, dict):
            raise WireError("%s 消息体必须是对象" % msg_type)
        return str(msg_type), payload, envelope

    @staticmethod
    def infer_type(payload: Dict[str, Any]) -> str:
        if not isinstance(payload, dict):
            raise WireError("平台消息体必须是对象")
        if "State" in payload and len(payload) <= 2:
            return "UpEnd"
        if "Damage" in payload and "IsDead" in payload:
            return "UpHit"
        if "ControlType" in payload:
            return "A2U"
        if "MoveTags" in payload or "SetHight" in payload or "DefaultState" in payload:
            return "A2UAV"
        if "Attitude" in payload or "RemainingFuelPercent" in payload \
                or "IdentifiedID" in payload:
            return "UploadUAVInfo"
        if "TagDistance" in payload or "HitChassis" in payload \
                or "Gear" in payload or "Bullets" in payload:
            return "UploadCarlnfo"
        if "Coordinate" in payload and ("CarID" in payload or "CarlD" in payload):
            # 车辆/无人机都可能有 Coordinate；没有更多特征时按车辆处理。
            return "UploadCarlnfo"
        raise WireError("无法识别平台消息类型，请用 msg_type 指定")

    @staticmethod
    def _car_id_of(normalized: Dict[str, Any]) -> Optional[int]:
        for key in ("CarlD", "CarID"):
            if key in normalized:
                return int(normalized[key])
        return None

    def _record_for_message(self, car_id: int, family: str) -> PlatformRecord:
        record = self.records.get(int(car_id))
        if record is not None:
            return record
        if not self.config.get("telemetry.auto_register_unknown", True):
            raise WireError("未注册的 CarID %d；请先登记编成或开启 auto_register_unknown"
                            % car_id)
        team, robot_no = self.config.split_car_id(int(car_id))
        # register 的 platform_class 决定 family；未知平台按消息族补。
        binding = {"family": family, "inbound": "", "outbound": "A2U",
                   "actor_type": 0}
        platform_class = "UGV" if family == "ugv" else "FWUAV"
        if platform_class not in (self.config.data.get("class_bindings") or {}):
            _fail("class_bindings", "缺少平台类 %s 的绑定" % platform_class)
        record = PlatformRecord(
            car_id=int(car_id), team_id=team or self.team_id,
            robot_no=robot_no, platform_class=platform_class,
            family=family, unit_id="", name=str(car_id),
            actor_type=int(binding.get("actor_type", 0) or 0),
            pid="")
        self.records[int(car_id)] = record
        return record

    def _apply(self, msg_type: str, msg: Dict[str, Any],
               now: float) -> List[Dict[str, Any]]:
        if msg_type == "UpEnd":
            self.match.update(ended=True, state=int(msg["State"]), at_s=now)
            return [{"kind": "match_end", "state": int(msg["State"]),
                     "sim_s": now}]
        car_id = self._car_id_of(msg)
        if car_id is None:
            raise WireError("%s 缺少 CarlD/CarID" % msg_type)
        if msg_type == "UploadCarlnfo":
            record = self._record_for_message(car_id, "ugv")
            return self._apply_ugv(record, msg, now)
        if msg_type == "UploadUAVInfo":
            record = self._record_for_message(car_id, "uav")
            return self._apply_uav(record, msg, now)
        if msg_type == "UpHit":
            record = self._record_for_message(car_id, self._family_of(car_id))
            return self._apply_hit(record, msg, now)
        # A2U/A2UAV 是下行消息，接收端只记录，不应改写平台状态。
        return [{"kind": "outbound_echo", "msg_type": msg_type,
                 "car_id": car_id}]

    def _family_of(self, car_id: int) -> str:
        record = self.records.get(int(car_id))
        return record.family if record is not None else "ugv"

    def _apply_ugv(self, record: PlatformRecord, msg: Dict[str, Any],
                   now: float) -> List[Dict[str, Any]]:
        effects: List[Dict[str, Any]] = []
        if "Coordinate" in msg:
            coordinate = msg["Coordinate"]
            record.position = [float(coordinate["x"]), float(coordinate["y"]),
                               float(coordinate["z"])]
            effects.append({"kind": "position", "car_id": record.car_id})
        if "MoveDirection" in msg:
            record.yaw_rad = self.direction_to_yaw(msg["MoveDirection"]["z"])
        if "MoveSpeed" in msg:
            record.speed = float(msg["MoveSpeed"])
        if "Gasoline" in msg:
            record.gasoline = float(msg["Gasoline"])
        if "MainCapacity" in msg:
            record.ammo = int(msg["MainCapacity"])
        for key in ("HitChassis", "HitTurret", "HitLeftTrack", "HitRightTrack"):
            if key in msg:
                record.damage[key] = float(msg[key])
        if "Bullets" in msg and record.ammo is None:
            record.ammo = int(sum(msg["Bullets"]))
        if "TagPositions" in msg:
            positions = msg["TagPositions"]
            flags = msg.get("TaglsEnemy") or []
            if flags and len(flags) != len(positions):
                raise WireError("UploadCarlnfo.TaglsEnemy 与 TagPositions 长度不一致"
                                "（%d vs %d）" % (len(flags), len(positions)))
            targets = []
            for index, point in enumerate(positions):
                enemy = bool(flags[index]) if index < len(flags) else False
                targets.append({"position": [float(point["x"]), float(point["y"]),
                                             float(point["z"])],
                                "enemy": enemy, "last_s": now})
            effects.extend(self._observe_positions(record, targets, now))
        record.last_upload = "UploadCarlnfo"
        record.last_sim_s = now
        record.fresh = True
        record.raw = msg
        return effects

    def _apply_uav(self, record: PlatformRecord, msg: Dict[str, Any],
                   now: float) -> List[Dict[str, Any]]:
        effects: List[Dict[str, Any]] = []
        if "Coordinate" in msg:
            coordinate = msg["Coordinate"]
            record.position = [float(coordinate["x"]), float(coordinate["y"]),
                               float(coordinate["z"])]
            effects.append({"kind": "position", "car_id": record.car_id})
        if "Attitude" in msg:
            record.yaw_rad = self.direction_to_yaw(msg["Attitude"]["z"])
        if "Vector" in msg:
            vector = msg["Vector"]
            record.speed = math.sqrt(float(vector["x"]) ** 2
                                     + float(vector["y"]) ** 2
                                     + float(vector["z"]) ** 2)
        if "RemainingFuelPercent" in msg:
            record.fuel_percent = float(msg["RemainingFuelPercent"])
            if self.config.get("telemetry.zero_fuel_is_dead", False) \
                    and record.fuel_percent <= 0 and record.alive:
                record.alive = False
                record.death_source = "fuel"
                self._death_pending.append(record.pid)
                effects.append({"kind": "death", "car_id": record.car_id,
                                "cause": "fuel"})
        if "LeftMissileCount" in msg or "RightMissileCount" in msg:
            record.ammo = int(msg.get("LeftMissileCount", 0)) + int(
                msg.get("RightMissileCount", 0))
        if "IsWorking" in msg and not bool(msg["IsWorking"]) and record.alive:
            # IsWorking=false 只说明工况异常，不直接判死；保留 alive，
            # 由 UpHit.IsDead 或燃料/人工处置决定最终状态。
            effects.append({"kind": "working_abnormal", "car_id": record.car_id})
        if "IdentifiedID" in msg:
            effects.extend(self._observe_ids(record, list(msg["IdentifiedID"]), now))
        if "NextTargetPoint" in msg:
            record.next_target_point = int(msg["NextTargetPoint"])
        record.last_upload = "UploadUAVInfo"
        record.last_sim_s = now
        record.fresh = True
        record.raw = msg
        return effects

    def _observe_positions(self, record: PlatformRecord,
                           targets: List[Dict[str, Any]],
                           now: float) -> List[Dict[str, Any]]:
        """对比本次/上次目标点，生成发现（1）与丢失视野（4）事件。"""
        dedupe = float(self.config.get("telemetry.detection_dedupe_m", 5.0) or 5.0)
        effects: List[Dict[str, Any]] = []
        previous = [dict(item) for item in record.targets]
        matched_previous = set()
        new_targets: List[Dict[str, Any]] = []
        for target in targets:
            found = None
            for index, old in enumerate(previous):
                if index in matched_previous:
                    continue
                if math.dist(target["position"][:2], old["position"][:2]) <= dedupe \
                        and bool(target["enemy"]) == bool(old.get("enemy")):
                    found = index
                    break
            if found is not None:
                matched_previous.add(found)
                old = previous[found]
                merged = dict(old)
                merged.update(position=target["position"], last_s=now)
                new_targets.append(merged)
            else:
                new_targets.append(dict(target))
                if target["enemy"]:
                    if record.target_position is None:
                        record.target_position = list(target["position"])
                    event = self._append_event(
                        1, origin_id=record.car_id,
                        target_id=0, target_position=target["position"],
                        sim_s=now)
                    effects.append({"kind": "event", "event_type": 1,
                                    "event": event})
        for index, old in enumerate(previous):
            if index in matched_previous:
                continue
            if old.get("enemy"):
                event = self._append_event(
                    4, origin_id=record.car_id, target_id=0,
                    target_position=old.get("position"), sim_s=now)
                effects.append({"kind": "event", "event_type": 4,
                                "event": event})
        record.targets = new_targets
        return effects

    def _observe_ids(self, record: PlatformRecord, ids: List[int],
                     now: float) -> List[Dict[str, Any]]:
        effects: List[Dict[str, Any]] = []
        previous = set(record.identified)
        current = {int(value) for value in ids}
        for target_id in sorted(current - previous):
            event = self._append_event(1, origin_id=record.car_id,
                                       target_id=target_id, sim_s=now)
            effects.append({"kind": "event", "event_type": 1, "event": event})
        for target_id in sorted(previous - current):
            event = self._append_event(4, origin_id=record.car_id,
                                       target_id=target_id, sim_s=now)
            effects.append({"kind": "event", "event_type": 4, "event": event})
        record.identified = sorted(current)
        return effects

    def _apply_hit(self, record: PlatformRecord, msg: Dict[str, Any],
                   now: float) -> List[Dict[str, Any]]:
        damage = float(msg["Damage"])
        attacker = int(msg["Attack_CarlD"])
        bullet = int(msg["BulletType"])
        is_dead = bool(msg["IsDead"])
        record.damage["last_hit"] = damage
        record.damage["last_attacker"] = attacker
        record.damage["last_bullet"] = bullet
        hit = {"car_id": record.car_id, "damage": damage,
               "attacker": attacker, "bullet_type": bullet,
               "is_dead": is_dead, "sim_s": now}
        self.hits.append(hit)
        effects: List[Dict[str, Any]] = [{"kind": "hit", **hit}]
        event = self._append_event(2, origin_id=attacker,
                                   target_id=record.car_id,
                                   damage=int(math.floor(damage + 0.5)),
                                   sim_s=now)
        effects.append({"kind": "event", "event_type": 2, "event": event})
        if is_dead and record.alive:
            record.alive = False
            record.death_source = "hit"
            if record.pid:
                self._death_pending.append(record.pid)
            effects.append({"kind": "death", "car_id": record.car_id,
                            "cause": "hit"})
        record.last_upload = "UpHit"
        record.last_sim_s = now
        record.fresh = True
        return effects

    # ---------------- 事件（11_safe 详细信息） ----------------
    def _append_event(self, event_type: int, *, origin_id: int,
                      target_id: int, damage: Optional[int] = None,
                      target_position: Optional[Sequence[float]] = None,
                      sim_s: float = 0) -> Dict[str, Any]:
        origin = self.records.get(int(origin_id))
        target = self.records.get(int(target_id)) if target_id else None
        self._event_seq += 1
        event = {
            "event_id": "%s:%d:%d:%d:%d:%d" % (
                self.battle_id, int(sim_s), event_type, origin_id, target_id,
                self._event_seq),
            "event_type": int(event_type),
            "event_time": self._event_time(sim_s),
            "origin_actor_id": int(origin_id),
            "origin_actor_name": (origin.name if origin else str(origin_id)),
            "origin_team_id": (origin.team_id if origin else 0),
            "target_actor_id": int(target_id),
            "target_actor_name": (target.name if target else
                                  (str(target_id) if target_id else "")),
            "target_team_id": (target.team_id if target else 0),
        }
        if event_type == 2:
            event["damage"] = int(damage or 0)
        if target_position is not None:
            event["target_position"] = [float(v) for v in target_position]
        self.events.append(event)
        limit = int(self.config.get("max_events", 5000) or 5000)
        if len(self.events) > limit:
            del self.events[:len(self.events) - limit]
            self.dropped_events += 1
        return event

    def _event_time(self, sim_s: float) -> str:
        base = str(self.config.get("summary.event_time_base",
                                   "2026-07-29T16:35:21"))
        try:
            stamp = datetime.fromisoformat(base)
        except ValueError:
            stamp = datetime(2026, 7, 29, 16, 35, 21)
        stamp = stamp + timedelta(seconds=float(sim_s))
        return stamp.strftime("%Y-%m-%d %H:%M:%S")

    # ---------------- 本地替身 → 22_need 上报 ----------------
    def ingest_fleet(self, fleet: Any, now: float,
                     core: Optional[Any] = None) -> List[Dict[str, Any]]:
        """把本地 MockFleet 状态合成 22_need 上报并走同一接收链。

        这不是“真实平台已上报”，而是本地替身的可重复接口演练：外部联调
        可直接调用 ``ingest()`` 推真实报文，不再需要本方法。
        """
        if not self.config.get("telemetry.local_telemetry.emit_ugv", True) \
                and not self.config.get("telemetry.local_telemetry.emit_uav", True):
            return []
        results: List[Dict[str, Any]] = []
        fleet_platforms = getattr(fleet, "platforms", {}) or {}
        for record in list(self.records.values()):
            if not record.pid:
                continue
            state = fleet_platforms.get(record.pid)
            if not isinstance(state, dict):
                continue
            alive = not bool(state.get("dead"))
            if not alive and record.alive:
                record.alive = False
                record.death_source = "local_sim"
                if record.pid:
                    self._death_pending.append(record.pid)
            pos = state.get("pos") or (record.position[0], record.position[1])
            z = float(state.get("z", record.position[2]) or 0.0)
            yaw = float(state.get("yaw", record.yaw_rad) or 0.0)
            battery = float(state.get("battery", 0.0) or 0.0)
            ammo = int(state.get("ammo", record.ammo or 0) or 0)
            record.position = [float(pos[0]), float(pos[1]), z]
            record.yaw_rad = yaw
            record.speed = float(state.get("speed", record.speed) or record.speed)
            if record.family == "ugv":
                if not self.config.get("telemetry.local_telemetry.emit_ugv", True):
                    continue
                message = {
                    "CarlD": record.car_id,
                    "Coordinate": {"x": float(pos[0]), "y": float(pos[1]),
                                   "z": z},
                    "MoveDirection": {"x": 0.0, "y": 0.0,
                                      "z": round(self.yaw_to_direction(yaw), 3)},
                    "MoveSpeed": round(max(0.0, record.speed), 3),
                    "battle_id": self.config.battle_id_int(),
                    "IsAi": True,
                    "MainCapacity": ammo,
                    "Bullets": [ammo] + [0] * 5,
                }
                if self.config.get("telemetry.gasoline_from_battery", True):
                    message["Gasoline"] = round(battery, 3)
                for key in ("HitChassis", "HitTurret", "HitLeftTrack",
                            "HitRightTrack"):
                    if key in record.damage:
                        message[key] = record.damage[key]
                if self.config.get("telemetry.local_telemetry.forward_targets", False):
                    enemy_targets = [item for item in record.targets
                                     if item.get("enemy")]
                    if enemy_targets:
                        message["TagPositions"] = [
                            {"x": item["position"][0], "y": item["position"][1],
                             "z": item["position"][2]}
                            for item in enemy_targets]
                        message["TaglsEnemy"] = [True] * len(enemy_targets)
            else:
                if not self.config.get("telemetry.local_telemetry.emit_uav", True):
                    continue
                capacity = (core.energy_capacity.get(record.pid)
                            if core is not None else None) or 100.0
                fuel = (battery / float(capacity) * 100.0) if capacity else 0.0
                message = {
                    "CarID": record.car_id,
                    "Coordinate": {"x": float(pos[0]), "y": float(pos[1]),
                                   "z": z},
                    "Vector": {"x": 0.0, "y": 0.0, "z": 0.0},
                    "Acceleration": {"x": 0.0, "y": 0.0, "z": 0.0},
                    "Attitude": {"x": 0.0, "y": 0.0,
                                 "z": round(math.degrees(yaw), 3)},
                    "RemainingFuelPercent": round(max(0.0, min(100.0, fuel)), 3),
                    "IsWorking": alive,
                    "LeftMissileCount": ammo // 2,
                    "RightMissileCount": ammo - ammo // 2,
                    "IdentifiedID": list(record.identified),
                    "IsAlControl": True,
                }
            try:
                results.append(self.ingest(message, now=now))
            except WireError:
                # 本地替身的单个字段超出 22_need 范围时不能把整轮运行打断；
                # 真实接口仍由 ingest() 严格拒绝。
                self.local_errors += 1
                continue
        return results

    # ---------------- 状态回写 ----------------
    def take_new_deaths(self) -> List[str]:
        dead, self._death_pending = self._death_pending, []
        return dead

    def apply_to_core(self, core: Any) -> List[str]:
        """把接收到的平台状态回写到协调器平台对象，返回新判死 pid。"""
        deaths: List[str] = []
        for record in self.records.values():
            if not record.fresh:
                # 没有本轮上报的平台保持协调器现有位姿，避免用编成表初始值
                # 覆盖实时编辑/上次反馈已经写过的位置。
                continue
            platform = (getattr(core, "platforms", {}) or {}).get(record.pid)
            if platform is None:
                record.fresh = False
                continue
            platform.pos = (record.position[0], record.position[1])
            platform.yaw = record.yaw_rad
            if record.ammo is not None and self.config.get(
                    "telemetry.sync_ammo", True):
                platform.ammo = int(record.ammo)
            if record.family == "uav" and record.fuel_percent is not None \
                    and self.config.get("telemetry.sync_battery_from_fuel", True):
                capacity = (getattr(core, "energy_capacity", {}) or {}).get(
                    record.pid) or platform.battery
                if capacity:
                    platform.battery = float(capacity) * record.fuel_percent / 100.0
            if not record.alive and platform.alive:
                platform.alive = False
                deaths.append(record.pid)
            record.fresh = False
        for pid in deaths:
            if pid not in self._death_pending:
                self._death_pending.append(pid)
        return deaths

    # ---------------- 行为事件 → 接收信息利用 ----------------
    def observe_behavior_event(self, event: Dict[str, Any],
                               now: float = 0) -> List[Dict[str, Any]]:
        """把行为层的目标发现/上报事件并入 11_safe 详细信息事件。

        本地行为层已有的 ``target_detected`` / ``patrol_position_report``
        本来只写审计；这里把同一事实转成平台事件的“利用”路径，供概要/
        详细信息接口查询。没有目标事件的作业不会凭空生成事件。
        """
        if not isinstance(event, dict):
            return []
        pid = event.get("pid")
        record = self.record_for_pid(pid) if pid else None
        if record is None:
            return []
        kind = str(event.get("kind") or event.get("event") or "")
        position = event.get("pos") or event.get("position")
        target_id = event.get("target_id") or 0
        effects: List[Dict[str, Any]] = []
        if kind in ("target_detected", "patrol_position_report"):
            if isinstance(position, (list, tuple)) and len(position) >= 2:
                record.target_position = [float(position[0]), float(position[1]),
                                          float(position[2])
                                          if len(position) > 2 else 0.0]
            try:
                record.target_id = int(target_id or 0)
            except (TypeError, ValueError):
                record.target_id = 0
            event_type = 3 if kind == "patrol_position_report" else 1
            emitted = self._append_event(event_type, origin_id=record.car_id,
                                         target_id=record.target_id,
                                         target_position=record.target_position,
                                         sim_s=now)
            effects.append({"kind": "event", "event_type": event_type,
                            "event": emitted})
            record.last_sim_s = now
        elif kind in ("target_lost", "tracking_lost"):
            emitted = self._append_event(4, origin_id=record.car_id,
                                         target_id=record.target_id,
                                         target_position=record.target_position,
                                         sim_s=now)
            effects.append({"kind": "event", "event_type": 4, "event": emitted})
        elif kind == "ammo_depleted":
            record.ammo = 0
        elif kind == "salvo_fired" and record.pid in (event.get("pids") or []):
            # 只记录弹药消耗，不把“齐射”冒充 UpHit：本地行为没有敌方
            # 目标/命中来源，22_need 的击中消息必须由真实来源提供。
            record.ammo = max(0, int(record.ammo or 0)
                              - int(event.get("rounds") or 0))
        return effects

    # ---------------- 构造 ----------------
    @classmethod
    def from_formation(cls, formation: Any, config: Optional[Any] = None, *,
                       battle_id: Optional[str] = None,
                       team_id: Optional[int] = None) -> "PlatformLink":
        from .message import parse_formation
        link = cls(config=config, battle_id=battle_id, team_id=team_id)
        units, _constraints, _groups, _meta = parse_formation(formation)
        for unit in units:
            link.register(
                car_id=getattr(unit, "car_id", None),
                robot_no=unit.robot_id,
                team_id=getattr(unit, "team_id", None),
                platform_class=unit.platform_class,
                unit_id=unit.unit_id,
                name=getattr(unit, "actor_name", "") or unit.unit_id,
                actor_type=getattr(unit, "actor_type", None),
                pid=("rover_%02d" % unit.robot_id)
                if unit.robot_id is not None else "",
                position=[unit.position[0], unit.position[1],
                          unit.altitude_m],
                yaw_rad=unit.heading_rad, speed=unit.speed_mps,
                team_explicit=getattr(unit, "team_explicit", False))
        return link

    @classmethod
    def from_scenario(cls, scenario: Dict[str, Any], config: Optional[Any] = None,
                      core: Optional[Any] = None) -> "PlatformLink":
        link = cls(config=config)
        meta = (scenario or {}).get("_meta") or {}
        interop = meta.get("interop") or {}
        raw_message = interop.get("message") or {}
        console = raw_message.get("console") or meta.get("console") or {}
        if console:
            link.console = dict(console)
            if console.get("battle_id") is not None:
                link.battle_id = str(console["battle_id"])
            if console.get("team_id") is not None:
                link.team_id = int(console["team_id"])
            if console.get("goal_id") is not None:
                link.top_task = dict(console)
        formation = interop.get("formation") or {}
        root = formation.get("formation", formation) if isinstance(formation, dict) else {}
        units = root.get("units") if isinstance(root, dict) else []
        unit_by_robot = {}
        for unit in units or []:
            if isinstance(unit, dict) and isinstance(unit.get("robot_id"), int):
                unit_by_robot[unit["robot_id"]] = unit
        platforms = []
        if core is not None:
            platforms = list((getattr(core, "platforms", {}) or {}).values())
        else:
            for item in scenario.get("platforms") or []:
                platforms.append(SimplePlatform(item))
        for platform in platforms:
            robot_no = getattr(platform, "robot_no", None)
            unit = unit_by_robot.get(robot_no, {})
            team = (unit.get("team_id") or link.console.get("team_id")
                    or link.team_id)
            link.register(
                car_id=unit.get("car_id"),
                robot_no=robot_no,
                team_id=int(team),
                platform_class=str(getattr(platform, "kind", "")
                                   or getattr(platform, "platform_class", "")),
                unit_id=str(unit.get("unit_id") or ""),
                name=str(unit.get("actor_name") or unit.get("unit_id")
                         or getattr(platform, "pid", "")),
                actor_type=unit.get("actor_type"),
                formation_id=unit.get("formation_id",
                                      link.config.get("summary.formation_id", 1)),
                pid=str(getattr(platform, "pid", "")),
                position=[float(getattr(platform, "pos", (0.0, 0.0))[0]),
                          float(getattr(platform, "pos", (0.0, 0.0))[1]), 0.0],
                yaw_rad=float(unit.get("heading_rad",
                                       getattr(platform, "yaw", 0.0)) or 0.0),
                speed=float(getattr(platform, "speed", 0.0) or 0.0),
                team_explicit=bool(unit.get("team_id") is not None))
        return link

    # ---------------- 查询 ----------------
    def outbox_since(self, seq: int = 0) -> List[Dict[str, Any]]:
        return [frame for frame in self.outbox if int(frame.get("seq", 0)) > int(seq)]

    def state_snapshot(self) -> List[Dict[str, Any]]:
        return [record.to_dict() for record in sorted(
            self.records.values(), key=lambda item: item.car_id)]

    def report(self) -> Dict[str, Any]:
        """运行报告里的平台接口摘要（不含大段逐条上报）。"""
        from . import console_api
        summary = console_api.build_summary(self, top_task=self.top_task)
        return {
            "protocol": PROTOCOL,
            "battle_id": self.battle_id,
            "team_id": self.team_id,
            "platforms": len(self.records),
            "inbound": self.inbound_count,
            "outbound": self.outbound_count,
            "local_errors": self.local_errors,
            "events": len(self.events),
            "hits": len(self.hits),
            "match": dict(self.match),
            "outbox_tail": self.outbox[-8:],
            "event_log": self.events[-200:],
            "hit_log": self.hits[-100:],
            "state": self.state_snapshot(),
            "summary": summary,
            "config_path": self.config.path,
            "note": ("本地 MockFleet 的位姿/弹药由 platform_protocol 合成 "
                     "22_need 上报使用同一接收链。"),
        }


class SimplePlatform:
    """无 core 时把 v2 platforms 列表包装成与 contracts Platform 同形的对象。"""

    def __init__(self, item: Dict[str, Any]):
        self.robot_no = item.get("robot_no")
        self.kind = str(item.get("_platform_class") or item.get("kind") or "")
        self.platform_class = self.kind
        self.pos = tuple(item.get("pos") or (0.0, 0.0))
        self.yaw = float(item.get("_yaw", 0.0) or 0.0)
        self.speed = float(item.get("_speed", 0.0) or 0.0)
        self.pid = str(item.get("_pid") or
                       ("rover_%02d" % int(self.robot_no)
                        if self.robot_no is not None else ""))


def load_config(path: Optional[str] = None,
                overrides: Optional[Dict[str, Any]] = None) -> PlatformLinkConfig:
    return PlatformLinkConfig.load(path, overrides)
