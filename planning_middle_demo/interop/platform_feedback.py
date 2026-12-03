# -*- coding: utf-8 -*-
"""下级平台状态反馈（接收字段梳理）→ 工作台编辑配置的平台状态。

接收方只依赖标准库；ROS 2 订阅节点见 ``ros2_feedback_node.py``。
只接受 ``/marl/feedback/state`` 的 ``UploadCarlnfo`` / ``UploadUAVInfo``
状态信封，字段严格按《接收字段梳理_20261123.md》。
"""
from __future__ import annotations

from copy import deepcopy
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import threading
from typing import Any, Dict, Iterable, List, Optional

STATUSES = ("READY", "OFFLINE", "LOST", "BUSY", "DAMAGED")
MSG_TYPES = ("UploadCarlnfo", "UploadUAVInfo")


def _number(value: Any, name: str, default: float = 0.0) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return default
    value = float(value)
    return value if math.isfinite(value) else default


def _point(value: Any) -> Optional[Dict[str, float]]:
    if isinstance(value, dict) and "x" in value and "y" in value:
        return {"x": _number(value.get("x"), "x"),
                "y": _number(value.get("y"), "y"),
                "z": _number(value.get("z", 0.0), "z")}
    return None


def _heading_rad(value: Any) -> Optional[float]:
    point = _point(value)
    if point is None:
        return None
    angle=math.pi/2-math.radians(point["z"] % 360.0)
    return math.atan2(math.sin(angle),math.cos(angle))


def _max_damage(msg: Dict[str, Any]) -> float:
    return max(_number(msg.get(key), key)
               for key in ("HitChassis", "HitTurret",
                           "HitLeftTrack", "HitRightTrack"))


def _ammo(msg: Dict[str, Any], is_air: bool) -> Optional[float]:
    if is_air:
        left = msg.get("LeftMissileCount")
        right = msg.get("RightMissileCount")
        if left is not None or right is not None:
            return _number(left, "LeftMissileCount") + _number(
                right, "RightMissileCount")
        return None
    if msg.get("MainCapacity") is not None:
        return _number(msg.get("MainCapacity"), "MainCapacity")
    bullets = msg.get("Bullets")
    if isinstance(bullets, (list, tuple)):
        return sum(_number(item, "Bullets") for item in bullets)
    return None


def _status(msg: Dict[str, Any], is_air: bool, damage: float) -> str:
    # 接收字段梳理只规定 IsWorking（无人机）与损伤；状态话题不判击毁/失联。
    if is_air and msg.get("IsWorking") is False:
        return "DAMAGED"
    if damage > 0.0:
        return "DAMAGED"
    return "READY"


def normalize_one(payload: Any, *,
                  battle_id: Optional[str] = None,
                  team_id: Optional[int] = None,
                  sim_s: Optional[float] = None) -> Dict[str, Any]:
    """把接收字段梳理中的一条状态反馈归一为工作台平台状态。"""
    if not isinstance(payload, dict):
        raise ValueError("反馈必须是 JSON 对象")
    envelope = payload
    msg_type = envelope.get("msg_type")
    if msg_type not in MSG_TYPES:
        raise ValueError("msg_type 必须是 UploadCarlnfo 或 UploadUAVInfo")
    msg = envelope.get("msg")
    if not isinstance(msg, dict):
        raise ValueError("反馈必须包含 msg 对象")
    is_air = msg_type == "UploadUAVInfo"
    car_field = "CarID" if is_air else "CarlD"
    car_id = msg.get(car_field)
    try:
        if type(car_id) is not int:raise ValueError()
        car_id = int(car_id)
    except (TypeError, ValueError):
        raise ValueError("反馈缺少合法 %s" % car_field)
    if car_id <= 0:
        raise ValueError("%s 必须是正整数" % car_field)
    from map_coordinates import point as world_point
    for field in ('Coordinate', 'Attitude' if is_air else 'MoveDirection'):
        if not isinstance(msg.get(field),dict) or any(k not in msg[field] for k in ('x','y','z')):
            raise ValueError(field+' 必须包含x、y、z')
    xyz=world_point(msg.get("Coordinate"),"Coordinate")
    if len(xyz)!=3:raise ValueError("Coordinate 必须包含x、y、z")
    position=dict(zip(("x","y","z"),xyz))
    world_point(msg.get("Attitude") if is_air else msg.get("MoveDirection"),"heading")
    heading = _heading_rad(msg.get("Attitude") if is_air
                           else msg.get("MoveDirection"))
    if heading is None:raise ValueError("反馈缺少三分量航向对象")
    if type(envelope.get("sim_s",0)) not in (int,float) or not math.isfinite(envelope.get("sim_s",0)) or envelope.get("sim_s",0)<0:raise ValueError("sim_s 必须为非负有限数值")
    damage = 0.0 if is_air else _max_damage(msg)
    speed = msg.get("MoveSpeed")
    if speed is None:
        vector = _point(msg.get("Vector"))
        if vector is not None:
            speed = math.sqrt(sum(vector[k]**2 for k in ("x","y","z")))
    fuel = msg.get("RemainingFuelPercent") if is_air else msg.get("Gasoline")
    entry = dict(
        car_id=car_id,
        team_id=int(team_id or envelope.get("team_id") or 1),
        battle_id=str(battle_id or envelope.get("battle_id") or ""),
        msg_type=msg_type,
        sim_s=float(sim_s if sim_s is not None
                    else envelope.get("sim_s", 0.0) or 0.0),
        received_at=datetime.now(timezone.utc).isoformat(timespec="seconds"),
    )
    if position is not None:
        entry["position"] = {"x": position["x"], "y": position["y"]}
        entry["altitude_m"] = position["z"]
    if heading is not None:
        entry["heading_rad"] = heading
    if speed is not None:
        entry["speed_mps"] = _number(speed, "MoveSpeed")
    if fuel is not None:
        entry["fuel"] = _number(fuel, "fuel")
        if is_air:
            entry["battery"] = max(0.0, min(100.0, entry["fuel"]))
    ammo = _ammo(msg, is_air)
    if ammo is not None:
        entry["ammo"] = ammo
    if damage:
        entry["damage"] = damage
    if isinstance(msg.get("IdentifiedID"), (list, tuple)):
        entry["identified"] = [int(value) for value in msg["IdentifiedID"]
                               if isinstance(value, (int, float))]
    if isinstance(msg.get("TagPositions"), (list, tuple)):
        tag_positions = msg["TagPositions"]
        enemies = msg.get("TaglsEnemy")
        if isinstance(enemies, (list, tuple)) and len(enemies) != len(tag_positions):
            raise ValueError("TagPositions 与 TaglsEnemy 必须等长")
        entry["target_positions"] = [
            dict(zip(('x','y','z'),world_point(item,'TagPositions'))) for index, item in enumerate(tag_positions)
            if (not isinstance(enemies, (list, tuple))
                or (index < len(enemies) and enemies[index] is True))
            ]
    entry["status"] = _status(msg, is_air, damage)
    return entry


def normalize_many(payload: Any, **kwargs) -> List[Dict[str, Any]]:
    """接受单条、数组、``{messages:[...]}`` 或 ``{msg_type,msg}`` 信封。"""
    if isinstance(payload, list):
        return [normalize_one(item, **kwargs) for item in payload]
    if isinstance(payload, dict) and isinstance(payload.get("messages"), list):
        return [normalize_one(item, **kwargs) for item in payload["messages"]]
    return [normalize_one(payload, **kwargs)]


class PlatformFeedbackStore:
    """内存最新状态 + 可选 JSONL 归档；线程安全。"""

    def __init__(self, root: Optional[Path] = None):
        self.root = Path(root) if root is not None else None
        self._latest: Dict[int, Dict[str, Any]] = {}
        self._updated_at = ""
        self._lock = threading.Lock()

    def update(self, payload: Any, **kwargs) -> Dict[str, Any]:
        entries = normalize_many(payload, **kwargs)
        accepted = 0
        with self._lock:
            for entry in entries:
                old = self._latest.get(entry["car_id"])
                if old is not None and entry.get("sim_s", 0) < old.get("sim_s", 0):
                    continue
                self._latest[entry["car_id"]] = entry
                accepted += 1
            self._updated_at = datetime.now(timezone.utc).isoformat(timespec="seconds")
            snapshot = self._snapshot_locked()
            self._persist(entries)
        return dict(success=True, accepted=accepted, received=len(entries),
                    updated_at=self._updated_at, platforms=snapshot)

    def snapshot(self) -> Dict[str, Any]:
        with self._lock:
            return dict(success=True, updated_at=self._updated_at,
                        platforms=self._snapshot_locked())

    def _snapshot_locked(self) -> Dict[str, Dict[str, Any]]:
        return {str(car_id): dict(entry)
                for car_id, entry in sorted(self._latest.items())}

    def _persist(self, entries: Iterable[Dict[str, Any]]) -> None:
        if self.root is None:
            return
        try:
            self.root.mkdir(parents=True, exist_ok=True)
            latest = self.root / "latest.json"
            temp = latest.with_suffix(".json.tmp")
            temp.write_text(json.dumps(
                {"updated_at": self._updated_at,
                 "platforms": self._snapshot_locked()},
                ensure_ascii=False, indent=2), encoding="utf-8")
            temp.replace(latest)
            with (self.root / "feedback.jsonl").open("a", encoding="utf-8") as handle:
                for entry in entries:
                    handle.write(json.dumps(entry, ensure_ascii=False) + "\n")
        except OSError:
            # 只读输出目录不应阻断实时接收；内存状态仍生效。
            pass

    def apply_to_formation(self, formation: Dict[str, Any]) -> Dict[str, Any]:
        if not isinstance(formation, dict) or not self._latest:
            return formation
        result = deepcopy(formation)
        root = result.get("formation") if isinstance(result.get("formation"), dict) else result
        units = root.get("units")
        if not isinstance(units, list):
            return result
        team_id = root.get("team_id") or result.get("team_id") or 1
        with self._lock:
            latest = dict(self._latest)
        for unit in units:
            if not isinstance(unit, dict):
                continue
            car_id = unit.get("car_id")
            if car_id in (None, "", 0):
                try:
                    car_id = int(team_id) * 100 + int(unit.get("robot_id"))
                except (TypeError, ValueError):
                    continue
            else:
                try:
                    car_id = int(car_id)
                except (TypeError, ValueError):
                    continue
            entry = latest.get(car_id)
            if entry is None:
                continue
            if entry.get("position") is not None:
                unit["position"] = dict(entry["position"])
            if entry.get("altitude_m") is not None:
                unit["altitude_m"] = entry["altitude_m"]
            if entry.get("heading_rad") is not None:
                unit["heading_rad"] = entry["heading_rad"]
            if entry.get("status") in STATUSES:
                unit["status"] = entry["status"]
            for key in ("battery", "fuel", "ammo", "damage", "identified",
                        "target_positions"):
                if entry.get(key) is not None:
                    unit[key] = entry[key]
        return result

    def apply_to_config(self, config: Dict[str, Any]) -> Dict[str, Any]:
        if not isinstance(config, dict):
            return config
        result = dict(config)
        if isinstance(result.get("formation"), dict):
            result["formation"] = self.apply_to_formation(result["formation"])
        if isinstance(result.get("draft"), dict):
            draft = dict(result["draft"])
            draft["formation"] = self.apply_to_formation(draft.get("formation") or {})
            result["draft"] = draft
        return result
