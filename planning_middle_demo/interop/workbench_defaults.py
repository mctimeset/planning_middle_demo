# -*- coding: utf-8 -*-
"""工作台全局默认参数：上级任务自动演示的地图与仿真上限。

这些值不属于 11_safe 报文，由工作台设置，避免向上级 JSON 塞本地字段。
"""
from __future__ import annotations

import json
from pathlib import Path
from typing import Any, Dict

ROOT = Path(__file__).resolve().parent.parent
DEFAULTS_PATH = ROOT / "config" / "workbench_defaults.json"


def _map_ids():
    """接口默认地图来自米制资源登记表。"""
    try:
        from .urban_maps import MAP_IDS as PACKAGED
    except ImportError:                        # pragma: no cover - 直接运行触发
        PACKAGED = ("residential", "downtown", "mixed")
    return tuple(PACKAGED)


MAP_IDS = _map_ids()
OBJECTIVES = ("makespan", "energy", "exposure", "balanced")
DEFAULTS = {
    "default_map": "overture_full",
    "default_max_ticks": 2400,
    "default_objective": "makespan",
}


def _validate(data: Any) -> Dict[str, Any]:
    if not isinstance(data, dict):
        raise ValueError("工作台默认参数必须是对象")
    result = dict(DEFAULTS)
    if "default_map" in data:
        value = str(data["default_map"])
        if value not in MAP_IDS:
            raise ValueError("default_map 只能是 %s" % "/".join(MAP_IDS))
        result["default_map"] = value
    if "default_max_ticks" in data:
        value = data["default_max_ticks"]
        if isinstance(value, bool) or not isinstance(value, int) \
                or not 10 <= value <= 7200:
            raise ValueError("default_max_ticks 必须是 10~7200 的整数")
        result["default_max_ticks"] = value
    if "default_objective" in data:
        value = str(data["default_objective"])
        if value not in OBJECTIVES:
            raise ValueError("default_objective 只能是 %s" % "/".join(OBJECTIVES))
        result["default_objective"] = value
    return result


def load_defaults() -> Dict[str, Any]:
    try:
        data = json.loads(DEFAULTS_PATH.read_text(encoding="utf-8-sig"))
        return _validate(data)
    except (OSError, ValueError, json.JSONDecodeError):
        return dict(DEFAULTS)


def save_defaults(data: Any) -> Dict[str, Any]:
    result = _validate(data)
    DEFAULTS_PATH.parent.mkdir(parents=True, exist_ok=True)
    temp = DEFAULTS_PATH.with_suffix(".json.tmp")
    temp.write_text(json.dumps(result, ensure_ascii=False, indent=2) + "\n",
                    encoding="utf-8")
    temp.replace(DEFAULTS_PATH)
    return result
