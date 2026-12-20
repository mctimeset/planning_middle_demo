# -*- coding: utf-8 -*-
"""目标代价模型：三项基础目标 + 每任务一项任务指标。

口径来源：《三种优化目标实现说明.docx》。
    J_t = w_T·T + w_E·E + w_X·X + w_k·M_k
    J   = Σ q_t·J_t / Σ q_t，q_t = 1/priority_t（优先级越小越重要）
每个任务只激活自己的任务权重（表 2）；侦察的暴露度用基础暴露权重。
归一化：时间 ÷ 时间窗终点（≥1）、能耗 ÷ 1000、暴露 ÷ 10、指标 ÷ 1.0；
分项裁剪到 [0,3]，未裁剪值超过 3 记失败标记，不参与“低分获胜”。

代价只用于候选评分，不替代硬约束（能力、时间窗、禁航区、续航、预算）。
费率、信号特征与防护分量是文档示例值，报告必须保留“演示值”标签。

暴露度沿用威胁区几何积分：区内路程/速度 + 区内作业时长，再乘 s(1−r)。
    s = 0.6·(RCS/6)^0.25 + 0.4·D_EO/2000
    r = clip(0.5·r_C + 0.3·r_IR + 0.2·r_EM, 0, 0.8)
    P = 1 − exp(−0.1·X) 只用于报告，排序仍用线性 X。

对外仍是三个可切换优化方向：timeliness（时效）/ energy（能耗）/
exposure（暴露，dispersion 别名）。方向内部按任务类型使用不同权重：
任务指标权重固定为表2预设，基础三项剩余权重按方向 80/10/10 分配。
任务通过 params.objective 独立选择方向；缺省时沿用运行默认值。
显式三数 weights=(time, risk, energy) 与旧 balanced/risk 口径保留为
全局基础权重（任务指标为 0）；task_auto/auto/makespan 映射到时效方向。
"""

import math
from typing import Any, Dict, Optional, Sequence, Tuple

from .geometry import point_in_polygon, segment_polygon_overlap_length

Point = Tuple[float, float]

OBJECTIVES = ("timeliness", "exposure", "energy", "risk", "balanced")
LEGACY_OBJECTIVES = {"dispersion": "exposure",
                     # 20261202 曾短暂引入按任务自动目标；现回到三方向可切换，
                     # 旧记录/旧参数里的 task_auto 映射为默认时效方向。
                     "task_auto": "timeliness", "auto": "timeliness",
                     "makespan": "timeliness"}

# 表 2：任务权重初始预设，键序 (time, energy, exposure, asl, rcn, sec, ptl, hld)。
TASK_WEIGHT_KEYS = ("time", "energy", "exposure",
                    "asl", "rcn", "sec", "ptl", "hld")
TASK_WEIGHT_PRESETS = {
    "T-ASL": (0.25, 0.15, 0.10, 0.50, 0.0, 0.0, 0.0, 0.0),
    "T-RCN": (0.10, 0.10, 0.20, 0.0, 0.60, 0.0, 0.0, 0.0),
    "T-SEC": (0.10, 0.10, 0.10, 0.0, 0.0, 0.70, 0.0, 0.0),
    "T-PTL": (0.10, 0.10, 0.10, 0.0, 0.0, 0.0, 0.70, 0.0),
    "T-HLD": (0.10, 0.10, 0.10, 0.0, 0.0, 0.0, 0.0, 0.70),
}
# 中性任务（如到点巡检）没有专项指标：基础三项均分。
NEUTRAL_WEIGHTS = (1.0 / 3.0, 1.0 / 3.0, 1.0 / 3.0, 0.0, 0.0, 0.0, 0.0, 0.0)

# 三个可切换优化方向。每个方向内部仍按任务类型使用不同权重：
# 任务指标权重固定为表2预设（只激活本任务那一项），基础三项的剩余
# 权重按所选方向在任务行内分配。示例：时效方向下 T-ASL 为
# (0.40, 0.05, 0.05, 0.50)，T-SEC 为 (0.24, 0.03, 0.03, 0.70)。
OBJECTIVE_MODES = ("timeliness", "energy", "exposure")


def normalize_task_objective(value):
    """Canonical task direction, sharing the existing three objective modes."""
    if not isinstance(value, str):
        raise ValueError("任务优化目标必须是 timeliness/energy/exposure 之一")
    value = LEGACY_OBJECTIVES.get(value, value)
    if value == "risk":
        value = "exposure"
    if value not in OBJECTIVE_MODES:
        raise ValueError("任务优化目标必须是 timeliness/energy/exposure 之一")
    return value
# 方向 → 基础三项 (time, energy, exposure) 的分配比例。
DIRECTION_BASE_SHARE = {
    "timeliness": (0.80, 0.10, 0.10),
    "energy": (0.10, 0.80, 0.10),
    "exposure": (0.10, 0.10, 0.80),
}

def _direction_row(preset, mode):
    share = DIRECTION_BASE_SHARE[mode]
    metric_weight = sum(preset[3:])
    base_total = 1.0 - metric_weight
    return (share[0] * base_total, share[1] * base_total,
            share[2] * base_total) + tuple(preset[3:])


def preset_for(task_type: str, mode: str):
    preset = TASK_WEIGHT_PRESETS.get(task_type)
    if preset is None:
        share = DIRECTION_BASE_SHARE[mode]
        return (share[0], share[1], share[2], 0.0, 0.0, 0.0, 0.0, 0.0)
    return _direction_row(preset, mode)


# 兼容旧字段：三数 (w_T, w_X, w_E) 显式覆盖基础权重，任务指标权重为 0。
LEGACY_BASE_WEIGHTS = {
    "timeliness": (1.0, 0.0, 0.0),
    "exposure": (0.0, 1.0, 0.0),
    "energy": (0.0, 0.0, 1.0),
    "risk": (0.0, 1.0, 0.0),
    "balanced": (0.5, 0.3, 0.2),
}
DEFAULT_WEIGHTS = dict(LEGACY_BASE_WEIGHTS)
OBJECTIVE_LABELS = {
    "timeliness": "时效优先（按任务加权）",
    "exposure": "暴露度优先（按任务加权）",
    "energy": "能耗优先（按任务加权）",
    "risk": "风险（威胁暴露，旧名）",
    "balanced": "均衡（旧口径 0.5/0.3/0.2）",
}
TASK_METRIC_LABELS = {
    "T-ASL": "突击速度代价（参考速度/实际速度）",
    "T-RCN": "侦察覆盖时间代价（覆盖用时/时间窗）",
    "T-SEC": "封控违规通行代价（缺哨门区数/门区数，代理）",
    "T-PTL": "巡逻漏巡率（未到访检查点比例）",
    "T-HLD": "坚守控制代价（1−控制率）",
}

# 表 3：类别能耗费率 (每公里, 每分钟)，示例值。
CLASS_ENERGY_RATES = {
    "UGV": (0.80, 0.20),
    "TANK": (1.20, 0.30),
    "PLANE": (0.60, 1.20),
    "QUAV": (0.40, 0.30),
}
# 兼容旧字段口径（每米, 每秒）。
CLASS_ENERGY = {kind: (per_km / 1000.0, per_min / 60.0)
                for kind, (per_km, per_min) in CLASS_ENERGY_RATES.items()}

# 表 6：信号特征分量 (RCS/m², 等效光电可探测距离/m)。
CLASS_SIGNATURE_FACTORS = {
    "UGV": (2.0, 800.0),
    "TANK": (6.0, 1000.0),
    "PLANE": (3.0, 2000.0),
    "QUAV": (0.1, 300.0),
}
# 表 7：防护分量 (伪装/隐身, 红外抑制, 电磁静默)。
CLASS_PROTECTION_FACTORS = {
    "UGV": (0.30, 0.10, 0.20),
    "TANK": (0.40, 0.20, 0.10),
    "PLANE": (0.10, 0.05, 0.10),
    "QUAV": (0.10, 0.05, 0.10),
}


def signature_of(platform_class: str) -> float:
    rcs, eo_m = CLASS_SIGNATURE_FACTORS.get(platform_class, (6.0, 2000.0))
    return 0.6 * (max(rcs, 0.0) / 6.0) ** 0.25 + 0.4 * max(eo_m, 0.0) / 2000.0


def protection_of(platform_class: str) -> float:
    camouflage, infrared, electromagnetic = CLASS_PROTECTION_FACTORS.get(
        platform_class, (0.0, 0.0, 0.0))
    raw = (0.5 * camouflage + 0.3 * infrared + 0.2 * electromagnetic)
    return min(0.8, max(0.0, raw))


def exposure_factor(platform_class: str) -> float:
    return signature_of(platform_class) * (1.0 - protection_of(platform_class))


CLASS_SIGNATURE = {kind: signature_of(kind) for kind in CLASS_SIGNATURE_FACTORS}
CLASS_PROTECTION = {kind: protection_of(kind)
                    for kind in CLASS_PROTECTION_FACTORS}

RISK_REF = 10.0
ENERGY_REF = 1000.0
METRIC_REF = 1.0
COMPONENT_CAP = 3.0
EXPOSURE_RATE = 0.1
ASL_REFERENCE_SPEED_MPS = 8.0
PTL_VISIT_RADIUS_M = 10.0


def clip_component(value: float) -> float:
    return min(COMPONENT_CAP, max(0.0, float(value)))


def _polygon(constraint: Dict[str, Any]):
    area = constraint.get("area")
    polygon = area.get("polygon") if isinstance(area, dict) else area
    if not polygon or len(polygon) < 3:
        return None
    return [(float(p[0]), float(p[1])) for p in polygon]


def _as_point(value) -> Optional[Point]:
    try:
        return (float(value[0]), float(value[1]))
    except (TypeError, ValueError, IndexError, KeyError):
        return None


class CostModel(object):
    def __init__(self, scenario, objective: str = "timeliness",
                 weights: Optional[Sequence[float]] = None):
        objective = LEGACY_OBJECTIVES.get(objective, objective)
        if objective not in OBJECTIVES:
            raise ValueError("objective 必须是 %s 之一"
                             % "/".join(OBJECTIVES + tuple(LEGACY_OBJECTIVES)))
        self.scenario = scenario
        self.scale = float(scenario.cell_size_m)
        self.objective = objective
        self.task_weights = {}
        self.task_objectives = {}
        self.legacy_weights = None
        if weights is not None or objective in ("risk", "balanced"):
            # 显式三数或旧均衡/风险口径：基础权重全局生效，任务指标为 0。
            raw = tuple(float(w) for w in
                        (weights or LEGACY_BASE_WEIGHTS[objective]))
            if len(raw) != 3 or any(not math.isfinite(v) or v<0 for v in raw) or sum(raw)<=0:
                raise ValueError("weights 必须是三个非负数 (time, risk, energy)")
            total = sum(raw)
            base = raw if total <= 1e-12 else tuple(w / total for w in raw)
            self.legacy_weights = base
            row = (base[0], base[2], base[1], 0.0, 0.0, 0.0, 0.0, 0.0)
            for task in scenario.tasks:
                direction = (task.params or {}).get("objective")
                if direction is not None:
                    direction = normalize_task_objective(direction)
                    self.task_objectives[task.task_id] = direction
                    self.task_weights[task.task_id] = preset_for(task.task_type, direction)
                else:
                    self.task_objectives[task.task_id] = objective
                    self.task_weights[task.task_id] = row
        else:
            # 三个方向：任务指标权重按表2，基础剩余权重按方向分配。
            for task in scenario.tasks:
                self.task_objectives[task.task_id] = normalize_task_objective(
                    (task.params or {}).get("objective", self.objective))
                self.task_weights[task.task_id] = self._task_row(task)
        first = next(iter(self.task_weights.values()), NEUTRAL_WEIGHTS)
        # 兼容旧消费者：weights[1] 仍表示暴露权重（Router 风险 A* 等）。
        self.weights = (first[0], first[2], first[1])
        self.threats = [item for item in scenario.constraints
                        if item.get("type") == "threat" and _polygon(item)]
        self._threat_shapes = []
        for item in self.threats:
            polygon = [(x*self.scale, y*self.scale) for x, y in _polygon(item)]
            xs, ys = zip(*polygon)
            self._threat_shapes.append((item, polygon, min(xs), min(ys), max(xs), max(ys)))
        self.time_ref = max([float(task.window_end_s)
                             for task in scenario.tasks] + [1.0])
        self._task_time_ref = {
            task.task_id: max(1.0, float(task.window_end_s))
            for task in scenario.tasks}
        self._metric_context = {
            task.task_id: self._build_metric_context(task)
            for task in scenario.tasks}

    # ---------------- 权重 ----------------
    def _task_row(self, task) -> Tuple[float, ...]:
        direction = (task.params or {}).get("objective")
        if direction is not None:
            return preset_for(task.task_type, normalize_task_objective(direction))
        raw = (task.params or {}).get("objective_weights")
        if raw is None:
            return preset_for(task.task_type, self.objective)
        if isinstance(raw, dict):
            try:
                values = tuple(float(raw.get(key, 0.0))
                               for key in TASK_WEIGHT_KEYS)
            except (TypeError, ValueError):
                raise ValueError("%s.objective_weights 必须是非负数"
                                 % task.task_id)
        elif isinstance(raw, (list, tuple)) and len(raw) == len(TASK_WEIGHT_KEYS):
            values = tuple(float(v) for v in raw)
        else:
            raise ValueError("%s.objective_weights 需要 8 个键：%s"
                             % (task.task_id, "/".join(TASK_WEIGHT_KEYS)))
        if any(not math.isfinite(v) or v<0 for v in values):
            raise ValueError("%s.objective_weights 不能为负" % task.task_id)
        active = {"T-ASL": "asl", "T-RCN": "rcn", "T-SEC": "sec",
                  "T-PTL": "ptl", "T-HLD": "hld"}.get(task.task_type)
        for key, value in zip(TASK_WEIGHT_KEYS[3:], values[3:]):
            if key != active and value > 1e-12:
                raise ValueError("%s 只允许激活本任务权重 %s"
                                 % (task.task_id, active or "（无）"))
        total = sum(values)
        if abs(total - 1.0) > 1e-6:
            raise ValueError("%s.objective_weights 每行和必须为 1" % task.task_id)
        if active and sum(values[3:])<.5-1e-9:
            raise ValueError("%s.objective_weights 本任务指标权重至少为 0.50" % task.task_id)
        return values

    def row_for(self, parent_task_id: str) -> Tuple[float, ...]:
        if not parent_task_id:
            return next(iter(self.task_weights.values()),
                        preset_for('',self.objective) if self.objective in OBJECTIVE_MODES else NEUTRAL_WEIGHTS)
        return self.task_weights.get(parent_task_id, NEUTRAL_WEIGHTS)

    def task_time_ref(self, parent_task_id: str) -> float:
        return self._task_time_ref.get(parent_task_id, self.time_ref)

    # ---------------- 基础目标 ----------------
    def energy(self, platform, path_length_m: float,
               duration_s: float) -> float:
        if platform.motion_spec.get('range_based'):
            from .fused_parameters import hover_rate
            equivalent=max(0.,path_length_m)+max(0.,duration_s)*hover_rate(platform.motion_spec)
            return 100.*equivalent/platform.motion_spec['max_range_m']
        per_km, per_min = CLASS_ENERGY_RATES.get(
            platform.platform_class, (1.0, 0.3))
        return (max(0.0, path_length_m) / 1000.0 * per_km
                + max(0.0, duration_s) / 60.0 * per_min)

    def path_risk(self, platform, path: Sequence[Point], speed_mps: float,
                  duration_s: float, target_point_m: Point) -> float:
        if not self.threats:
            return 0.0
        air = platform.is_air
        factor = exposure_factor(platform.platform_class)
        speed = max(float(speed_mps), 1e-6)
        risk = 0.0
        for item, polygon, xmin, ymin, xmax, ymax in self._threat_shapes:
            applies = item.get("applies_to", "ground")
            if air and applies not in ("air", "all"):
                continue
            if not air and applies not in ("ground", "all"):
                continue
            intensity = float(item.get("intensity", 1.0))
            for i in range(len(path) - 1):
                x0, y0 = path[i]
                x1, y1 = path[i + 1]
                if (max(x0, x1) < xmin-1e-7 or min(x0, x1) > xmax+1e-7
                        or max(y0, y1) < ymin-1e-7 or min(y0, y1) > ymax+1e-7):
                    continue
                overlap = segment_polygon_overlap_length(
                    (x0, y0), (x1, y1), polygon)
                risk += intensity * overlap / speed * factor
            if point_in_polygon(target_point_m, polygon):
                risk += intensity * max(0.0, duration_s) * factor
        return risk

    def detection_probability(self, exposure: float) -> float:
        """暴露量 → 至少被侦测一次的概率（演示泊松近似，只用于报告）。"""
        return 1.0 - math.exp(-EXPOSURE_RATE * max(0.0, float(exposure)))

    # ---------------- 任务指标 ----------------
    def _build_metric_context(self, task) -> Dict[str, Any]:
        context: Dict[str, Any] = {"kind": None}
        params = task.params or {}
        if task.task_type == "T-ASL":
            context.update(kind="asl",
                           reference_speed=float(params.get(
                               "assault_reference_speed_mps",
                               ASL_REFERENCE_SPEED_MPS)))
        elif task.task_type == "T-RCN":
            context.update(kind="rcn")
        elif task.task_type == "T-SEC":
            gates = params.get("gates")
            context.update(kind="sec",
                           gate_count=len(gates) if isinstance(gates, list) else 0)
        elif task.task_type == "T-PTL":
            checkpoints = []
            try:
                from .templates import patrol_has_loop, patrol_loop
                if patrol_has_loop(task):
                    _, points, _ = patrol_loop(task)
                    checkpoints = [tuple(point) for point in points]
            except Exception:
                checkpoints = []
            context.update(kind="ptl", checkpoints=checkpoints)
        elif task.task_type == "T-HLD":
            try:
                from .templates import hld_positions
                required = sum(max(1, int(item.get("min_units", 1)))
                               for item in hld_positions(task))
            except Exception:
                required = 0
            required = max(1, int(params.get("min_on_post", 0) or 0), required)
            context.update(kind="hld", required_posts=required)
        return context

    def metric_context(self, parent_task_id: str) -> Dict[str, Any]:
        return self._metric_context.get(parent_task_id, {"kind": None})

    def task_metric(self, task_type: str, items: Sequence[Any],
                    parent_task_id: str = "",
                    extra: Optional[Dict[str, Any]] = None) -> Dict[str, Any]:
        """规划期任务指标。items 为本任务的分配项（含未完成的候选）。

        返回 dict：raw（未裁剪）、value（裁剪到 [0,3]）、failed（raw>3 或
        效果未达成）、proxy（是否代理口径）与 detail。extra 提供执行期口径
        覆盖（见 behaviors 字段映射）。
        """
        context = self._metric_context.get(parent_task_id) or {}
        kind = context.get("kind")
        extra = extra or {}
        detail: Dict[str, Any] = {}
        proxy = True
        if not items:
            return dict(raw=COMPONENT_CAP, value=COMPONENT_CAP, failed=True,
                        proxy=True, kind=kind, detail={"reason": "未分配"})
        if kind == "asl":
            assault = [a for a in items if getattr(a, "role", "") == "assault"]
            pool = assault or list(items)
            distance_m = max(float(getattr(a, "path_length_m", 0.0) or 0.0)
                             for a in pool)
            order_s = min(float(a.start_s) for a in items)
            effect_s = max(float(a.end_s) for a in pool)
            span_s = max(effect_s - order_s, 1e-6)
            speed = float(extra.get('execution_speed_mps',distance_m / span_s))
            reference = float(extra.get("reference_speed_mps")
                              or context.get("reference_speed")
                              or ASL_REFERENCE_SPEED_MPS)
            achieved = extra.get("achieved")
            if achieved is False:
                raw, failed = COMPONENT_CAP, True
            else:
                raw = reference / max(speed, 1e-6)
                failed = raw > COMPONENT_CAP
            proxy = achieved is None
            detail.update(distance_m=round(distance_m, 3),
                          order_s=round(order_s, 3),
                          effect_s=round(effect_s, 3),
                          speed_mps=round(speed, 4),
                          reference_speed_mps=reference)
        elif kind == "rcn":
            start_s = min(float(a.start_s) for a in items)
            end_s = max(float(a.end_s) for a in items)
            coverage_s = float(extra.get("coverage_time_s")
                               if extra.get("coverage_time_s") is not None
                               else max(0.0, end_s - start_s))
            reference = float(extra.get("time_ref_s")
                              or self.task_time_ref(parent_task_id))
            raw = coverage_s / max(reference, 1.0)
            failed = raw > COMPONENT_CAP or extra.get('coverage_reached') is False
            proxy = extra.get("coverage_time_s") is None
            detail.update(coverage_time_s=round(coverage_s, 3),
                          time_ref_s=reference,
                          coverage_reached=extra.get("coverage_reached"))
        elif kind == "sec":
            gate_count = int(context.get("gate_count") or 0)
            if extra.get("violations") is not None:
                violations = float(extra["violations"])
                reference = float(extra.get("reference_count")
                                  or max(1, gate_count))
                raw = violations / max(reference, 1.0)
                proxy = False
                detail.update(violations=violations,
                              reference_count=reference)
            elif gate_count > 0:
                manned = {str(getattr(a, "role", ""))[len("gate:"):]
                          for a in items
                          if str(getattr(a, "role", "")).startswith("gate:")
                          and not str(getattr(a, "role", "")).endswith("unassigned")}
                missing = max(0, gate_count - len(manned))
                raw = missing / float(gate_count)
                detail.update(gate_count=gate_count,
                              manned_gates=sorted(manned),
                              missing_gates=missing)
            else:
                raw = 0.0
                detail.update(gate_count=0, note="无门区定义，代理不适用")
            failed = raw > COMPONENT_CAP
        elif kind == "ptl":
            checkpoints = context.get("checkpoints") or []
            visited = extra.get("visited_count")
            if visited is None:
                visited = self._planned_visits(items, checkpoints)
                proxy = True
            else:
                visited = int(visited)
                proxy = False
            total = int(extra.get("checkpoint_count") or len(checkpoints))
            raw = 1.0 - visited / float(total) if total else 0.0
            raw = min(1.0, max(0.0, raw))
            failed = False
            detail.update(checkpoint_count=total, visited_count=visited)
        elif kind == "hld":
            required = int(context.get("required_posts") or 1)
            ratio = extra.get("control_ratio")
            if ratio is None:
                ratio = self._planned_control_ratio(items, required)
                proxy = True
            else:
                ratio = float(ratio)
                proxy = False
            ratio = min(1.0, max(0.0, ratio))
            raw = 1.0 - ratio
            failed = False
            detail.update(control_ratio=round(ratio, 4),
                          required_posts=required)
        else:
            raw, failed, proxy = 0.0, False, False
        return dict(raw=round(float(raw), 6), value=clip_component(raw),
                    failed=bool(failed), proxy=bool(proxy), kind=kind,
                    detail=detail)

    def _planned_visits(self, items, checkpoints) -> int:
        if not checkpoints:
            return 0
        scale = self.scale
        points = [(p[0] * scale, p[1] * scale) for p in checkpoints]
        radius = PTL_VISIT_RADIUS_M
        visited = set()
        for assignment in items:
            # Assignment.path 已是米制（路由器输出）；target 仍是场景单位。
            path = [(float(p[0]), float(p[1]))
                    for p in (getattr(assignment, "path", None) or [])]
            target = assignment.target or {}
            end = _as_point(target.get("point")) if "point" in target else None
            if end is not None:
                path.append((end[0] * scale, end[1] * scale))
            if "route" in target:
                path.extend((float(p[0]) * scale, float(p[1]) * scale)
                            for p in target["route"])
            for index, point in enumerate(points):
                if index in visited:
                    continue
                if any(math.dist(point, q) <= radius for q in path):
                    visited.add(index)
                    continue
                for first, second in zip(path, path[1:]):
                    if _point_segment_distance(point, first, second) <= radius:
                        visited.add(index)
                        break
        return len(visited)

    def _planned_control_ratio(self, items, required: int) -> float:
        posts = [a for a in items
                 if str(getattr(a, "role", "")).startswith("post:")]
        pool = posts or list(items)
        if not pool or required <= 0:
            return 0.0
        start_s = min(float(a.start_s) for a in pool)
        end_s = max(float(a.end_s) for a in pool)
        span = end_s - start_s
        if span <= 1e-9:
            return 1.0 if len(pool) >= required else 0.0
        events = []
        for assignment in pool:
            events.append((float(assignment.start_s), 1))
            events.append((float(assignment.end_s), -1))
        events.sort(key=lambda item: (item[0], -item[1]))
        controlled = 0.0
        count = 0
        previous = start_s
        for moment, delta in events:
            if moment > previous and count >= required:
                controlled += moment - previous
            count += delta
            previous = moment
        return min(1.0, controlled / span)

    # ---------------- 评分 ----------------
    def candidate_cost(self, end_s: float, risk: float, energy: float,
                       parent_task_id: str = "", task_type: str = "",
                       metric_raw: float = 0.0,
                       time_ref: Optional[float] = None) -> float:
        row = self.row_for(parent_task_id)
        w_t, w_e, w_x = row[0], row[1], row[2]
        w_m = sum(row[3:])
        reference = max(1.0, float(time_ref if time_ref is not None
                                   else self.task_time_ref(parent_task_id)))
        time_norm = clip_component(float(end_s) / reference)
        energy_norm = clip_component(float(energy) / ENERGY_REF)
        risk_norm = clip_component(float(risk) / RISK_REF)
        metric_norm = clip_component(float(metric_raw) / METRIC_REF)
        # 极小项只做同分裁决，避免全零候选无法排序。
        failed=any(v>COMPONENT_CAP for v in (float(end_s)/reference,float(energy)/ENERGY_REF,
                                            float(risk)/RISK_REF,float(metric_raw)/METRIC_REF))
        return (float(failed)*1e6+w_t * time_norm + w_e * energy_norm + w_x * risk_norm
                + w_m * metric_norm
                + 1e-3 * time_norm + 1e-9 * energy_norm)

    def scenario_score(self, task_scores: Dict[str, float]) -> Dict[str, Any]:
        """式 (2)：按 1/priority 归一的任务加权平均。"""
        weights = {}
        total = 0.0
        for task in self.scenario.tasks:
            if task.task_id not in task_scores:
                continue
            priority = max(1, int(task.priority))
            weights[task.task_id] = 1.0 / priority
            total += weights[task.task_id]
        if total <= 0:
            return dict(score=None, task_priority_weights={})
        normalized = {tid: w / total for tid, w in weights.items()}
        score = sum(normalized[tid] * task_scores[tid] for tid in normalized)
        return dict(score=round(score, 6),
                    task_priority_weights=normalized)

    # ---------------- 汇总 ----------------
    def metrics(self, assignments) -> Dict[str, Any]:
        assignments = list(assignments)
        makespan = max([a.end_s for a in assignments] or [0.0])
        total_energy = sum(a.energy for a in assignments)
        total_exposure = sum(a.risk for a in assignments)
        per_platform = [self.detection_probability(a.risk)
                        for a in assignments]
        by_task: Dict[str, list] = {}
        for assignment in assignments:
            by_task.setdefault(assignment.parent_task_id, []).append(assignment)
        task_metrics = {}
        task_scores = {}
        failed_tasks = []
        for task in self.scenario.tasks:
            items = by_task.get(task.task_id, [])
            row = self.row_for(task.task_id)
            metric = self.task_metric(task.task_type, items, task.task_id)
            reference = self.task_time_ref(task.task_id)
            time_raw = (max(a.end_s for a in items) / reference) if items else None
            energy_raw = sum(a.energy for a in items) / ENERGY_REF
            exposure_raw = sum(a.risk for a in items) / RISK_REF
            components = {
                "time": clip_component(time_raw) if time_raw is not None else COMPONENT_CAP,
                "energy": clip_component(energy_raw),
                "exposure": clip_component(exposure_raw),
                "metric": metric["value"],
            }
            score = (row[0] * components["time"] + row[1] * components["energy"]
                     + row[2] * components["exposure"]
                     + sum(row[3:]) * components["metric"])
            failed = (not items or metric["failed"]
                      or (time_raw is not None and time_raw > COMPONENT_CAP)
                      or energy_raw > COMPONENT_CAP
                      or exposure_raw > COMPONENT_CAP)
            if failed:
                failed_tasks.append(task.task_id)
            task_scores[task.task_id] = score
            task_metrics[task.task_id] = dict(
                task_type=task.task_type,
                objective=self.task_objectives[task.task_id],
                objective_label=OBJECTIVE_LABELS.get(self.task_objectives[task.task_id],
                                                     self.task_objectives[task.task_id]),
                label=TASK_METRIC_LABELS.get(task.task_type, "无专项指标"),
                assigned=len(items),
                completion_s=round(max(a.end_s for a in items), 3) if items else None,
                energy=round(sum(a.energy for a in items), 3),
                exposure=round(sum(a.risk for a in items), 3),
                weights=dict(zip(TASK_WEIGHT_KEYS, (round(w, 4) for w in row))),
                components={k: round(v, 4) for k, v in components.items()},
                metric=metric,
                score=round(score, 6),
                failed=bool(failed),
            )
        aggregate = self.scenario_score(task_scores)
        if self.legacy_weights is not None and not any(
                "objective" in (task.params or {}) for task in self.scenario.tasks):
            weight_info = {
                "time": round(self.legacy_weights[0], 4),
                "risk": round(self.legacy_weights[1], 4),
                "exposure": round(self.legacy_weights[1], 4),
                "energy": round(self.legacy_weights[2], 4),
            }
        else:
            weight_info = {
                "mode": self.objective,
                "per_task": {tid: dict(zip(TASK_WEIGHT_KEYS,
                                           (round(w, 4) for w in row)))
                             for tid, row in self.task_weights.items()},
            }
        return {
            "objective": self.objective,
            "default_objective": self.objective,
            "objective_scope": "per_task",
            "task_objectives": dict(self.task_objectives),
            "objective_label": OBJECTIVE_LABELS.get(self.objective,
                                                    self.objective),
            "weights": weight_info,
            "makespan_s": round(makespan, 3),
            "total_energy": round(total_energy, 3),
            # 暴露量沿用历史的 total_risk 字段名，避免旧报表读取方断链。
            "total_exposure": round(total_exposure, 3),
            "total_risk": round(total_exposure, 3),
            "detection_probability": round(
                self.detection_probability(total_exposure), 4),
            "max_platform_detection_probability": round(
                max(per_platform) if per_platform else 0.0, 4),
            "expected_detections": round(sum(per_platform), 4),
            "task_metrics": task_metrics,
            "scenario_score": aggregate["score"],
            "task_priority_weights": aggregate["task_priority_weights"],
            "failed_tasks": failed_tasks,
            "objective_eligible": not failed_tasks,
            "normalization": dict(time_ref_s=self.time_ref,
                                  energy_ref=ENERGY_REF,
                                  exposure_ref=RISK_REF,
                                  metric_ref=METRIC_REF,
                                  clip=[0.0, COMPONENT_CAP]),
        }


def _point_segment_distance(point: Point, first: Point, second: Point) -> float:
    dx, dy = second[0] - first[0], second[1] - first[1]
    length2 = dx * dx + dy * dy
    if length2 <= 1e-12:
        return math.dist(point, first)
    ratio = max(0.0, min(1.0, ((point[0] - first[0]) * dx
                               + (point[1] - first[1]) * dy) / length2))
    closest = (first[0] + ratio * dx, first[1] + ratio * dy)
    return math.dist(point, closest)
