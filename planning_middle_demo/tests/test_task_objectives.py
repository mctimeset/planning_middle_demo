# -*- coding: utf-8 -*-
"""任务指标目标函数回归：对照《三种优化目标实现说明_任务指标极简方案_20261201》。

运行（在 planning_middle_demo 目录）：
    python -m unittest tests.test_task_objectives -v
"""

import os
import sys
import unittest
from types import SimpleNamespace

BASE_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if BASE_DIR not in sys.path:
    sys.path.insert(0, BASE_DIR)

from interop.cost import (
    CLASS_ENERGY_RATES, CostModel, TASK_WEIGHT_PRESETS, preset_for,
    protection_of, signature_of,
)
from interop.message import parse_message


def _platform(kind="UGV"):
    return SimpleNamespace(platform_class=kind,
                           is_air=kind in ("PLANE", "QUAV"))


def _task(task_id="T1", task_type="T-PTL", priority=1, window_end=200.0,
          params=None, target=None):
    return SimpleNamespace(task_id=task_id, task_type=task_type,
                           priority=priority, window_end_s=window_end,
                           window_start_s=0.0, min_units=1, max_units=None,
                           params=params or {},
                           target=target or {"point": [0, 0]})


def _scenario(tasks):
    return SimpleNamespace(tasks=tasks, constraints=[], cell_size_m=1.0)


def _assignment(parent="T1", role="", start=0.0, end=100.0, path=None,
                path_length_m=0.0, target=None, energy=0.0, risk=0.0):
    return SimpleNamespace(parent_task_id=parent, role=role, start_s=start,
                           end_s=end, path=path or [],
                           path_length_m=path_length_m,
                           target=target or {"point": [0, 0]},
                           energy=energy, risk=risk)


class EnergyRateTests(unittest.TestCase):
    def test_rates_match_document_table3(self):
        self.assertEqual(CLASS_ENERGY_RATES["UGV"], (0.80, 0.20))
        self.assertEqual(CLASS_ENERGY_RATES["TANK"], (1.20, 0.30))
        self.assertEqual(CLASS_ENERGY_RATES["PLANE"], (0.60, 1.20))
        self.assertEqual(CLASS_ENERGY_RATES["QUAV"], (0.40, 0.30))

    def test_containment_config_A_and_B(self):
        model = CostModel(_scenario([_task(task_type="T-SEC")]))
        ugv, quav = _platform("UGV"), _platform("QUAV")
        ground = model.energy(ugv, 1200.0, 180.0)
        air = model.energy(quav, 2000.0, 180.0)
        self.assertAlmostEqual(ground, 1.56, places=6)
        self.assertAlmostEqual(air, 1.70, places=6)
        self.assertAlmostEqual(5 * ground + air, 9.50, places=6)
        self.assertAlmostEqual(3 * ground + air, 6.38, places=6)
        self.assertAlmostEqual(
            3 * model.energy(ugv, 1200.0, 300.0)
            + model.energy(quav, 2000.0, 300.0), 8.18, places=6)
        self.assertAlmostEqual(
            5 * model.energy(ugv, 1200.0, 120.0)
            + model.energy(quav, 2000.0, 120.0), 8.20, places=6)


class SignatureProtectionTests(unittest.TestCase):
    def test_document_table6_values(self):
        expected = {"UGV": 0.616, "TANK": 0.800, "PLANE": 0.905, "QUAV": 0.276}
        for kind, value in expected.items():
            self.assertAlmostEqual(signature_of(kind), value, places=3)

    def test_document_table7_protection(self):
        expected = {"UGV": 0.22, "TANK": 0.28, "PLANE": 0.085, "QUAV": 0.085}
        for kind, value in expected.items():
            self.assertAlmostEqual(protection_of(kind), value, places=3)

    def test_protection_clipped_to_08(self):
        import interop.cost as cost
        original = cost.CLASS_PROTECTION_FACTORS["UGV"]
        cost.CLASS_PROTECTION_FACTORS["UGV"] = (1.0, 1.0, 1.0)
        try:
            self.assertAlmostEqual(protection_of("UGV"), 0.8, places=9)
        finally:
            cost.CLASS_PROTECTION_FACTORS["UGV"] = original


class WeightPresetTests(unittest.TestCase):
    def test_rows_sum_to_one_and_single_task_weight(self):
        active = {"T-ASL": 3, "T-RCN": 4, "T-SEC": 5, "T-PTL": 6, "T-HLD": 7}
        for task_type, row in TASK_WEIGHT_PRESETS.items():
            self.assertAlmostEqual(sum(row), 1.0, places=9)
            for index in range(3, 8):
                if index == active[task_type]:
                    self.assertGreaterEqual(row[index], 0.5)
                else:
                    self.assertEqual(row[index], 0.0)

    def test_custom_weights_validation(self):
        task = _task(task_type="T-SEC", params={
            "objective_weights": {"time": 0.1, "energy": 0.1, "exposure": 0.1,
                                  "sec": 0.7}})
        model = CostModel(_scenario([task]))
        self.assertEqual(model.row_for("T1")[5], 0.7)
        bad = _task(task_type="T-SEC", params={
            "objective_weights": {"time": 0.1, "energy": 0.1, "exposure": 0.1,
                                  "sec": 0.6}})
        with self.assertRaises(ValueError):
            CostModel(_scenario([bad]))
        cross = _task(task_type="T-SEC", params={
            "objective_weights": {"time": 0.1, "energy": 0.1, "exposure": 0.1,
                                  "sec": 0.6, "ptl": 0.1}})
        with self.assertRaises(ValueError):
            CostModel(_scenario([cross]))

    def test_direction_rows_keep_task_metric_and_split_base(self):
        # 时效方向：T-ASL 基础剩余 0.5 按 80/10/10 分配，指标仍 0.5。
        row = preset_for("T-ASL", "timeliness")
        self.assertAlmostEqual(row[0], 0.40, places=9)
        self.assertAlmostEqual(row[1], 0.05, places=9)
        self.assertAlmostEqual(row[2], 0.05, places=9)
        self.assertAlmostEqual(row[3], 0.50, places=9)
        self.assertAlmostEqual(sum(row), 1.0, places=9)
        # 暴露方向：T-RCN 基础剩余 0.4，暴露占 0.32，指标仍 0.6。
        row = preset_for("T-RCN", "exposure")
        self.assertAlmostEqual(row[2], 0.32, places=9)
        self.assertAlmostEqual(row[4], 0.60, places=9)
        # 能耗方向：T-SEC 基础剩余 0.3，能耗占 0.24，指标仍 0.7。
        row = preset_for("T-SEC", "energy")
        self.assertAlmostEqual(row[1], 0.24, places=9)
        self.assertAlmostEqual(row[5], 0.70, places=9)
        # 中性任务按方向 80/10/10，无指标。
        row = preset_for("T-NAV", "energy")
        self.assertAlmostEqual(row[1], 0.80, places=9)
        self.assertEqual(row[3:], (0.0,) * 5)

    def test_direction_switch_changes_rows_not_metric_weights(self):
        task = _task(task_type="T-HLD")
        time_model = CostModel(_scenario([task]), objective="timeliness")
        energy_model = CostModel(_scenario([task]), objective="energy")
        self.assertGreater(time_model.row_for("T1")[0],
                           energy_model.row_for("T1")[0])
        self.assertGreater(energy_model.row_for("T1")[1],
                           time_model.row_for("T1")[1])
        self.assertEqual(time_model.row_for("T1")[7], 0.7)
        self.assertEqual(energy_model.row_for("T1")[7], 0.7)

    def test_task_auto_alias_maps_to_timeliness(self):
        model = CostModel(_scenario([_task(task_type="T-SEC")]),
                          objective="task_auto")
        self.assertEqual(model.objective, "timeliness")
        self.assertAlmostEqual(model.row_for("T1")[5], 0.7, places=9)


class TaskMetricTests(unittest.TestCase):
    def test_asl_speed_cost(self):
        model = CostModel(_scenario([_task(task_type="T-ASL")]))
        fast = [_assignment(role="assault", start=0.0, end=50.0,
                            path_length_m=400.0)]
        slow = [_assignment(role="assault", start=0.0, end=80.0,
                            path_length_m=400.0)]
        self.assertAlmostEqual(
            model.task_metric("T-ASL", fast, "T1")["raw"], 1.0, places=6)
        self.assertAlmostEqual(
            model.task_metric("T-ASL", slow, "T1")["raw"], 1.6, places=6)
        failed = model.task_metric("T-ASL", slow, "T1",
                                   extra={"achieved": False})
        self.assertEqual(failed["value"], 3.0)
        self.assertTrue(failed["failed"])

    def test_rcn_coverage_cost(self):
        model = CostModel(_scenario([
            _task(task_type="T-RCN", window_end=220.0)]))
        items = [_assignment(start=0.0, end=160.0)]
        metric = model.task_metric("T-RCN", items, "T1")
        self.assertAlmostEqual(metric["raw"], 160.0 / 220.0, places=6)
        self.assertTrue(metric["proxy"])

    def test_sec_missing_gate_proxy(self):
        task = _task(task_type="T-SEC", params={"gates": [
            {"gate_id": "G-A", "point": [0, 0]},
            {"gate_id": "G-B", "point": [10, 0]}]})
        model = CostModel(_scenario([task]))
        both = [_assignment(role="gate:G-A"), _assignment(role="gate:G-B")]
        one = [_assignment(role="gate:G-A")]
        self.assertEqual(model.task_metric("T-SEC", both, "T1")["raw"], 0.0)
        self.assertAlmostEqual(
            model.task_metric("T-SEC", one, "T1")["raw"], 0.5, places=6)
        execution = model.task_metric("T-SEC", one, "T1",
                                      extra={"violations": 1,
                                             "reference_count": 2})
        self.assertAlmostEqual(execution["raw"], 0.5, places=6)
        self.assertFalse(execution["proxy"])

    def test_ptl_miss_rate(self):
        task = _task(task_type="T-PTL", params={
            "checkpoints": [[0, 0], [30, 0], [30, 30], [0, 30]],
            "follow_boundary": True, "cycles": 1},
            target={"patrol_area": [[0, 0], [30, 0], [30, 30], [0, 30]]})
        model = CostModel(_scenario([task]))
        items = [_assignment(path=[(0, 0), (30, 0), (30, 30)],
                             target={"point": [30, 30]})]
        metric = model.task_metric("T-PTL", items, "T1")
        self.assertAlmostEqual(metric["raw"], 0.25, places=6)
        execution = model.task_metric("T-PTL", items, "T1",
                                      extra={"visited_count": 3,
                                             "checkpoint_count": 4})
        self.assertAlmostEqual(execution["raw"], 0.25, places=6)
        self.assertFalse(execution["proxy"])

    def test_hld_control_ratio(self):
        task = _task(task_type="T-HLD", params={"min_on_post": 3})
        model = CostModel(_scenario([task]))
        items = [_assignment(role="post:P1", start=0.0, end=150.0),
                 _assignment(role="post:P2", start=0.0, end=150.0),
                 _assignment(role="post:P3", start=0.0, end=135.0)]
        metric = model.task_metric("T-HLD", items, "T1")
        self.assertAlmostEqual(metric["detail"]["control_ratio"], 0.90,
                               places=6)
        self.assertAlmostEqual(metric["raw"], 0.10, places=6)


class AggregationTests(unittest.TestCase):
    def test_priority_reciprocal_weights(self):
        tasks = [_task("A", priority=1), _task("B", priority=2)]
        model = CostModel(_scenario(tasks))
        result = model.scenario_score({"A": 0.2, "B": 0.5})
        self.assertAlmostEqual(result["task_priority_weights"]["A"],
                               2.0 / 3.0, places=5)
        self.assertAlmostEqual(result["task_priority_weights"]["B"],
                               1.0 / 3.0, places=5)
        self.assertAlmostEqual(result["score"],
                               (2.0 / 3.0) * 0.2 + (1.0 / 3.0) * 0.5,
                               places=5)

    def test_component_clip_and_failure_flag(self):
        task = _task(task_type="T-ASL", window_end=100.0)
        model = CostModel(_scenario([task]))
        items = [_assignment(role="assault", start=0.0, end=400.0,
                             path_length_m=10.0, energy=0.0, risk=0.0)]
        metrics = model.metrics(items)
        entry = metrics["task_metrics"]["T1"]
        self.assertEqual(entry["components"]["time"], 3.0)
        self.assertTrue(entry["failed"])
        self.assertIn("T1", metrics["failed_tasks"])

    def test_legacy_objective_keeps_three_weights(self):
        model = CostModel(_scenario([_task()]), objective="balanced")
        self.assertEqual(model.weights, (0.5, 0.3, 0.2))
        self.assertEqual(model.row_for("T1")[3:], (0.0,) * 5)
        metrics = model.metrics([_assignment(energy=1.0, risk=2.0)])
        self.assertEqual(metrics["weights"]["time"], 0.5)
        self.assertEqual(metrics["weights"]["exposure"], 0.3)
        self.assertEqual(metrics["weights"]["energy"], 0.2)


class ScenarioSmokeTests(unittest.TestCase):
    def test_containment_template_scores_with_task_weights(self):
        import json
        base = os.path.join(BASE_DIR, "interop", "scenarios")
        with open(os.path.join(base, "area_containment.message.json"),
                  encoding="utf-8-sig") as stream:
            message = json.load(stream)
        with open(os.path.join(base, "area_containment.formation.json"),
                  encoding="utf-8-sig") as stream:
            formation = json.load(stream)
        from interop.scheduler import Planner
        scenario = parse_message(message, formation)
        plan = Planner(scenario).plan()
        self.assertEqual(plan.objective, "timeliness")
        metrics = plan.objective_metrics
        self.assertIn("task_metrics", metrics)
        self.assertIsNotNone(metrics["scenario_score"])
        entry = metrics["task_metrics"]["T1"]
        self.assertEqual(entry["weights"]["sec"], 0.7)
        self.assertEqual(entry["metric"]["raw"], 0.0)
        self.assertEqual(plan.metrics.unassigned_subtasks, 0)


class ExecutionEvidenceTests(unittest.TestCase):
    def test_behavior_events_override_planning_proxy(self):
        from interop.task_evidence import execution_task_metrics
        sec = _task("SEC1", task_type="T-SEC", params={"gates": [
            {"gate_id": "G-A", "point": [0, 0]},
            {"gate_id": "G-B", "point": [10, 0]}]})
        hld = _task("HLD1", task_type="T-HLD", params={"min_on_post": 3})
        scenario = _scenario([sec, hld])
        assignments = [
            dict(parent_task_id="SEC1", role="gate:G-A", start_s=0, end_s=180),
            dict(parent_task_id="SEC1", role="gate:G-B", start_s=0, end_s=180),
            dict(parent_task_id="HLD1", role="post:P1", start_s=0, end_s=150),
        ]
        audit = [
            dict(kind="behavior_event", sim_s=200, event=dict(
                kind="containment_result", job_id="SEC1",
                metrics=dict(unauthorized_entries=1))),
            dict(kind="behavior_event", sim_s=200, event=dict(
                kind="hold_result", job_id="HLD1",
                metrics=dict(control_hold_ratio=0.9))),
        ]
        result = execution_task_metrics(scenario, audit, assignments)
        self.assertAlmostEqual(result["SEC1"]["raw"], 0.5, places=6)
        self.assertFalse(result["SEC1"]["proxy"])
        self.assertTrue(result["SEC1"]["execution_evidence"])
        self.assertAlmostEqual(result["HLD1"]["raw"], 0.1, places=6)
        self.assertFalse(result["HLD1"]["proxy"])

    def test_missing_evidence_keeps_proxy(self):
        from interop.task_evidence import execution_task_metrics
        sec = _task("SEC1", task_type="T-SEC", params={"gates": [
            {"gate_id": "G-A", "point": [0, 0]},
            {"gate_id": "G-B", "point": [10, 0]}]})
        scenario = _scenario([sec])
        assignments = [dict(parent_task_id="SEC1", role="gate:G-A",
                            start_s=0, end_s=180)]
        result = execution_task_metrics(scenario, [], assignments)
        self.assertTrue(result["SEC1"]["proxy"])
        self.assertFalse(result["SEC1"]["execution_evidence"])
        self.assertAlmostEqual(result["SEC1"]["raw"], 0.5, places=6)


if __name__ == "__main__":
    unittest.main()
