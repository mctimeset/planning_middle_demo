# -*- coding: utf-8 -*-

import math
import json
import tempfile
import unittest
from pathlib import Path

from interop.benchmark_scenarios import build_suite, run_suite
from interop.gate import target_inside_no_go
from interop.message import parse_message
from interop.scheduler import Planner
from interop.templates import decompose
from interop.urban_maps import scene_geometry


class BenchmarkScenarioTests(unittest.TestCase):
    def test_full_map_workbench_scales_only_area_templates_once(self):
        import workbench_server as server
        from interop.geometry import bbox, polygon_centroid

        key = 'interop_bench_multitask'
        raw = server._BENCHMARK_SUITE[key].message
        message, _ = server.interop_inputs_for(key)
        self.assertEqual(message, server.interop_inputs_for(key)[0])
        self.assertEqual(raw, build_suite()[key].message)
        from interop.demo_defaults import default_span_m, TASK_FLEETS
        areas = {'T-SEC': 'defense_area', 'T-PTL': 'patrol_area', 'T-RCN': 'area'}
        for source, task in zip(raw['tasks'], message['tasks']):
            self.assertEqual(task['min_units'], sum(TASK_FLEETS[task['task_type']].values()))
            if task['task_type'] not in areas:
                self.assertEqual(task['target'], source['target'])
                continue
            field = areas[task['task_type']]
            polygon = task['target'][field]
            x0, y0, x1, y1 = bbox(polygon)
            self.assertAlmostEqual(max(x1-x0, y1-y0), default_span_m(task['task_type']), places=5)
            self.assertEqual(polygon_centroid(polygon),
                             polygon_centroid(source['target'][field]))
        recon = next(t for t in message['tasks'] if t['task_type'] == 'T-RCN')
        self.assertEqual(recon['params']['platform_mix']['counts'],
                         {'TANK': 2})
        self.assertEqual(recon['params']['search_strategy'], 'parallel_sweep')
        self.assertEqual(len(recon['params']['search_points']), 4)
        self.assertTrue(recon['params']['enforce_flight_envelope'])
        import containment_geom as geom
        security = next(t for t in message['tasks'] if t['task_type'] == 'T-SEC')
        for intruder, gate in zip(security['params']['intruders'], security['params']['gates']):
            fraction = geom.first_entry_fraction(security['target']['defense_area'],
                                                 intruder['start'], intruder['goal'])
            self.assertIsNotNone(fraction)
            crossing = [a+fraction*(b-a) for a,b in zip(intruder['start'], intruder['goal'])]
            self.assertLess(math.dist(crossing, gate['point']), 1e-5)

    def test_full_map_followup_tasks_have_time_after_the_first_wave(self):
        import workbench_server as server
        key = 'interop_bench_multitask'
        message, _ = server.interop_inputs_for(key)
        limit = server.validate_config({'scenario': key})['max_ticks']
        for task in message['tasks']:
            end = task['window']['end_s']
            self.assertEqual(end, limit if task.get('depends_on') else 1800)
            if 'attack_window' in task['params']:
                self.assertEqual(task['params']['attack_window'][1], end - 60)

    def test_suite_uses_existing_formation_and_five_task_types(self):
        suite = build_suite()
        self.assertEqual(
            set(suite),
            {
                "interop_bench_multitask",
                "interop_bench_deadlines",
                "interop_bench_threats",
                "interop_bench_chokepoint",
            },
        )
        for bundle in suite.values():
            scenario = parse_message(bundle.message, bundle.formation)
            self.assertEqual(len(scenario.platforms), 50)
            self.assertEqual(
                sum(item.platform_class == "QUAV" for item in scenario.platforms),
                10,
            )
            self.assertEqual(
                sum(item.platform_class == "PLANE" for item in scenario.platforms),
                10,
            )
            self.assertFalse(any(
                item.platform_class == "WING"
                for item in scenario.platforms
            ))
            self.assertEqual(len(scenario.tasks), 5)
            self.assertEqual(
                {task.task_type for task in scenario.tasks},
                {"T-RCN", "T-SEC", "T-PTL", "T-HLD", "T-ASL"},
            )

    def test_benchmark_uses_current_roster_and_completion_windows(self):
        suite = build_suite()
        for name, bundle in suite.items():
            self.assertNotIn("WING", json.dumps(bundle.message), name)
            self.assertNotIn("WING", json.dumps(bundle.formation), name)
            scenario = parse_message(bundle.message, bundle.formation)
            quav = [
                item for item in scenario.platforms
                if item.platform_class == "QUAV"
            ]
            self.assertEqual({item.robot_id for item in quav}, set(range(41, 51)))
            plane = [
                item for item in scenario.platforms
                if item.platform_class == "PLANE"
            ]
            self.assertEqual({item.robot_id for item in plane}, set(range(31, 41)))
        showcase = suite["interop_bench_multitask"]
        windows = {
            task["task_id"]: task["window"]["end_s"]
            for task in showcase.message["tasks"]
        }
        self.assertGreaterEqual(windows["BENCH-PTL"], 3600)
        self.assertTrue(all(
            windows[task_id] >= 1800
            for task_id in windows if task_id != "BENCH-PTL"
        ))

    def test_showcase_authors_cross_area_event_graph(self):
        bundle = build_suite()["interop_bench_multitask"]
        tasks = {task["task_id"]: task for task in bundle.message["tasks"]}
        expected = {
            "BENCH-PTL": {
                "depends_on": ["BENCH-RCN"],
                "after_event": {
                    "task_id": "BENCH-RCN",
                    "kind": "coverage_reached",
                },
            },
            "BENCH-HLD": {
                "depends_on": ["BENCH-RCN"],
                "after_event": {
                    "task_id": "BENCH-RCN",
                    "kind": "coverage_reached",
                },
            },
            "BENCH-ASL": {
                "depends_on": ["BENCH-SEC"],
                "after_event": {
                    "task_id": "BENCH-SEC",
                    "kind": "control_established",
                },
            },
        }
        for task_id, contract in expected.items():
            self.assertEqual(tasks[task_id]["depends_on"], contract["depends_on"])
            self.assertEqual(
                tasks[task_id]["params"]["after_event"],
                contract["after_event"],
            )
        for task_id in ("BENCH-RCN", "BENCH-SEC"):
            self.assertEqual(
                tasks[task_id]["params"]["advance_gate"],
                {
                    "kind": "key",
                    "tasks": [task_id],
                    "on_failure": "block",
                },
            )

    def test_suite_uses_packaged_maps_for_planner_and_display(self):
        expected = {
            "interop_bench_multitask": "residential",
            "interop_bench_deadlines": "downtown",
            "interop_bench_threats": "mixed",
            "interop_bench_chokepoint": "downtown",
        }
        for name, bundle in build_suite().items():
            meta = bundle.formation["meta"]
            self.assertEqual(meta["map_id"], expected[name])
            self.assertEqual(
                meta["map_geometry_authority"], "planning_and_display"
            )
            self.assertGreater(meta["map_constraint_count"], 0)
            urban_constraints = [
                item for item in bundle.formation["constraints"]
                if str(item.get("constraint_id", "")).startswith("URBAN-")
            ]
            self.assertEqual(
                len(urban_constraints), meta["map_constraint_count"]
            )
            display = scene_geometry(meta)
            self.assertEqual(display["map_id"], meta["map_id"])
            self.assertTrue(display["roads"])
            self.assertTrue(display["buildings"])
            self.assertEqual(
                len(display["buildings"]), len(
                    [
                        item for item in urban_constraints
                        if "BUILDING-" in item["constraint_id"]
                    ]
                ),
            )

    def test_threat_objective_reduces_exposure(self):
        bundle = build_suite()["interop_bench_threats"]
        scenario = parse_message(bundle.message, bundle.formation)
        urgency = Planner(scenario, objective="timeliness").plan()
        exposure = Planner(scenario, objective="exposure").plan()
        self.assertGreater(
            urgency.objective_metrics["total_exposure"],
            exposure.objective_metrics["total_exposure"],
        )
        self.assertLessEqual(
            exposure.objective_metrics["total_exposure"], 1e-9
        )
        self.assertEqual(
            urgency.metrics.assigned_subtasks
            + urgency.metrics.unassigned_subtasks,
            26,
        )
        self.assertEqual(
            exposure.metrics.assigned_subtasks
            + exposure.metrics.unassigned_subtasks,
            26,
        )

    def test_showcase_resources_are_fully_assignable(self):
        bundle = build_suite()["interop_bench_multitask"]
        scenario = parse_message(bundle.message, bundle.formation)
        plan = Planner(scenario, objective="balanced").plan()
        self.assertEqual(plan.metrics.assigned_subtasks, 26)
        self.assertEqual(plan.metrics.unassigned_subtasks, 0)
        self.assertEqual(plan.metrics.tasks_fully_assigned, 5)
        self.assertLess(plan.metrics.makespan_s, 700)

    def test_benchmark_slots_do_not_start_inside_urban_buildings(self):
        for name, bundle in build_suite().items():
            scenario = parse_message(bundle.message, bundle.formation)
            blocked = [
                subtask.subtask_id
                for subtask in decompose(scenario)
                if target_inside_no_go(subtask.target, scenario.constraints)
            ]
            self.assertEqual(blocked, [], name)

    def test_chokepoint_has_a_map_valid_long_range_task(self):
        bundle = build_suite()["interop_bench_chokepoint"]
        patrol = next(
            task for task in bundle.message["tasks"]
            if task["task_id"] == "BENCH-PTL"
        )
        area = patrol["target"]["patrol_area"]
        center = [
            sum(point[0] for point in area) / len(area),
            sum(point[1] for point in area) / len(area),
        ]
        units = bundle.formation["formation"]["units"]
        origin = [
            sum(unit["position"]["x"] for unit in units) / len(units),
            sum(unit["position"]["y"] for unit in units) / len(units),
        ]
        distance_m = math.hypot(
            center[0] - origin[0], center[1] - origin[1]
        )
        self.assertGreaterEqual(distance_m, 350.0)
        self.assertGreaterEqual(
            max(
                math.hypot(point[0] - origin[0], point[1] - origin[1])
                for point in area
            ),
            400.0,
        )
        bounds = bundle.formation["meta"]["map_scene_bounds"]
        for point in area + [
            patrol["params"]["observation_target"]["start"],
            patrol["params"]["observation_target"]["goal"],
        ]:
            self.assertGreaterEqual(point[0], bounds[0])
            self.assertLessEqual(point[0], bounds[2])
            self.assertGreaterEqual(point[1], bounds[1])
            self.assertLessEqual(point[1], bounds[3])

    def test_deadline_scenario_exercises_partial_assignment(self):
        bundle = build_suite()["interop_bench_deadlines"]
        scenario = parse_message(bundle.message, bundle.formation)
        plan = Planner(scenario, objective="timeliness").plan()
        self.assertGreater(plan.metrics.unassigned_subtasks, 0)
        self.assertTrue(plan.unassigned)
        self.assertTrue(
            any(item.get("reason") == "WINDOW" for item in plan.unassigned)
        )

    def test_suite_materializes_scene_and_plan_artifacts(self):
        with tempfile.TemporaryDirectory() as tmp:
            payload = run_suite(
                Path(tmp), objectives=("timeliness", "exposure")
            )
            self.assertEqual(payload["scenario_count"], 4)
            for scenario in payload["scenarios"]:
                self.assertEqual(len(scenario["results"]), 2)
                root = Path(tmp) / scenario["name"]
                self.assertTrue((root / "message.json").is_file())
                self.assertTrue((root / "formation.json").is_file())
                self.assertTrue((root / "plan-timeliness.json").is_file())
                self.assertTrue((root / "plan-exposure.json").is_file())

    def test_workbench_exposes_benchmarks_without_adding_demo_scenes(self):
        import workbench_server
        from desktop_workflow import get_config

        self.assertEqual(len(workbench_server.SCENARIOS), 5)
        self.assertEqual(len(workbench_server.BENCHMARK_SCENARIOS), 4)
        self.assertEqual(len(workbench_server.CASE_SCENARIOS), 2)
        self.assertEqual(set(workbench_server.MAP_SCENARIOS), {'interop_overture_navigation'})
        self.assertEqual(len(workbench_server.ALL_SCENARIOS), 13)
        self.assertIn('zkk_task', workbench_server.ALL_SCENARIOS)
        config = workbench_server.validate_config(
            {
                "scenario": "interop_bench_multitask",
                "mode": "normal",
                "motion": "real",
                "objective": "balanced",
                "avoid": True,
                "behavior": True,
                "max_ticks": 700,
                "planner": "interop",
            }
        )
        self.assertEqual(config["scenario"], "interop_bench_multitask")
        message, formation = workbench_server.interop_inputs_for(
            "interop_bench_multitask"
        )
        self.assertEqual(len(message["tasks"]), 5)
        self.assertEqual(len(formation["formation"]["units"]), 50)
        scenario = parse_message(message, formation)
        self.assertFalse(
            any(item.platform_class == "WING" for item in scenario.platforms)
        )
        self.assertEqual(
            sum(item.platform_class == "PLANE" for item in scenario.platforms),
            10,
        )
        self.assertEqual(
            sum(item.platform_class == "QUAV" for item in scenario.platforms),
            10,
        )
        self.assertEqual(
            workbench_server.validate_config(
                {"scenario": "interop_bench_multitask"}
            )["max_ticks"],
            3600,
        )
        draft = get_config(workbench_server, "interop_bench_multitask")
        self.assertTrue(draft["editable"])
        self.assertEqual(draft["summary"]["tasks"], 5)
        self.assertEqual(draft["summary"]["platforms"], 50)


if __name__ == "__main__":
    unittest.main()
