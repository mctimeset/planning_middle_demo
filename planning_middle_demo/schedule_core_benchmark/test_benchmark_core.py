"""Regression checks for probe isolation, restoration and exported task fields."""
import copy
import contextlib
import io
import json
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import benchmark_core as probe


def fixture():
    group = dict(task_id="GROUP", task_type="T-PTL", priority=2,
                 target={"route": [[0, 0], [10, 0], [10, 10]]},
                 window={"start_s": 0, "end_s": 300},
                 required_capabilities={"PTL": 2}, min_units=2, max_units=2,
                 params={"duration_s": 20, "coordination": ["simultaneous_arrival"]})
    after = dict(task_id="AFTER", task_type="T-PTL", priority=1,
                 target={"point": [20, 10]}, window={"start_s": 0, "end_s": 500},
                 depends_on=["GROUP"], required_capabilities={"PTL": 2},
                 min_units=1, max_units=1,
                 params={"duration_s": 10, "objective": "exposure"})
    message = dict(schema_version="0.3", message_id="CORE-TEST", source="UPPER",
                   issued_at="2026-12-04T00:00:00Z", tasks=[group, after])
    units = [dict(unit_id="U%d" % n, platform_class="UGV", robot_id=n,
                  position=[0, 10 * (n - 1)], speed_mps=3.0,
                  endurance_s=28800.0, capabilities={"PTL": 2 if n < 3 else 0})
             for n in (1, 2, 3)]
    formation = dict(formation={"formation_id": "CORE-TEST", "units": units},
                     constraints=[], meta={"cell_size_m": 1.0})
    return message, formation


class ProbeTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = probe.locate_app()
        cls.modules = probe.load_modules(cls.app)

    def test_router_switch_and_excluded_work(self):
        m = self.modules
        message, formation = fixture()
        # If any original excluded operation runs, fail immediately.
        with patch.object(m.routing.Router, "route", side_effect=AssertionError("real route")), \
                patch.object(m.scheduler, "validate_plan", side_effect=AssertionError("validation")), \
                patch.object(m.scheduler, "build_commands", side_effect=AssertionError("commands")), \
                patch.object(m.scheduler.Planner, "_motion_plan", side_effect=AssertionError("motion")):
            planner, plan, timing, counters = probe.run_core(m, message, formation)
        self.assertEqual(len(plan.assignments), 3)
        self.assertFalse(plan.unassigned)
        self.assertFalse(plan.commands)
        self.assertGreaterEqual(counters["router_instances_used"], 2)
        self.assertGreater(counters["proxy_route_calls"], 0)
        self.assertEqual(counters["skipped_post_validation_calls"], 1)
        self.assertEqual(counters["skipped_command_generation_calls"], 1)
        self.assertAlmostEqual(sum(timing[k] for k in
                               ("decompose_ms", "assignment_ms", "scheduling_ms")),
                               timing["three_parts_total_ms"], places=8)

    def test_restore_after_success_and_failure(self):
        m = self.modules
        originals = (m.routing.Router.route, m.scheduler.validate_plan,
                     m.scheduler.build_commands, m.scheduler.Planner._motion_plan,
                     m.scheduler.decompose, m.scheduler.hungarian)
        message, formation = fixture()
        probe.run_core(m, message, formation)
        self.assertEqual(originals, (m.routing.Router.route, m.scheduler.validate_plan,
                                    m.scheduler.build_commands, m.scheduler.Planner._motion_plan,
                                    m.scheduler.decompose, m.scheduler.hungarian))
        with patch.object(m.scheduler.Planner, "plan", side_effect=RuntimeError("intentional")):
            with self.assertRaisesRegex(RuntimeError, "intentional"):
                probe.run_core(m, message, formation)
        self.assertEqual(originals, (m.routing.Router.route, m.scheduler.validate_plan,
                                    m.scheduler.build_commands, m.scheduler.Planner._motion_plan,
                                    m.scheduler.decompose, m.scheduler.hungarian))

    def test_online_windows_still_apply(self):
        message, formation = fixture()
        message["tasks"] = message["tasks"][:1]
        message["tasks"][0]["window"]["end_s"] = 0.1
        _, plan, _, _ = probe.run_core(self.modules, message, formation)
        self.assertTrue(plan.unassigned)
        self.assertFalse(plan.assignments)

    def test_nested_geometry_is_excluded_once_and_keeps_target_changes(self):
        # A deterministic clock tests attribution, without sleep or latency bounds.
        elapsed = {"ns": 0}
        geometry = SimpleNamespace()

        def inner(scene, slots):
            elapsed["ns"] += 300_000_000
            slots[-1].target = {"point": [33, 10]}
            return slots

        def outer(scene, slots):
            elapsed["ns"] += 700_000_000
            return geometry.inner(scene, slots)

        geometry.outer, geometry.inner = outer, inner
        decompose = self.modules.scheduler.decompose

        def with_geometry(scene):
            return geometry.outer(scene, decompose(scene))

        modules = SimpleNamespace(**dict(vars(self.modules), geometry_hooks=[
            (geometry, "outer"), (geometry, "inner")]))
        message, formation = fixture()
        with patch.object(modules.scheduler, "decompose", with_geometry), \
                patch.object(probe.time, "perf_counter_ns", side_effect=lambda: elapsed["ns"]):
            planner, plan, timing, counters = probe.run_core(modules, message, formation)
        self.assertEqual(timing["geometry_preparation_ms"], 1000)
        self.assertEqual(timing["decompose_wall_ms"], 1000)
        self.assertEqual(timing["decompose_ms"], 0)
        self.assertEqual(timing["three_parts_with_geometry_ms"], 1000)
        self.assertEqual(timing["three_parts_total_ms"], 0)
        self.assertEqual(timing["preparation_except_decompose_ms"], 0)
        self.assertEqual(counters["outer_calls"], 1)
        self.assertEqual(counters["inner_calls"], 1)
        self.assertEqual(planner.subtasks[-1].target, {"point": [33, 10]})
        self.assertEqual(len(plan.assignments), 3)
        self.assertIs(geometry.outer, outer)
        self.assertIs(geometry.inner, inner)

    def test_geometry_failure_propagates_and_hooks_restore(self):
        if not self.modules.geometry_hooks:
            self.skipTest("This older source has no geometry preparation hooks")
        originals = [getattr(module, name) for module, name in self.modules.geometry_hooks]
        module, name = self.modules.geometry_hooks[0]
        message, formation = fixture()
        with patch.object(module, name, side_effect=RuntimeError("geometry failed")) as failing:
            with self.assertRaisesRegex(RuntimeError, "geometry failed"):
                probe.run_core(self.modules, message, formation)
            self.assertIs(getattr(module, name), failing)
        self.assertEqual(originals, [getattr(module, name)
                                     for module, name in self.modules.geometry_hooks])

    def test_output_has_sequence_window_dependency_peers_and_idle(self):
        message, formation = fixture()
        original = copy.deepcopy((message, formation))
        planner, plan, timing, _ = probe.run_core(self.modules, message, formation)
        self.assertEqual((message, formation), original)
        with tempfile.TemporaryDirectory() as tmp:
            directory = Path(tmp)
            output_ms = probe.write_agent_outputs(self.modules, planner, plan, timing, directory)
            self.assertGreaterEqual(output_ms, 0)
            data = json.loads((directory / "agent_tasks.json").read_text(encoding="utf-8"))
            self.assertEqual(data["timing"], timing)
            self.assertEqual(len(data["agents"]), 3)
            self.assertTrue(any(not a["tasks"] for a in data["agents"]))
            tasks = [t for a in data["agents"] for t in a["tasks"]]
            group = [t for t in tasks if t["parent_task_id"] == "GROUP"]
            after = next(t for t in tasks if t["parent_task_id"] == "AFTER")
            self.assertEqual(len(group), 2)
            self.assertAlmostEqual(group[0]["start_s"], group[1]["start_s"], places=3)
            self.assertTrue(all(t["coordination_peers"] for t in group))
            self.assertTrue(after["depends_on"])
            self.assertGreaterEqual(after["start_s"], max(t["end_s"] for t in group))
            for task in tasks:
                self.assertGreaterEqual(task["start_s"], task["window"]["start_s"])
                self.assertLessEqual(task["end_s"], task["window"]["end_s"])
                self.assertGreaterEqual(task["sequence"], 1)
                self.assertIsNotNone(task["transit_start_s"])
            self.assertIn("未执行事后校验", (directory / "agent_tasks.md").read_text(encoding="utf-8"))
            self.assertTrue((directory / "agent_tasks.csv").read_bytes().startswith(b"\xef\xbb\xbf"))

    def test_locator_from_source_and_parent_and_explicit(self):
        self.assertEqual(probe.locate_app(str(self.app)), self.app)
        with tempfile.TemporaryDirectory() as tmp:
            with self.assertRaises(ValueError):
                probe.locate_app(tmp)

    def test_cli_preserves_samples_and_reports_timeout_without_overwrite(self):
        message, formation = fixture()
        with tempfile.TemporaryDirectory() as tmp:
            base = Path(tmp)
            probe.save_json(base / "message.json", message)
            probe.save_json(base / "formation.json", formation)
            args = ["--app", str(self.app), "--message", str(base / "message.json"),
                    "--formation", str(base / "formation.json"), "--out", str(base / "results"),
                    "--repeats", "2", "--budget-ms", "0.0001"]
            stream = io.StringIO()
            with contextlib.redirect_stdout(stream):
                self.assertEqual(probe.main(args), 0)
            summary_path = base / "results/summary.json"
            before = summary_path.read_bytes()
            summary = json.loads(before)
            self.assertEqual(len(summary["samples_ms"]), 2)
            self.assertFalse(summary["all_runs_within_budget"])
            self.assertTrue(summary["all_runs_fully_assigned"])
            self.assertEqual(summary["version"], probe.VERSION)
            self.assertEqual(len(summary["samples_with_geometry_ms"]), 2)
            for record in summary["runs"]:
                raw = json.loads((base / "results" / ("run_%03d" % record["run"]) /
                                  "agent_tasks.json").read_text(encoding="utf-8"))
                self.assertEqual(record["timing"], raw["timing"])
                t = record["timing"]
                self.assertAlmostEqual(t["decompose_wall_ms"],
                    t["decompose_ms"] + t["geometry_preparation_ms"], places=8)
                self.assertAlmostEqual(t["three_parts_with_geometry_ms"],
                    t["three_parts_total_ms"] + t["geometry_preparation_ms"], places=8)
                self.assertAlmostEqual(record["with_geometry_plus_output_ms"],
                    record["compute_plus_output_ms"] + t["geometry_preparation_ms"], places=8)
                self.assertIn("geometry_preparation_ms", raw["timing"])
                self.assertIn("合计 %.3f ms" % record["timing"]["three_parts_total_ms"], stream.getvalue())
            with self.assertRaises(FileExistsError):
                probe.main(args)
            self.assertEqual(summary_path.read_bytes(), before)


if __name__ == "__main__":
    unittest.main(verbosity=2)
