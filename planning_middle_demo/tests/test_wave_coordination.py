"""Multi-area waves: data-driven grouping, execution gates, resource reuse."""
from copy import deepcopy
import json
from pathlib import Path
import unittest

from interop.message import parse_message
from interop.runtime import InteropPlanner, to_v2_dict
from interop.templates import decompose
from interop.waves import compile_waves, parse_advance_gate
from run_demo_v2 import simulate


def _ugv(no, x, y):
    return dict(
        unit_id="U%d" % no, platform_type="ifv", platform_class="UGV",
        robot_id=no, capabilities={"RCN": 2, "STK": 1, "PTL": 2, "HLD": 2},
        position={"x": x, "y": y}, altitude_m=0.0,
        vertical_speed_mps=0.0, heading_rad=0.0, speed_mps=3.0,
        endurance_s=21600.0, status="READY")


def _formation(count=5):
    return dict(
        formation=dict(
            formation_id="F-WAVE",
            units=[_ugv(index + 1, index * 4, -20) for index in range(count)]),
        constraints=[],
        meta={"cell_size_m": 1.0, "plan_id": "P-WAVE",
              "grid_bounds_m": [-100, -100, 200, 200]})


def _task(task_id, point, slots=1, depends_on=(), extra=None,
          window_end=120, priority=1):
    params = {"duration_s": 10}
    if slots > 1:
        params["slots"] = slots
    if extra:
        params.update(extra)
    return dict(
        task_id=task_id, task_type="T-PTL", priority=priority,
        target={"point": list(point)},
        window={"start_s": 0, "end_s": window_end},
        required_capabilities={"PTL": 1},
        min_units=slots, max_units=slots,
        params=params, depends_on=list(depends_on))


def _message(tasks):
    return dict(
        schema_version="0.3", message_id="MSG-WAVE",
        issued_at="2026-12-10T00:00:00Z", source="UPPER", tasks=tasks)


def _run(tasks, formation=None, max_attempts=2, timeline=None,
         max_ticks=100, window_end=120):
    formation = formation or _formation()
    message = _message(tasks)
    scenario = parse_message(message, formation)
    data = to_v2_dict(scenario, message, formation)
    data["K"] = 1
    if timeline:
        data["timeline"] = timeline
    planner = InteropPlanner(scenario, objective="makespan", data=data)
    report, audit = simulate(
        data, mode="normal", motion="teleport", max_ticks=max_ticks,
        planner=planner, K=1, max_attempts=max_attempts)
    return report, audit, data, message, formation


def _dispatch_times(audit):
    rows = {}
    for row in audit:
        if row.get("kind") == "job_dispatched":
            rows.setdefault(row["job_id"], []).append(row["sim_s"])
    return rows


def _terminal_times(audit, job_ids):
    rows = []
    for row in audit:
        if row.get("job_id") in job_ids and row.get("kind") in (
                "job_succeeded", "job_failed"):
            rows.append(row["sim_s"])
    return rows


class TemplateDependencyTests(unittest.TestCase):
    def test_task_gate_does_not_replace_organic_subtask_dependency(self):
        root = Path(__file__).resolve().parents[1]
        message = json.loads(
            (root / "interop/scenarios/asl_junction.message.json")
            .read_text(encoding="utf-8-sig"))
        formation = json.loads(
            (root / "interop/scenarios/asl_junction.formation.json")
            .read_text(encoding="utf-8-sig"))
        message["tasks"][0]["depends_on"] = ["PRE"]
        message["tasks"].append(dict(
            task_id="PRE", task_type="T-PTL", priority=2,
            target={"point": [0, 0]},
            window={"start_s": 0, "end_s": 700},
            required_capabilities={"PTL": 1},
            min_units=1, max_units=1, params={"duration_s": 10}))
        scenario = parse_message(message, formation)
        items = decompose(scenario)
        assault = [item for item in items if item.role == "assault"]
        self.assertTrue(assault)
        for item in assault:
            self.assertIn("PRE-S1", item.depends_on)
            self.assertTrue(any(dep.startswith("ASL-JUNCTION-1-S")
                                and dep != item.subtask_id
                                for dep in item.depends_on))


class WaveBookTests(unittest.TestCase):
    def test_legacy_no_dependency_input_stays_one_wave(self):
        tasks = [_task("T%d" % index, (index * 5, 0))
                 for index in range(1, 4)]
        formation = _formation()
        scenario = parse_message(_message(tasks), formation)
        book = compile_waves(scenario.tasks, scenario.platforms)
        self.assertEqual([spec.task_ids for spec in book.waves],
                         [["T1", "T2", "T3"]])
        self.assertEqual(book.wave_of("T1"), 0)

    def test_auto_grouping_respects_force_capacity(self):
        tasks = [_task("T%d" % index, (index * 5, 0),
                       extra={"wave_auto": True})
                 for index in range(1, 5)]
        formation = _formation(2)
        scenario = parse_message(_message(tasks), formation)
        book = compile_waves(scenario.tasks, scenario.platforms)
        self.assertEqual(
            [spec.task_ids for spec in book.waves],
            [["T1", "T2"], ["T3", "T4"]])

    def test_explicit_wave_and_dependency_are_both_respected(self):
        tasks = [
            _task("A", (0, 0)),
            _task("B", (10, 0), depends_on=["A"]),
            _task("C", (20, 0), extra={"wave": 2}),
        ]
        scenario = parse_message(_message(tasks), _formation())
        book = compile_waves(scenario.tasks, scenario.platforms)
        self.assertEqual(
            [spec.task_ids for spec in book.waves], [["A"], ["B"], ["C"]])

    def test_advance_gate_parsing(self):
        gate = parse_advance_gate("ratio:0.6")
        self.assertEqual((gate["kind"], gate["ratio"]), ("ratio", 0.6))
        gate = parse_advance_gate(
            {"kind": "key", "tasks": ["A"], "on_failure": "degrade"})
        self.assertEqual(gate["kind"], "key")
        self.assertEqual(gate["tasks"], ["A"])
        self.assertEqual(gate["on_failure"], "degrade")


class WaveExecutionTests(unittest.TestCase):
    def test_late_planning_does_not_charge_waiting_before_the_snapshot(self):
        from types import SimpleNamespace
        from interop.scheduler import Planner
        tasks = [_task('NEXT', (40, 0), slots=2, window_end=2000)]
        formation = _formation(4)
        message = _message(tasks)
        scene = parse_message(message, formation)
        planner = InteropPlanner(scene, data=to_v2_dict(scene, message, formation))
        planner.wave_book = None
        core = SimpleNamespace(now=753, platforms={}, active={}, platform_cmd={},
                               dynamic_ends={}, jobs={'NEXT': SimpleNamespace(
                                   status='pending', work=10, progress=0, attempts=0)})
        snapshot = planner._snapshot(core)
        solver = Planner(snapshot)
        plan = solver.plan()
        self.assertEqual(len(plan.assignments), 2)
        self.assertEqual(solver._wait_seconds(SimpleNamespace(free_s=0), 50, 800), 0)
        self.assertEqual(solver._wait_seconds(SimpleNamespace(free_s=0), 20, 800), 27)
        self.assertEqual(solver._wait_seconds(SimpleNamespace(free_s=900), 20, 1000), 80)

    def test_handoff_retains_only_previously_dispatched_members(self):
        from fleet import pid_of
        tasks = [_task('FIRST', (10, 0)),
                 _task('NEXT', (30, 0), depends_on=['FIRST'],
                       extra={'resource_handoff': True})]
        formation = _formation(4)
        message = _message(tasks)
        scene = parse_message(message, formation)
        planner = InteropPlanner(scene, data=to_v2_dict(scene, message, formation))
        self.assertFalse(planner.reserve_unplanned(['NEXT']))
        planner.wave_book.note_pids(0, 'FIRST', [pid_of(1)])
        self.assertEqual(planner.reserve_unplanned(['NEXT']), {pid_of(1)})

    def test_handoff_prefers_released_members_over_nearby_unused_units(self):
        from interop.scheduler import Planner
        tasks = [_task('NEXT', (100, 0), slots=2, window_end=200)]
        formation = _formation(4)
        for no, point in enumerate(((0, 0), (0, 10), (99, 0), (99, 10))):
            unit = formation['formation']['units'][no]
            unit['position'] = dict(x=point[0], y=point[1])
        formation['meta']['handoff_units_by_task'] = {'NEXT': ['U1', 'U2']}
        scene = parse_message(_message(tasks), formation)
        plan = Planner(scene).plan()
        self.assertEqual({a.unit_id for a in plan.assignments}, {'U1', 'U2'})
        solver = Planner(scene)
        solver.states['U1'].free_s = 100
        self.assertEqual(solver._handoff_units('NEXT'), {'U2'})
        scene.platforms[0].status = 'OFFLINE'
        fallback = Planner(scene).plan()
        self.assertEqual(len(fallback.assignments), 2)
        self.assertIn('U2', {a.unit_id for a in fallback.assignments})
        self.assertNotIn('U1', {a.unit_id for a in fallback.assignments})

    def test_handoff_policy_produces_actual_cross_area_dispatches(self):
        tasks = [_task('FIRST', (10, 0), slots=2, window_end=200),
                 _task('NEXT', (100, 0), slots=2, depends_on=['FIRST'],
                       extra={'resource_handoff': True}, window_end=200)]
        formation = _formation(4)
        for unit, point in zip(formation['formation']['units'],
                               ((0, 0), (0, 10), (99, 0), (99, 10))):
            unit['position'] = dict(x=point[0], y=point[1])
        report, audit, *_ = _run(tasks, formation=formation, max_ticks=180)
        dispatched = {row['job_id']: set(row['pids']) for row in audit
                      if row['kind'] == 'job_dispatched'}
        self.assertEqual(dispatched['FIRST'], dispatched['NEXT'])
        self.assertEqual(report['done'], 2)
        self.assertEqual(len(report['wave_transfers']), 1)
        self.assertTrue(all(row['route_length_m'] > 0
                            for row in report['wave_transfers'][0]['routes']))

    def five_area_tasks(self, extra=None, window_end=120):
        first = [_task("A1", (10, 0), extra=extra, window_end=window_end),
                 _task("A2", (20, 0), extra=extra, window_end=window_end),
                 _task("A3", (30, 0), extra=extra, window_end=window_end)]
        deps = [task["task_id"] for task in first]
        second = [
            _task("B1", (10, 30), slots=2, depends_on=deps,
                  window_end=window_end),
            _task("B2", (30, 30), slots=2, depends_on=deps,
                  window_end=window_end),
        ]
        return first + second

    def test_second_wave_starts_after_first_wave_terminal_and_reuses_platforms(self):
        report, audit, *_ = _run(self.five_area_tasks())
        self.assertEqual([wave["task_ids"] for wave in report["waves"]],
                         [["A1", "A2", "A3"], ["B1", "B2"]])
        dispatches = _dispatch_times(audit)
        first = {"A1", "A2", "A3"}
        second = {"B1", "B2"}
        self.assertTrue(first <= set(dispatches))
        self.assertTrue(second <= set(dispatches))
        # First wave advances in parallel: all three areas start before any
        # first-wave terminal event, rather than one after another.
        self.assertLess(max(dispatches["A1"] + dispatches["A2"] + dispatches["A3"]),
                        min(_terminal_times(audit, first)))
        # Second wave is released only after every first-wave task is terminal,
        # and its dispatch is strictly later than that terminal timestamp.
        first_terminal = max(_terminal_times(audit, first))
        self.assertGreater(min(min(dispatches[job]) for job in second),
                           first_terminal)
        wave1 = report["waves"][1]
        self.assertGreaterEqual(wave1["release_s"], first_terminal)
        self.assertEqual([area["task_id"] for area in wave1["areas"]],
                         ["B1", "B2"])
        self.assertEqual([area["task_id"] for area in
                          report["waves"][0]["areas"]],
                         ["A1", "A2", "A3"])
        self.assertIn("release_s", wave1)
        # Freed first-wave platforms really appear in second-wave assignments.
        first_pids = {pid for row in audit
                      if row.get("kind") == "job_dispatched"
                      and row.get("job_id") in first
                      for pid in row.get("pids", [])}
        second_pids = {pid for row in audit
                       if row.get("kind") == "job_dispatched"
                       and row.get("job_id") in second
                       for pid in row.get("pids", [])}
        self.assertTrue(first_pids & second_pids)
        self.assertTrue(set(wave1["transferred_pids"]) & second_pids)
        self.assertTrue(report["wave_transfers"])
        self.assertTrue(all(row["routes"] for row in report["wave_transfers"]))

    def test_long_cross_area_transfer_uses_formation_plan(self):
        first = [_task("A1", (10, 0)), _task("A2", (20, 0)),
                 _task("A3", (30, 0))]
        deps = [task["task_id"] for task in first]
        second = [
            _task("B1", (10, 100), slots=2, depends_on=deps,
                  window_end=180),
            _task("B2", (30, 100), slots=2, depends_on=deps,
                  window_end=180),
        ]
        report, audit, *_ = _run(first + second, max_ticks=140)
        self.assertTrue(any(row.get("mode") == "formation"
                            and row.get("formation", {}).get("shape")
                            for row in report["wave_transfers"]))

    def test_no_dependency_scenario_matches_legacy_dispatch(self):
        tasks = [_task("T%d" % index, (index * 5, 0))
                 for index in range(1, 4)]
        report, audit, data, message, formation = _run(tasks)
        legacy_data = deepcopy(data)
        legacy_scenario = parse_message(message, formation)
        legacy_planner = InteropPlanner(legacy_scenario, data=legacy_data)
        legacy_planner.wave_book = None
        legacy_report, legacy_audit = simulate(
            legacy_data, mode="normal", motion="teleport", max_ticks=100,
            planner=legacy_planner, K=1, max_attempts=2)
        self.assertEqual(
            [(job["job_id"], job["status"]) for job in report["jobs"]],
            [(job["job_id"], job["status"]) for job in legacy_report["jobs"]])
        self.assertEqual(_dispatch_times(audit), _dispatch_times(legacy_audit))
        self.assertEqual(len(report["waves"]), 1)
        self.assertEqual(report["waves"][0]["release_s"], 0.0)

    def test_failure_blocks_next_wave_by_default(self):
        tasks = self.five_area_tasks(window_end=60)
        report, audit, *_ = _run(
            tasks, max_attempts=1, max_ticks=100,
            timeline=[dict(t=2, event="job_fail", job_id="A2")])
        self.assertFalse(any(row.get("kind") == "job_dispatched"
                             and row.get("job_id") in ("B1", "B2")
                             for row in audit))
        self.assertTrue(any(row.get("kind") == "wave_gate_expired"
                            for row in audit))
        self.assertTrue(any(row.get("kind") == "job_failed"
                            and row.get("job_id") in ("B1", "B2")
                            and row.get("cause") == "wave_gate_blocked"
                            for row in audit))
        self.assertEqual(report["waves"][1]["state"], "expired")

    def test_failure_can_degrade_release_after_all_terminal(self):
        tasks = self.five_area_tasks(
            extra={"wave_on_failure": "degrade"}, window_end=60)
        report, audit, *_ = _run(
            tasks, max_attempts=1, max_ticks=100,
            timeline=[dict(t=2, event="job_fail", job_id="A2")])
        dispatches = _dispatch_times(audit)
        first_terminal = max(_terminal_times(audit, {"A1", "A2", "A3"}))
        self.assertGreater(min(min(dispatches[job]) for job in ("B1", "B2")),
                           first_terminal)
        wave1 = report["waves"][1]
        self.assertTrue(wave1["degraded"])
        self.assertTrue(any(row.get("kind") == "wave_gate_passed"
                            and row.get("wave") == 1
                            and row.get("degraded") is True
                            for row in audit))
        self.assertTrue(all(job["status"] == "succeeded"
                            for job in report["jobs"]
                            if job["job_id"] in ("B1", "B2")))

    def test_failure_can_wait_for_existing_retry_path(self):
        tasks = self.five_area_tasks(
            extra={"wave_on_failure": "retry"})
        report, audit, *_ = _run(
            tasks, max_attempts=2, max_ticks=100,
            timeline=[dict(t=2, event="job_fail", job_id="A2")])
        a2 = next(job for job in report["jobs"] if job["job_id"] == "A2")
        self.assertEqual(a2["status"], "succeeded")
        self.assertGreaterEqual(a2["attempts"], 2)
        self.assertTrue(any(row.get("kind") == "wave_gate_retry_wait"
                            for row in audit))
        dispatches = _dispatch_times(audit)
        self.assertGreater(min(min(dispatches[job]) for job in ("B1", "B2")),
                           max(_terminal_times(audit, {"A1", "A2", "A3"})))

    def test_ratio_gate_releases_after_partial_success(self):
        tasks = self.five_area_tasks(
            extra={"advance_gate": "ratio:0.5"}, window_end=60)
        report, audit, *_ = _run(
            tasks, max_attempts=1, max_ticks=100,
            timeline=[dict(t=2, event="job_fail", job_id="A2")])
        self.assertTrue(any(row.get("kind") == "job_dispatched"
                            and row.get("job_id") in ("B1", "B2")
                            for row in audit))
        self.assertEqual(report["waves"][1]["gate"]["kind"], "ratio")
        self.assertTrue(report["waves"][1]["degraded"])

    def test_key_task_gate_releases_when_named_seats_succeed(self):
        tasks = self.five_area_tasks(
            extra={"advance_gate": {
                "kind": "key", "tasks": ["A1", "A3"]}},
            window_end=60)
        report, audit, *_ = _run(
            tasks, max_attempts=1, max_ticks=100,
            timeline=[dict(t=2, event="job_fail", job_id="A2")])
        self.assertTrue(any(row.get("kind") == "job_dispatched"
                            and row.get("job_id") in ("B1", "B2")
                            for row in audit))
        self.assertEqual(report["waves"][1]["gate"]["kind"], "key")


if __name__ == "__main__":
    unittest.main()
