"""Execution regressions for dynamic assault ingress and area-event linkage."""
import math
from copy import deepcopy
from types import SimpleNamespace

from behavior_runtime import BehaviorRunner
from behaviors import AssaultBehavior
from city_nav import NavMap
from contracts_v2 import check_scenario_v2
from interop.benchmark_scenarios import build_suite
from interop.message import parse_message
from interop.runtime import InteropPlanner, to_v2_dict
from run_demo_v2 import simulate
from tests.test_wave_coordination import _formation, _message, _task


def _legacy_five_area_planner():
    bundle = build_suite()["interop_bench_multitask"]
    message = deepcopy(bundle.message)
    for task in message["tasks"]:
        task.pop("depends_on", None)
        task["params"].pop("after_event", None)
        task["params"].pop("advance_gate", None)
    formation = deepcopy(bundle.formation)
    scene = parse_message(message, formation)
    data = to_v2_dict(scene, message, formation)
    planner = InteropPlanner(scene, data=data)
    return scene, data, planner


def test_ground_ingress_advances_with_air_scout_before_designation():
    """Ground motion must begin before the scout has reached its observation."""
    nav = NavMap((-400, -200, 400, 200), [])
    scout = "scout"
    grounds = ["tank-1", "tank-2"]
    behavior = AssaultBehavior(
        dict(job_id="ASL-DYNAMIC", type="assault", pos=[100, 0]),
        nav, [scout] + grounds,
        dict(
            scout_pid=scout, air_altitude={scout: 30},
            staging_center=[-20, 0], staging_radius=10,
            objective_radius=10, observe_radius=25, observe_angle=0,
            effect_kind="damage", required_level=1,
            damage_per_hit=1, rounds_per_salvo=1,
            ammo_per_platform=2, fire_interval=1,
            assessment_delay=0, confirmation_deadline=20,
            execute_deadline=80, timeout_s=180,
            dynamic_rendezvous=True, dynamic_rendezvous_step_m=2,
        ))
    starts = {
        scout: (-200, 0, 0),
        grounds[0]: (-70, -8, 0),
        grounds[1]: (-70, 8, 0),
    }
    caps = {
        scout: dict(kind="QUAV", can_climb=True, start_z=30),
        grounds[0]: dict(kind="TANK", can_climb=False),
        grounds[1]: dict(kind="TANK", can_climb=False),
    }
    behavior.set_platform_caps(caps)
    behavior.speeds = {scout: 20, grounds[0]: 15, grounds[1]: 15}
    runner = BehaviorRunner(
        nav, behavior, starts,
        speeds=behavior.speeds, caps=caps)
    positions = []
    for _ in range(200):
        runner.step()
        positions.append({
            pid: (agent.x, agent.y)
            for pid, agent in runner.agents.items() if pid in grounds
        })
        if behavior.done:
            break

    assert behavior.done
    kinds = [event["kind"] for event in behavior.history]
    first_advance = kinds.index("rendezvous_advanced")
    designated = kinds.index("target_designated")
    established = kinds.index("rendezvous_established")
    assembled = kinds.index("formation_assembled")
    started_formation = kinds.index("formation_started")
    staged = kinds.index("all_staged")
    started = kinds.index("assault_started")
    released = kinds.index("formation_released")
    arrived = kinds.index("all_in_position")
    achieved = kinds.index("effect_achieved")
    assert (first_advance < designated < established < assembled
            < started_formation < staged < started < released < arrived)
    assert arrived < achieved

    designated_t = next(
        event["t"] for event in behavior.history
        if event["kind"] == "target_designated")
    at_designation = positions[int(round(designated_t))]
    assert all(at_designation[pid][0] > starts[pid][0] + 5.0
               for pid in grounds), (at_designation, starts)
    dynamic = behavior.metrics["dynamic_rendezvous"]
    assert dynamic["mode"] == "dynamic_ingress"
    assert dynamic["lead_m"] > 0
    assert dynamic["tracker_pid"] == scout
    formation = behavior.metrics["formation_evidence"]
    formation_event = next(
        event for event in behavior.history
        if event["kind"] == "formation_assembled")
    assert formation["basis"] == "actual_poses"
    assert formation["formation_id"] == "ASL-DYNAMIC:rendezvous"
    assert formation["members"] == [scout, grounds[0], grounds[1]]
    assert formation["required_members"] == grounds
    assert formation["support_posts_independent"]
    assert set(formation_event["actual_positions"]) == {
        scout, grounds[0], grounds[1]}
    assert formation["max_seat_error_m"] is not None
    assert formation_event["status"] == "assembled"
    assert formation_event["within_tolerance"]
    assert formation["ground_min_pair_distance_m"] > 12.0
    assert formation["separation_contract_m"] == 12.0
    release = next(
        event for event in behavior.history
        if event["kind"] == "formation_released")
    assert release["reason"] == "assault_started"
    assert release["formation_id"] == formation["formation_id"]
    assert not any(
        event["kind"] == "motion_constraint_failed"
        for event in runner.events)
    assert math.dist(at_designation[grounds[0]], at_designation[grounds[1]]) > 12


def test_cross_area_event_releases_target_only_after_source_state():
    source = _task("SOURCE", (10, 0), slots=1, window_end=80)
    target = _task(
        "TARGET", (30, 0), slots=1, window_end=100,
        extra={"after_event": {
            "task_id": "SOURCE", "kind": "control_established",
            "overall": "succeeded"}})
    message = _message([source, target])
    formation = _formation()
    scene = parse_message(message, formation)
    data = to_v2_dict(scene, message, formation)
    data["K"] = 1
    planner = InteropPlanner(scene, data=data)
    injected = {"done": False}

    def inject_source_event(core, _fleet, now):
        if now != 10 or injected["done"]:
            return
        injected["done"] = True
        planner.observe_behavior_event(
            core, dict(
                kind="behavior_event", sim_s=10,
                event=dict(
                    job_id="SOURCE", kind="control_established",
                    overall="succeeded", pid="U1", pos=[10, 0])))

    report, audit = simulate(
        data, mode="normal", motion="teleport", max_ticks=100,
        planner=planner, K=1, max_attempts=2,
        before_tick=inject_source_event)
    assert report["all_succeeded"]
    dispatches = [
        row["sim_s"] for row in audit
        if row.get("kind") == "job_dispatched"
        and row.get("job_id") == "TARGET"
    ]
    assert dispatches
    assert min(dispatches) >= 10
    assert not [
        row for row in audit
        if row.get("kind") == "job_dispatched"
        and row.get("job_id") == "TARGET" and row.get("sim_s") < 10
    ]
    triggers = [
        row["event"] for row in audit
        if row.get("kind") == "behavior_event"
        and (row.get("event") or {}).get("kind") == "cross_area_trigger"
    ]
    assert len(triggers) == 1
    assert triggers[0]["from_job_id"] == "SOURCE"
    assert triggers[0]["to_job_id"] == "TARGET"
    assert triggers[0]["source_event"] == "control_established"
    assert any(
        (row.get("event") or {}).get("kind") == "relay_handoff"
        and row["event"].get("job_id") == "TARGET"
        for row in audit if row.get("kind") == "behavior_event")
    link = next(
        row for row in report["cross_area_links"]
        if row["target_task_id"] == "TARGET")
    assert link["status"] == "activated"
    assert link["source_event_s"] == 10
    assert link["activated_s"] == 10
    assert report["task_space_audit"]["point_tasks_unchanged"] == 2


def test_legacy_five_area_bundle_derives_waves_without_breaking_job_contract():
    scene, data, planner = _legacy_five_area_planner()

    assert planner.coordination_policy["mode"] == "derived_execution_linkage"
    assert scene.meta["area_coordination"]["source_inference_not_wire_mutation"]
    assert planner.activation_rules == {
        "BENCH-PTL": {
            "task_id": "BENCH-RCN",
            "kind": "coverage_reached",
        },
        "BENCH-HLD": {
            "task_id": "BENCH-RCN",
            "kind": "coverage_reached",
        },
        "BENCH-ASL": {
            "task_id": "BENCH-SEC",
            "kind": "control_established",
        }
    }
    assert [wave.task_ids for wave in planner.wave_book.waves] == [
        ["BENCH-SEC", "BENCH-RCN"],
        ["BENCH-PTL", "BENCH-HLD", "BENCH-ASL"],
    ]
    check_scenario_v2(data)
    assert "depends_on" not in data["jobs"][-1]


def test_legacy_bundle_preserves_authored_wave_gate_and_does_not_infer_graph():
    bundle = build_suite()["interop_bench_multitask"]
    message = deepcopy(bundle.message)
    for task in message["tasks"]:
        task.pop("depends_on", None)
        task["params"].pop("after_event", None)
        task["params"].pop("advance_gate", None)
    patrol = next(task for task in message["tasks"]
                  if task["task_id"] == "BENCH-PTL")
    patrol["params"]["advance_gate"] = {
        "kind": "ratio",
        "ratio": 0.5,
        "on_failure": "degrade",
    }
    formation = deepcopy(bundle.formation)
    scene = parse_message(message, formation)
    data = to_v2_dict(scene, message, formation)
    planner = InteropPlanner(scene, data=data)

    assert planner.coordination_policy is None
    assert planner.activation_rules == {}
    assert next(task for task in scene.tasks
                if task.task_id == "BENCH-PTL").params["advance_gate"] == {
                    "kind": "ratio",
                    "ratio": 0.5,
                    "on_failure": "degrade",
                }


def test_legacy_five_area_control_event_shares_state_and_activates_target():
    _, _, planner = _legacy_five_area_planner()
    target_job = SimpleNamespace()
    coord = SimpleNamespace(
        jobs={"BENCH-ASL": target_job},
        audit=[],
        pending=[],
    )

    planner.observe_behavior_event(
        coord,
        {
            "kind": "behavior_event",
            "sim_s": 474,
            "event": {
                "job_id": "BENCH-SEC",
                "kind": "control_established",
                "pid": "rover_16",
                "pos": [760.0, 950.0],
            },
        },
    )

    trigger = next(
        row["event"] for row in coord.audit
        if row["kind"] == "behavior_event"
        and row["event"]["kind"] == "cross_area_trigger"
    )
    shared = next(
        row["event"] for row in coord.audit
        if row["kind"] == "behavior_event"
        and row["event"]["kind"] == "area_state_shared"
    )
    assert trigger["from_job_id"] == "BENCH-SEC"
    assert trigger["to_job_id"] == "BENCH-ASL"
    assert trigger["activated_s"] == 474
    assert shared["source_job_id"] == "BENCH-SEC"
    assert shared["shared_at_s"] == 474
    assert target_job._interop_shared_state == {
        key: value for key, value in shared.items()
        if key not in ("kind", "job_id")
    }
    report = planner.cross_area_report(coord)
    assert report["policy"]["mode"] == "derived_execution_linkage"
    assault_link = next(
        row for row in report["links"] if row["target_task_id"] == "BENCH-ASL")
    assert assault_link["provenance"] == "derived_runtime_policy"
    assert assault_link["shared_state"]["status"] == "consumed_by_target"
