"""Execution regressions for dynamic assault ingress and area-event linkage."""
import math

from behavior_runtime import BehaviorRunner
from behaviors import AssaultBehavior
from city_nav import NavMap
from interop.message import parse_message
from interop.runtime import InteropPlanner, to_v2_dict
from run_demo_v2 import simulate
from tests.test_wave_coordination import _formation, _message, _task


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
