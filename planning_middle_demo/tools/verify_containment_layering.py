# -*- coding: utf-8 -*-
"""Reproducible acceptance for layered containment posture.

The scenario mirrors the multitask failure: a 90 x 90 m containment box, a
north gate sentry that starts behind a parked boundary seat, one compliant
intruder released only after control, and an explicit 40 m air orbit that is
inside the 63.6 m area envelope.

Run from ``planning_middle_demo``:

    python tools/verify_containment_layering.py
"""
import json
import math
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from behavior_runtime import BehaviorRunner
from behaviors import ContainmentBehavior
from city_nav import NavMap


AREA = [[-45, -45], [45, -45], [45, 45], [-45, 45]]
ROLES = {
    "p1": "boundary:1/2",
    "p2": "boundary:2/2",
    "p3": "gate:NORTH",
    "p4": "gate:EAST",
    "p5": "intercept:standby",
    "p6": "reserve:standby",
    "p7": "air:watch",
}


def main(seconds=150):
    nav = NavMap((-220, -220, 220, 220), [], resolution=1)
    behavior = ContainmentBehavior(
        dict(job_id="VERIFY-SEC", pos=[0, 0]), nav, list(ROLES),
        dict(
            area=AREA,
            gates=[
                dict(gate_id="NORTH", point=[0, 45], width=18,
                     direction=[0, -1]),
                dict(gate_id="EAST", point=[45, 0], width=18,
                     direction=[-1, 0]),
            ],
            roles=ROLES,
            standoff_m=14.0,
            gate_standoff_m=6.0,
            sensor_radius_m=40.0,
            gate_patrol_enabled=True,
            mobile_standby_motion=True,
            patrol_enabled=False,
            target_start_mode="after_control",
            duration_s=float(seconds),
            max_steps=seconds + 30,
            air_altitude_m=60.0,
            air_orbit_radius_m=40.0,
            enforce_outer_layer=True,
            intruders=[
                dict(target_id="X2", start=[75, -15], goal=[0, 0],
                     speed_mps=2.0, t_start_s=5, authorized=False,
                     compliance=True),
            ],
        ))
    starts = {pid: (*behavior.posts[pid], 0.0) for pid in ROLES}
    # The north sentry starts well south of the box, behind the parked
    # boundary seat, so the run exercises gate coverage and sentry movement.
    starts["p3"] = (-2.0, -120.0, math.pi / 2.0)
    # Feed the same capabilities to decision and motion layers, as the real
    # fleet adapter does. Otherwise the decision layer cannot identify QUAV.
    behavior.set_platform_caps({"p7": dict(can_climb=True, kind="QUAV")})
    runner = BehaviorRunner(
        nav, behavior, starts,
        speeds={pid: (16.0 if pid == "p7" else 8.0) for pid in ROLES},
        caps={"p7": dict(can_climb=True, kind="QUAV")})
    for _ in range(int(seconds) + 1):
        if runner.step():
            break

    positions = {
        pid: [(row["agents"][pid][0], row["agents"][pid][1])
              for row in runner.samples]
        for pid in ROLES}
    travel = {
        pid: round(sum(math.dist(a, b)
                       for a, b in zip(points, points[1:])), 2)
        for pid, points in positions.items()}
    target = behavior.targets[0]
    kinds = [row["kind"] for row in behavior.history]
    envelope = behavior.area_envelope_radius_m
    outer_clearance = min(
        math.dist(sample["point"], behavior.air_orbit_center)
        for sample in behavior.outer_samples)
    # Configured sample geometry alone cannot prove airborne execution.
    steady = [row for row in runner.samples if row['t'] >= 60.0]
    actual_radii = [math.dist(row['agents']['p7'][:2], behavior.air_orbit_center)
                    for row in steady]
    payload = dict(
        control_established_at_s=behavior.control_established_at,
        gate_coverage=behavior.gate_coverage,
        target=dict(appeared=target.appeared, state=target.state,
                    warned_at_s=target.warned_t,
                    resolved_at_s=target.resolved_t),
        ground_travel_m=travel,
        outer_layer=dict(
            envelope_radius_m=round(envelope, 2),
            configured_radius_m=behavior.air_orbit_radius_configured_m,
            effective_radius_m=round(behavior.air_orbit_radius_m, 2),
            min_outer_clearance_m=round(outer_clearance, 2),
            outside_envelope=outer_clearance > envelope),
        actual_outer_layer=dict(
            measured_from_s=60.0,
            min_radius_m=round(min(actual_radii), 2),
            max_radius_m=round(max(actual_radii), 2),
            travel_m=travel['p7'],
            outside_envelope=min(actual_radii) > envelope),
        events=[kind for kind in kinds if kind in (
            "control_established", "gate_coverage_changed",
            "gate_sentry_rerouted", "target_appeared", "warning_issued",
            "target_withdraw_started", "warning_effective",
            "outer_patrol_radius_adjusted")],
    )
    print(json.dumps(payload, ensure_ascii=False, indent=2))
    return payload


if __name__ == "__main__":
    main()
