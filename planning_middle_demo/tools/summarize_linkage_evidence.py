"""Summarize actual-motion evidence for a tactical linkage workbench run.

The benchmark trace contains execution events while ``motion_commands.json``
contains the commanded poses at controller resolution.  This script keeps the
two sources separate: success events describe task state, and pose-derived
metrics verify that formations, separations and returns happened in motion.
"""

from __future__ import annotations

import argparse
import bisect
import hashlib
import json
import math
import sys
from collections import Counter
from pathlib import Path
from typing import Any, Iterable


DEMO_ROOT = Path(__file__).resolve().parents[1]
if str(DEMO_ROOT) not in sys.path:
    sys.path.insert(0, str(DEMO_ROOT))


EVIDENCE_KINDS = {
    "control_established",
    "cycle_completed",
    "cross_area_trigger",
    "relay_handoff",
    "area_state_shared",
    "rendezvous_started",
    "rendezvous_advanced",
    "rendezvous_established",
    "formation_assembly_started",
    "formation_assembled",
    "formation_started",
    "formation_released",
    "target_designated",
    "all_staged",
    "assault_started",
    "all_in_position",
    "effect_achieved",
    "containment_result",
    "sensor_radius_resolved",
    "traffic_wait_timeout",
    "return_passage_yield_started",
}


def load_json(path: Path) -> Any:
    return json.loads(path.read_text(encoding="utf-8-sig"))


def sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def parse_trace(path: Path) -> tuple[list[dict[str, Any]], list[dict[str, Any]], list[int]]:
    events: list[dict[str, Any]] = []
    dispatches: list[dict[str, Any]] = []
    timeout_lines: list[int] = []
    with path.open(encoding="utf-8") as stream:
        for line_number, line in enumerate(stream, 1):
            if "quad_separation_wait_timeout" in line:
                timeout_lines.append(line_number)
            row = json.loads(line)
            if row.get("kind") == "job_dispatched":
                dispatches.append(
                    {
                        "sim_s": row.get("sim_s"),
                        "job_id": row.get("job_id"),
                        "attempt": row.get("attempt"),
                        "pids": row.get("pids") or [],
                    }
                )
            event = row.get("event")
            if isinstance(event, dict) and event.get("kind") in EVIDENCE_KINDS:
                events.append(
                    {
                        "sim_s": row.get("sim_s"),
                        "trace_kind": row.get("kind"),
                        **event,
                    }
                )
    return events, dispatches, timeout_lines


def command_positions(
    motion: dict[str, Any],
    report: dict[str, Any],
    step_s: float = 0.1,
) -> tuple[dict[str, list[dict[str, Any]]], dict[str, dict[str, Any]]]:
    """Return one pose per platform and whole-second sample."""
    metadata = {int(item["robot_no"]): item for item in report.get("platforms", [])}
    by_robot: dict[int, list[tuple[float, list[float]]]] = {}
    for command in motion.get("commands", []):
        at_s = float(command["at_s"]) + float(command.get("duration_s") or 0.0)
        by_robot.setdefault(int(command["robot_id"]), []).append(
            (at_s, command["end_pose"])
        )

    tracks: dict[str, list[dict[str, Any]]] = {}
    platform_meta: dict[str, dict[str, Any]] = {}
    for robot_id, records in by_robot.items():
        meta = metadata.get(robot_id)
        if meta is None:
            continue
        pid = meta["pid"]
        platform_meta[pid] = meta
        records.sort(key=lambda item: item[0])
        times = [item[0] for item in records]
        first = records[0][0]
        last = records[-1][0]
        samples: list[dict[str, Any]] = []
        whole = math.ceil(first / step_s) * step_s
        while whole <= last + 1e-9:
            index = bisect.bisect_right(times, whole) - 1
            if index >= 0:
                samples.append(
                    {
                        "t": round(whole, 3),
                        "pos": [float(value) for value in records[index][1][:3]],
                    }
                )
            whole += step_s
        tracks[pid] = samples
    return tracks, platform_meta


def closest_sample(
    samples: Iterable[dict[str, Any]],
    target_s: float,
) -> dict[str, Any] | None:
    answer = None
    for sample in samples:
        if float(sample["t"]) > target_s + 1e-9:
            break
        answer = sample
    return answer


def pair_metrics(
    tracks: dict[str, list[dict[str, Any]]],
    pids: list[str],
    *,
    min_t_s: float | None = None,
    max_t_s: float | None = None,
    sample_step_s: float = 0.1,
    platform_kinds: dict[str, str] | None = None,
) -> dict[str, Any]:
    rows: dict[str, dict[float, list[float]]] = {
        pid: {float(row["t"]): row["pos"] for row in tracks.get(pid, [])}
        for pid in pids
    }
    minimum_horizontal = None
    minimum_3d = None
    minimum_record = None
    samples_below_12 = 0
    pairs_below_12: Counter[tuple[str, str]] = Counter()
    pair_rows: dict[tuple[str, str], dict[str, Any]] = {}
    for first_index, first in enumerate(pids):
        for second in pids[first_index + 1 :]:
            common = sorted(set(rows[first]) & set(rows[second]))
            for time_s in common:
                if min_t_s is not None and time_s < min_t_s:
                    continue
                if max_t_s is not None and time_s > max_t_s:
                    continue
                p1, p2 = rows[first][time_s], rows[second][time_s]
                horizontal = math.hypot(p1[0] - p2[0], p1[1] - p2[1])
                distance_3d = math.dist(p1, p2)
                pair = pair_rows.setdefault(
                    (first, second),
                    {
                        "first": first,
                        "second": second,
                        "min_horizontal_m": horizontal,
                        "min_3d_m": distance_3d,
                        "at_s": time_s,
                    },
                )
                if horizontal < pair["min_horizontal_m"]:
                    pair.update(
                        min_horizontal_m=horizontal,
                        min_3d_m=distance_3d,
                        at_s=time_s,
                    )
                if minimum_horizontal is None or horizontal < minimum_horizontal:
                    minimum_horizontal = horizontal
                    minimum_3d = distance_3d
                    minimum_record = {
                        "first": first,
                        "second": second,
                        "t": time_s,
                        "first_pos": p1,
                        "second_pos": p2,
                    }
                elif distance_3d < (minimum_3d or float("inf")):
                    minimum_3d = distance_3d
                if horizontal < 12.0 - 1e-9:
                    samples_below_12 += 1
                    pairs_below_12[(first, second)] += 1
    pair_details = []
    if platform_kinds:
        from motion_contract import envelope

        for pair, row in sorted(pair_rows.items()):
            first_kind = platform_kinds.get(pair[0])
            second_kind = platform_kinds.get(pair[1])
            if not first_kind or not second_kind:
                continue
            required_m = (
                float(envelope(first_kind)["footprint_radius_m"])
                + float(envelope(second_kind)["footprint_radius_m"])
            )
            pair_details.append(
                {
                    **row,
                    "first_kind": first_kind,
                    "second_kind": second_kind,
                    "required_distance_m": round(required_m, 3),
                    "clearance_margin_m": round(
                        float(row["min_horizontal_m"]) - required_m, 3
                    ),
                }
            )
    return {
        "pids": pids,
        "sample_step_s": sample_step_s,
        "min_horizontal_m": round(minimum_horizontal, 3)
        if minimum_horizontal is not None
        else None,
        "min_3d_m": round(minimum_3d, 3) if minimum_3d is not None else None,
        "minimum_record": minimum_record,
        "samples_below_12_m": samples_below_12,
        "pairs_below_12_m": [
            {"pids": list(pair), "samples": count}
            for pair, count in sorted(pairs_below_12.items())
        ],
        "pair_details": pair_details,
    }


def orientation(a: list[float], b: list[float], c: list[float]) -> float:
    return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])


def segments_intersect(
    a: list[float],
    b: list[float],
    c: list[float],
    d: list[float],
) -> bool:
    """Return whether two closed planar segments cross or touch."""
    o1, o2 = orientation(a, b, c), orientation(a, b, d)
    o3, o4 = orientation(c, d, a), orientation(c, d, b)
    epsilon = 1e-9

    def between(x: float, y: float, z: float) -> bool:
        return min(x, z) - epsilon <= y <= max(x, z) + epsilon

    if o1 * o2 < -epsilon and o3 * o4 < -epsilon:
        return True
    if abs(o1) <= epsilon and between(a[0], c[0], b[0]) and between(a[1], c[1], b[1]):
        return True
    if abs(o2) <= epsilon and between(a[0], d[0], b[0]) and between(a[1], d[1], b[1]):
        return True
    if abs(o3) <= epsilon and between(c[0], a[0], d[0]) and between(c[1], a[1], d[1]):
        return True
    if abs(o4) <= epsilon and between(c[0], b[0], d[0]) and between(c[1], b[1], d[1]):
        return True
    return False


def simultaneous_crossings(
    first_track: list[dict[str, Any]],
    second_track: list[dict[str, Any]],
    after_s: float = 60.0,
) -> list[dict[str, Any]]:
    first = {float(row["t"]): row["pos"] for row in first_track}
    second = {float(row["t"]): row["pos"] for row in second_track}
    times = sorted(set(first) & set(second))
    crossings: list[dict[str, Any]] = []
    for left, right in zip(times, times[1:]):
        if left < after_s:
            continue
        if segments_intersect(
            first[left][:2],
            first[right][:2],
            second[left][:2],
            second[right][:2],
        ):
            crossings.append({"start_s": left, "end_s": right})
    return crossings


def summarize(run: Path) -> dict[str, Any]:
    report = load_json(run / "report.json")
    metrics_path = run / "metrics.json"
    metrics = (
        load_json(metrics_path)
        if metrics_path.is_file()
        else {
            "wall_s": None,
            "end": report.get("simulated_until_s"),
        }
    )
    events, dispatches, timeout_lines = parse_trace(run / "trace.jsonl")
    motion = load_json(run / "motion_commands.json")
    tracks, platform_meta = command_positions(motion, report)

    by_kind: dict[str, list[dict[str, Any]]] = {}
    for event in events:
        by_kind.setdefault(event["kind"], []).append(event)

    quav_pids = sorted(pid for pid in tracks if platform_meta[pid].get("kind") == "QUAV")
    plane_pids = sorted(pid for pid in tracks if platform_meta[pid].get("kind") == "PLANE")
    rendezvous = [
        event
        for event in by_kind.get("formation_assembled", [])
        if str(event.get("formation_id") or "").endswith(":rendezvous")
    ]
    rendezvous_events = [
        event
        for kind in (
            "rendezvous_started",
            "rendezvous_established",
        )
        for event in by_kind.get(kind, [])
        if (event.get("job_id") == "BENCH-ASL")
    ]
    designation = [
        event for event in by_kind.get("target_designated", [])
        if event.get("job_id") == "BENCH-ASL"
    ]

    formation = rendezvous[-1] if rendezvous else {}
    designated_positions = {}
    if designation:
        designation_s = float(designation[-1]["sim_s"])
        for pid in formation.get("ground_pids", []) or formation.get("required_members", []):
            sample = closest_sample(tracks.get(pid, []), designation_s)
            initial = platform_meta.get(pid, {}).get("home") or motion_initial_pose(
                motion, pid, platform_meta
            )
            if sample and initial:
                designated_positions[pid] = {
                    "pose": sample["pos"],
                    "displacement_from_start_m": round(
                        math.hypot(
                            sample["pos"][0] - float(initial[0]),
                            sample["pos"][1] - float(initial[1]),
                        ),
                        3,
                    ),
                }

    returns = {}
    for pid, meta in platform_meta.items():
        status = (report.get("returns") or {}).get(pid, {}).get("status")
        if status in ("returned", "recovered"):
            sample = closest_sample(tracks.get(pid, []), float(metrics.get("end") or 1e12))
            home = meta.get("home")
            returns[pid] = {
                "kind": meta.get("kind"),
                "status": status,
                "home": home,
                "final_pose": sample["pos"] if sample else None,
                "final_home_distance_m": round(
                    math.hypot(
                        sample["pos"][0] - float(home[0]),
                        sample["pos"][1] - float(home[1]),
                    ),
                    3,
                )
                if sample and home
                else None,
            }

    containment = by_kind.get("containment_result", [])
    containment_last = containment[-1] if containment else {}
    containment_metrics = containment_last.get("metrics") or {}
    cross_links = report.get("cross_area_links") or []
    transfer_evidence = []
    for transfer in report.get("wave_transfers") or []:
        enriched = dict(transfer)
        enriched_routes = []
        for route in transfer.get("routes") or []:
            row = dict(route)
            pid = row.get("pid")
            seat = (formation.get("seats") or {}).get(pid)
            destination = seat or row.get("route_end")
            departure_s = row.get("departure_s")
            if destination and departure_s is not None:
                samples = [
                    sample for sample in tracks.get(pid, [])
                    if float(sample["t"]) >= float(departure_s)
                ]
                arrivals = [
                    {
                        "t": float(sample["t"]),
                        "distance_m": math.hypot(
                            float(sample["pos"][0]) - float(destination[0]),
                            float(sample["pos"][1]) - float(destination[1]),
                        ),
                        "pos": sample["pos"],
                    }
                    for sample in samples
                ]
                within_one = next(
                    (item for item in arrivals if item["distance_m"] <= 1.0),
                    None,
                )
                row["destination_basis"] = "formation_seat" if seat else "route_end"
                row["actual_arrival_s"] = (
                    within_one["t"] if within_one is not None else None
                )
                row["actual_arrival_pos"] = (
                    within_one["pos"] if within_one is not None else None
                )
                row["actual_travel_s"] = (
                    round(within_one["t"] - float(departure_s), 3)
                    if within_one is not None else None
                )
                row["min_destination_distance_m"] = (
                    round(min(item["distance_m"] for item in arrivals), 3)
                    if arrivals else None
                )
            enriched_routes.append(row)
        enriched["routes"] = enriched_routes
        formation_runs = []
        formation_ids = (
            list(transfer.get("formation_ids") or [])
            if transfer.get("mode") == "formation"
            else []
        )
        if (transfer.get("mode") == "formation"
                and not formation_ids and transfer.get("formation_id")):
            formation_ids = [transfer["formation_id"]]
        for formation_id in formation_ids:
            started = next(
                (
                    event
                    for event in events
                    if event.get("kind") == "formation_started"
                    and event.get("formation_id") == formation_id
                    and event.get("job_id") == transfer.get("job_id")
                ),
                None,
            )
            released = [
                event
                for event in events
                if event.get("kind") == "formation_released"
                and event.get("formation_id") == formation_id
                and event.get("job_id") == transfer.get("job_id")
            ]
            assembly = next(
                (
                    event
                    for event in events
                    if event.get("kind") == "formation_assembly_started"
                    and event.get("formation_id") == formation_id
                    and event.get("job_id") == transfer.get("job_id")
                ),
                None,
            )
            members = list((started or {}).get("members") or [])
            start_s = (
                float(started["sim_s"])
                if started and started.get("sim_s") is not None
                else None
            )
            end_s = (
                max(float(event["sim_s"]) for event in released)
                if released and start_s is not None
                else start_s
            )
            spacing = (
                pair_metrics(
                    tracks,
                    members,
                    min_t_s=start_s,
                    max_t_s=end_s,
                    platform_kinds={
                        pid: platform_meta[pid]["kind"]
                        for pid in members
                        if pid in platform_meta
                    },
                )
                if start_s is not None and len(members) >= 2
                else {}
            )
            if spacing:
                spacing = dict(spacing)
                spacing.pop("samples_below_12_m", None)
                spacing.pop("pairs_below_12_m", None)
                spacing["contract"] = "pairwise_platform_envelope"
                spacing["violations"] = [
                    row
                    for row in spacing.get("pair_details", [])
                    if float(row.get("clearance_margin_m", 0.0)) < -1e-9
                ]
            formation_runs.append(
                {
                    "formation_id": formation_id,
                    "members": members,
                    "started_s": start_s,
                    "last_release_s": end_s,
                    "event_source": (
                        (started or {}).get("source")
                        or (assembly or {}).get("source")
                    ),
                    "spacing": spacing,
                }
            )
        enriched["formation_runs"] = formation_runs
        transfer_evidence.append(enriched)
    transfer_formation_events = [
        event for event in events
        if str(event.get("kind", "")).startswith("formation_")
        and (
            event.get("source") == "wave_transfer"
            or event.get("stage") == "outbound"
            and str(event.get("formation_id", "")).startswith("W")
        )
    ]
    patrol_dispatches = [
        row for row in dispatches if row.get("job_id") == "BENCH-PTL"
    ]
    patrol_cycles = [
        event
        for event in by_kind.get("cycle_completed", [])
        if event.get("job_id") == "BENCH-PTL"
    ]
    asl_dispatches = [
        row for row in dispatches if row.get("job_id") == "BENCH-ASL"
    ]
    sec_control = [
        event
        for event in by_kind.get("control_established", [])
        if event.get("job_id") == "BENCH-SEC"
    ]
    cross_triggers = [
        event
        for event in by_kind.get("cross_area_trigger", [])
        if event.get("from_job_id") == "BENCH-SEC"
        and event.get("to_job_id") == "BENCH-ASL"
    ]
    shared_events = [
        event
        for event in by_kind.get("area_state_shared", [])
        if event.get("source_job_id") == "BENCH-SEC"
        and event.get("job_id") == "BENCH-ASL"
    ]
    dispatched_pairs = {
        (row["job_id"], pid)
        for row in dispatches
        for pid in row.get("pids", [])
    }
    sensor_events = by_kind.get("sensor_radius_resolved", [])
    resolved_pairs = {
        (event.get("job_id"), pid)
        for event in sensor_events
        for pid in (event.get("radii") or {})
    }

    planes = pair_metrics(
        tracks,
        plane_pids,
        min_t_s=60.0,
    )
    planes["simultaneous_crossings_after_60s"] = (
        simultaneous_crossings(tracks[plane_pids[0]], tracks[plane_pids[1]])
        if len(plane_pids) == 2
        else []
    )

    task_space = report.get("task_space_audit") or {}
    task_audits = []
    for task in task_space.get("tasks", []):
        task_audits.append(
            {
                "task_id": task.get("task_id"),
                "task_type": task.get("task_type"),
                "status": task.get("status"),
                "span_m": task.get("span_m"),
                "required_span_m": task.get("required_span_m"),
                "sensor_span_m": task.get("sensor_span_m"),
                "connectivity_status": (task.get("connectivity") or {}).get("status"),
                "warnings": task.get("warnings") or [],
            }
        )

    summary = {
        "run": str(run),
        "input_sha256": {
            name: sha256(run / name)
            for name in ("request.json", "input_message.json", "input_formation.json")
            if (run / name).exists()
        },
        "wall_s": metrics.get("wall_s"),
        "simulated_until_s": report.get("simulated_until_s"),
        "all_succeeded": report.get("all_succeeded"),
        "done": report.get("done"),
        "return_complete": report.get("return_complete"),
        "jobs": [
            {
                "job_id": job.get("job_id"),
                "status": job.get("status"),
                "attempts": job.get("attempts"),
                "failure_reason": job.get("failure_reason"),
            }
            for job in report.get("jobs", [])
        ],
        "patrol_dispatches": patrol_dispatches,
        "patrol_cycles": patrol_cycles,
        "quad_separation_wait_timeout_trace_lines": timeout_lines,
        "cross_area": {
            "source_control_established_s": sec_control[-1]["sim_s"] if sec_control else None,
            "trigger": cross_triggers[-1] if cross_triggers else None,
            "shared_state": shared_events[-1] if shared_events else None,
            "target_dispatches": asl_dispatches,
            "report_links": cross_links,
            "report_policy": (report.get("area_coordination") or {}).get("policy"),
            "wave_transfers": transfer_evidence,
            "transfer_formation_events": transfer_formation_events,
        },
        "sensor_consistency": {
            "dispatch_pairs": len(dispatched_pairs),
            "resolved_pairs": len(resolved_pairs),
            "missing_pairs": [
                {"job_id": job_id, "pid": pid}
                for job_id, pid in sorted(dispatched_pairs - resolved_pairs)
            ],
            "resolution_events": sensor_events,
        },
        "dynamic_rendezvous": {
            "events": rendezvous_events,
            "formation_event": formation,
            "target_designated_event": designation[-1] if designation else None,
            "ground_positions_at_designation": designated_positions,
            "event_order": [
                {
                    "kind": event["kind"],
                    "sim_s": event.get("sim_s"),
                }
                for event in events
                if event.get("job_id") == "BENCH-ASL"
                and event["kind"]
                in {
                    "rendezvous_started",
                    "target_designated",
                    "rendezvous_established",
                    "formation_assembled",
                    "formation_started",
                    "all_staged",
                    "assault_started",
                    "formation_released",
                    "all_in_position",
                    "effect_achieved",
                }
            ],
        },
        "containment": {
            "verdict": containment_last.get("verdict"),
            "unauthorized_entries": containment_metrics.get("unauthorized_entries"),
            "leak_rate": containment_metrics.get("leak_rate"),
            "intercepted": containment_metrics.get("intercepted"),
            "intercept_attempts": containment_metrics.get("intercept_attempts"),
            "control_established_at_s": containment_metrics.get("control_established_at_s"),
            "control_released_at_s": containment_metrics.get("control_released_at_s"),
            "targets": containment_last.get("targets") or [],
        },
        "task_space": {
            "point_tasks_unchanged": task_space.get("point_tasks_unchanged"),
            "overall_status": task_space.get("status"),
            "tasks": task_audits,
        },
        "actual_motion": {
            "motion_commands": len(motion.get("commands", [])),
            "discontinuities": len(motion.get("discontinuities") or []),
            "quav_pair": pair_metrics(tracks, quav_pids),
            "plane_pair_after_60s": planes,
            "returns": returns,
            "focused_returns": {
                pid: returns.get(pid) for pid in ("rover_46", "rover_50")
            },
        },
        "event_kind_counts": dict(
            sorted(Counter(event["kind"] for event in events).items())
        ),
    }
    return summary


def motion_initial_pose(
    motion: dict[str, Any],
    pid: str,
    platform_meta: dict[str, dict[str, Any]],
) -> list[float] | None:
    robot_no = platform_meta[pid]["robot_no"]
    for platform in motion.get("platforms", []):
        if int(platform["robot_id"]) == int(robot_no):
            return platform.get("initial_pose")
    return None


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--run", required=True, help="Completed benchmark run")
    parser.add_argument(
        "--out",
        help="Output JSON path; defaults to RUN/evidence_summary.json",
    )
    args = parser.parse_args()
    run = Path(args.run).resolve()
    output = Path(args.out).resolve() if args.out else run / "evidence_summary.json"
    summary = summarize(run)
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(
        json.dumps(summary, ensure_ascii=False, indent=2),
        encoding="utf-8",
    )
    print(
        json.dumps(
            {
                "summary": str(output),
                "all_succeeded": summary["all_succeeded"],
                "done": summary["done"],
                "return_complete": summary["return_complete"],
                "patrol_dispatches": summary["patrol_dispatches"],
                "patrol_cycles": summary["patrol_cycles"],
                "quad_wait_timeout_lines": summary[
                    "quad_separation_wait_timeout_trace_lines"
                ],
                "cross_area": summary["cross_area"],
                "rendezvous_formation": summary["dynamic_rendezvous"][
                    "formation_event"
                ],
                "containment": summary["containment"],
                "sensor_consistency": summary["sensor_consistency"],
                "quav_pair": summary["actual_motion"]["quav_pair"],
                "plane_pair": summary["actual_motion"]["plane_pair_after_60s"],
                "focused_returns": summary["actual_motion"]["focused_returns"],
            },
            ensure_ascii=False,
            indent=2,
        )
    )


if __name__ == "__main__":
    main()
