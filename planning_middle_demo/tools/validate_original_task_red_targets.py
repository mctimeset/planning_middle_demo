"""Run attack policies against the red targets authored by the five task templates."""
import argparse
from copy import deepcopy
from datetime import datetime
import hashlib
import json
from pathlib import Path
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))


PRESETS = (
    ("recon", "interop_recon", "crossroad_recon", "T-RCN"),
    ("patrol", "interop_patrol", "area_patrol", "T-PTL"),
    ("containment", "interop_containment", "area_containment", "T-SEC"),
    ("hold", "interop_hold", "key_point_hold", "T-HLD"),
    ("assault", "interop_asl", "asl_junction", "T-ASL"),
)

POLICY_WEAPONS = {
    "T-RCN": ["upper_missile"],
    "T-PTL": ["upper_missile"],
    "T-SEC": ["upper_missile", "missile"],
    "T-HLD": ["upper_missile", "missile"],
    "T-ASL": ["upper_missile", "missile"],
}

POLICY_ACTIONS = {
    "T-RCN": 3,
    "T-PTL": 4,
    "T-SEC": 8,
    "T-HLD": 8,
    "T-ASL": 12,
}

INTERESTING = {
    "attack_policy_started", "attack_policy_waiting",
    "attack_policy_stopped", "attack_policy_action",
    "attack_fired", "attack_resolved", "attack_rejected",
    "entity_destroyed", "building_damaged", "point_effect",
    "effect_achieved", "attack_policy_exhausted",
}


def _json(path):
    return json.loads(path.read_text(encoding="utf-8-sig"))


def _write(path, value):
    path.write_text(
        json.dumps(value, ensure_ascii=False, indent=2, default=str),
        encoding="utf-8")


def _source_message(stem):
    return _json(ROOT / "interop" / "scenarios" /
                 (stem + ".message.json"))


def _source_crew(message, stem):
    """Restore the platform mix authored by the original template."""
    original = _source_message(stem)["tasks"][0]
    mix = original.get("params", {}).get("platform_mix")
    if not isinstance(mix, dict):
        raise ValueError(stem + " 原模板没有 platform_mix")
    message = deepcopy(message)
    message["tasks"][0]["params"]["platform_mix"] = deepcopy(mix)
    return message


def _target_augmentation(task):
    """Return validation-only target types for targets missing the field."""
    task_type = task["task_type"]
    params = task["params"]
    rows = []
    if task_type == "T-RCN":
        target = params.get("tracking_target")
        if isinstance(target, dict):
            target["target_type"] = "UGV"
            rows.append(dict(
                target_id=target.get("target_id"), target_type="UGV",
                purpose="tracking"))
        relay = params.get("relay_target")
        if isinstance(relay, dict):
            relay["target_type"] = "UGV"
            rows.append(dict(
                target_id=relay.get("target_id"), target_type="UGV",
                purpose="relay"))
    elif task_type == "T-PTL":
        target = params.get("observation_target")
        if isinstance(target, dict):
            target["target_type"] = "UGV"
            rows.append(dict(
                target_id=target.get("target_id"), target_type="UGV",
                purpose="observation"))
    elif task_type == "T-SEC":
        for item in params.get("intruders") or []:
            if isinstance(item, dict):
                item["target_type"] = "UGV"
                rows.append(dict(
                    target_id=item.get("target_id"), target_type="UGV",
                    purpose="intruder"))
    elif task_type == "T-HLD":
        for index, event in enumerate(params.get("enemy_events") or []):
            if isinstance(event, dict):
                event["target_type"] = "UGV"
                rows.append(dict(
                    target_id=None, target_type="UGV",
                    purpose="enemy_event", event_index=index))
    elif task_type == "T-ASL":
        params["target_type"] = "building"
        rows.append(dict(
            target_id=params.get("target_id") or task.get("task_id"),
            target_type="building", purpose="assault"))
    else:
        raise ValueError("不支持的任务类型: " + task_type)
    return rows


def _policy(task_type, enabled):
    return dict(
        enabled=bool(enabled), auto=True, manual=False,
        target_ids=["@task"], weapons=list(POLICY_WEAPONS[task_type]),
        members=[], max_actions=POLICY_ACTIONS[task_type],
        delay_s=0, deadline_s=None, damage_threshold=0,
        stop_on_target_destroyed=True,
        stop_on_ammo_exhausted=True,
        stop_when_task_effect_achieved=True)


def _event_summary(audit):
    events = []
    counts = {}
    for row in audit:
        event = row.get("event") if isinstance(row, dict) else None
        if not isinstance(event, dict):
            continue
        kind = event.get("kind")
        if kind not in INTERESTING:
            continue
        events.append(event)
        counts[kind] = counts.get(kind, 0) + 1
    fired = [item for item in events if item.get("kind") == "attack_fired"]
    resolved = [
        item for item in events if item.get("kind") == "attack_resolved"]
    destroyed = [
        item for item in events if item.get("kind") == "entity_destroyed"]
    action_targets = sorted({
        item.get("target") for item in fired + resolved
        if item.get("target")})
    return dict(
        counts=counts, events=events,
        fired=len(fired),
        hits=sum(bool(item.get("hit")) for item in resolved),
        misses=sum(not item.get("hit") for item in resolved),
        targets_destroyed=sorted({
            item.get("target") for item in destroyed if item.get("target")}),
        action_targets=action_targets,
        action_ids=sorted({
            item.get("action_id") for item in fired
            if item.get("action_id")}))


def _source_hashes():
    names = [
        "attack_runtime.py", "attack_simulation.py", "behaviors.py",
        "target_registry.py", "task_attack_policy.py",
        "visibility_geometry.py", "interop/message.py",
        "interop/runtime.py", "run_demo_v2.py", "mock_fleet.py",
        "config/attack_profiles.json",
        "interop/scenarios/crossroad_recon.message.json",
        "interop/scenarios/area_patrol.message.json",
        "interop/scenarios/area_containment.message.json",
        "interop/scenarios/key_point_hold.message.json",
        "interop/scenarios/asl_junction.message.json",
        "tools/validate_original_task_red_targets.py",
    ]
    return {
        name: hashlib.sha256((ROOT / name).read_bytes()).hexdigest()
        for name in names
    }


def _prepare_bundle(workbench, label, preset, stem, crew):
    from interop.mesh_maps import deploy_fleet
    message, formation = workbench.interop_inputs_for(preset)
    message, formation = deepcopy(message), deepcopy(formation)
    if crew == "source":
        message = _source_crew(message, stem)
    started = time.monotonic()
    formation.setdefault("meta", {}).update(
        ground_turn_clearance=True, air_recovery_mode="air_hold",
        ground_road_mode="free")
    deploy_fleet(
        formation, {"bounds": formation["meta"]["scene_bounds"]})
    print(
        "prepared", label, crew,
        "in %.1fs" % (time.monotonic() - started),
        flush=True)
    return message, formation


def _run_variant(prepared, label, task_type, variant):
    from interop.message import parse_message
    from interop.runtime import (
        InteropPlanner, nav_from_scenario, to_v2_dict)
    from run_demo_v2 import simulate

    message, formation = deepcopy(prepared)
    task = message["tasks"][0]
    types = _target_augmentation(task)
    task["params"]["attack_policy"] = _policy(
        task_type, variant == "policy")
    scene = parse_message(message, formation)
    data = to_v2_dict(scene, message, formation)
    planner = InteropPlanner(scene, data=data)
    nav = nav_from_scenario(scene)
    started = time.monotonic()
    report, audit = simulate(
        data, motion="real", behavior=True, planner=planner, nav=nav,
        max_ticks=label["max_ticks"],
        formation=False)
    attack = report.get("attacks") or {}
    summary = _event_summary(audit)
    policy_runs = attack.get("policy_runs") or {}
    entities = attack.get("entities") or []
    target_ids = sorted({
        item.get("target_id") for item in types
        if item.get("target_id")} |
        set(summary["targets_destroyed"]) |
        set(summary["action_targets"]) |
        set((attack.get("targets") or {}).keys()))
    return dict(
        created=datetime.now().isoformat(),
        elapsed_s=round(time.monotonic() - started, 3),
        preset=label["preset"],
        task_type=task_type,
        crew=label["crew"],
        variant=variant,
        target_type_augmentation=types,
        policy=task["params"]["attack_policy"],
        input_scope=dict(
            target_ids=target_ids,
            task_geometry="original template coordinates",
            fleet_start="legal clear points on original template map",
            target_motion_and_geometry_unchanged=True,
            probability_and_range_changed=False,
            attack_config="runtime defaults" if not (
                (formation.get("meta") or {}).get("attack_simulation"))
            else "input snapshot",
            attack_seed=0,
            max_ticks=label["max_ticks"],
        ),
        tasks=dict(
            all_succeeded=report["all_succeeded"],
            termination_reason=report["termination_reason"],
            jobs=[
                dict(
                    job_id=job["job_id"], status=job["status"],
                    attempts=job.get("attempts"), reason=job.get("reason"))
                for job in report["jobs"]
            ],
        ),
        returns=dict(
            complete=report["return_complete"],
            failures={
                pid: state for pid, state in report["returns"].items()
                if state.get("status") == "failed"
            },
        ),
        attack=dict(
            counts=summary["counts"], fired=summary["fired"],
            hits=summary["hits"], misses=summary["misses"],
            targets_destroyed=summary["targets_destroyed"],
            action_ids=summary["action_ids"],
            policy_runs=policy_runs,
            targets=[
                dict(
                    id=entity.get("id"), category=entity.get("category"),
                    kind=entity.get("kind"), state=entity.get("state"),
                    present=entity.get("present"),
                    position=entity.get("position"),
                    durability=entity.get("durability"))
                for entity in entities
                if entity.get("original_target")
            ],
            events=summary["events"],
        ),
        report_attacks=attack,
        message=message,
        formation=formation,
        scenario=data,
        audit=audit,
        report=report,
    )


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--out", type=Path, required=True,
        help="new output directory; existing directories are never overwritten")
    parser.add_argument(
        "--crew", choices=("source", "current"), default="source",
        help="source uses each original template's platform_mix; "
             "current uses the existing workbench preset crew")
    parser.add_argument(
        "--task", action="append",
        choices=tuple(item[0] for item in PRESETS),
        help="repeat to select tasks; default is all five")
    parser.add_argument(
        "--variant", choices=("disabled", "policy", "both"),
        default="both")
    parser.add_argument("--max-ticks", type=int, default=2400)
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=False)

    import workbench_server as workbench
    selected = set(args.task or [item[0] for item in PRESETS])
    variants = (
        ("disabled", "policy") if args.variant == "both"
        else (args.variant,))
    _write(args.out / "source_hashes.json", _source_hashes())
    all_results = []
    for short, preset, stem, task_type in PRESETS:
        if short not in selected:
            continue
        label = dict(
            preset=preset, crew=args.crew, max_ticks=args.max_ticks)
        prepared = _prepare_bundle(
            workbench, short, preset, stem, args.crew)
        for variant in variants:
            print("run", short, args.crew, variant, flush=True)
            result = _run_variant(prepared, label, task_type, variant)
            row = {
                key: value for key, value in result.items()
                if key not in ("message", "formation", "scenario", "audit",
                               "report", "report_attacks")
            }
            row["report_attacks"] = result["report_attacks"]
            all_results.append(row)
            target = args.out / short / args.crew / variant
            target.mkdir(parents=True, exist_ok=False)
            for name, value in (
                    ("input_message.json", result["message"]),
                    ("input_formation.json", result["formation"]),
                    ("scenario.json", result["scenario"]),
                    ("report.json", result["report"]),
                    ("validation.json", row)):
                _write(target / name, value)
            with (target / "trace.jsonl").open(
                    "w", encoding="utf-8") as stream:
                for item in result["audit"]:
                    stream.write(json.dumps(
                        item, ensure_ascii=False, default=str) + "\n")
            print(
                "finished", short, args.crew, variant,
                "tasks=", row["tasks"]["all_succeeded"],
                "returns=", row["returns"]["complete"],
                "fired=", row["attack"]["fired"],
                "hits=", row["attack"]["hits"],
                "destroyed=", row["attack"]["targets_destroyed"],
                flush=True)
    _write(args.out / "summary.json", dict(
        created=datetime.now().isoformat(),
        scope=dict(
            motion="real", behavior=True, crew=args.crew,
            max_ticks=args.max_ticks,
            geometry="original template coordinates and constraints",
            fleet_start="legal clear points on the same template map",
            target_types_are_validation_assumptions=True,
            original_templates_modified=False,
            probability_range_motion_parameters_modified=False),
        results=all_results))
    print("summary", args.out / "summary.json", flush=True)


if __name__ == "__main__":
    main()
