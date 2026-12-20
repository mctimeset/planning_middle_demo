"""Freeze and exercise the five-task building scenario with physical occlusion."""
import argparse
from copy import deepcopy
from datetime import datetime
import json
import hashlib
from pathlib import Path
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))


def _task(message, task_type):
    return next(item for item in message['tasks']
                if item['task_type'] == task_type)


def _policy(enabled, target_ids, max_actions=1):
    return dict(
        enabled=enabled, auto=True, manual=False,
        target_ids=list(target_ids), weapons=['upper_missile'],
        members=[], max_actions=max_actions, delay_s=0,
        deadline_s=None, damage_threshold=0,
        stop_on_target_destroyed=True,
        stop_on_ammo_exhausted=True,
        stop_when_task_effect_achieved=True)


def prepare(message, formation, variant='legacy'):
    from attack_simulation import defaults
    from interop.urban_maps import apply_map_to_formation
    if variant not in ('disabled', 'legacy', 'policy'):
        raise ValueError('variant 须为 disabled、legacy 或 policy')
    message, original = deepcopy(message), deepcopy(formation)
    bounds = original['meta']['scene_bounds']
    formation, _ = apply_map_to_formation(original, 'overture_full', place_fleet=False)
    def overlaps(zone):
        polygon = (zone.get('area') or {}).get('polygon', [])
        return polygon and (min(p[0] for p in polygon) <= bounds[2] and max(p[0] for p in polygon) >= bounds[0]
                            and min(p[1] for p in polygon) <= bounds[3] and max(p[1] for p in polygon) >= bounds[1])
    formation['constraints'] = [z for z in formation['constraints'] if overlaps(z)]
    formation['meta'].update(scene_bounds=bounds, grid_bounds_m=bounds, grid_cell_m=3.0,
                             navigation_crop_bounds=bounds, map_constraint_count=len(formation['constraints']),
                             ground_turn_clearance=True)
    attack = dict(
        seed=2, config=defaults(),
        entities=[dict(
            id='RED-PATROL', kind='UGV', target_type='UGV', team='red',
            position=[-1280, -1662, .5],
            inventory={'upper_missile': 5})])
    intrusion = _task(message, 'T-SEC')['params']['intruders'][0]
    intrusion['target_type'] = 'UGV'
    for event in _task(message, 'T-HLD')['params'].get('enemy_events') or []:
        event['target_type'] = 'UGV'
    if variant == 'legacy':
        attack['schedule'] = [dict(
            time=750,
            request=dict(
                id='RED-PROBE', attacker='RED-PATROL', target='UGV-15',
                weapon='upper_missile', source='task'))]
        _task(message, 'T-PTL')['params']['attack_actions'] = [dict(
            id='PATROL-RESPONSE', attacker='assigned',
            target='RED-PATROL', weapon='upper_missile',
            earliest_s=751)]
    else:
        enabled = variant == 'policy'
        _task(message, 'T-PTL')['params']['attack_policy'] = _policy(
            enabled, ['RED-PATROL'])
        _task(message, 'T-SEC')['params']['attack_policy'] = _policy(
            enabled, ['@task'])
        _task(message, 'T-HLD')['params']['attack_policy'] = _policy(
            enabled, ['@task'])
        if enabled:
            asl = _task(message, 'T-ASL')
            asl['params']['target_type'] = 'point'
            asl['params']['attack_policy'] = _policy(
                True, ['@task'], max_actions=2)
    formation['meta']['attack_simulation'] = attack
    from workbench_patrol_starts import prepare_patrol_starts
    message = prepare_patrol_starts(message, formation, 'overture_full')
    return message, formation


def _audit_summary(audit):
    interesting = {
        'attack_policy_started', 'attack_policy_waiting',
        'attack_policy_stopped', 'attack_policy_action', 'attack_fired',
        'attack_resolved', 'attack_rejected', 'entity_destroyed',
        'target_source_handoff', 'control_established', 'effect_achieved',
        'handover'}
    events = [
        row['event'] for row in audit
        if (row.get('event') or {}).get('kind') in interesting]
    counts = {}
    for event in events:
        kind = event['kind']
        counts[kind] = counts.get(kind, 0) + 1
    return dict(counts=counts, events=events)


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--message', type=Path, default=ROOT/'interop/scenarios/building_attack.message.json')
    p.add_argument('--formation', type=Path, default=ROOT/'interop/scenarios/building_attack.formation.json')
    p.add_argument('--out', type=Path, required=True)
    p.add_argument('--max-ticks', type=int, default=3600)
    p.add_argument('--variant', choices=('disabled', 'legacy', 'policy'),
                   default='legacy')
    a = p.parse_args()
    a.out.mkdir(parents=True, exist_ok=False)
    from interop.message import parse_message
    from interop.runtime import InteropPlanner, to_v2_dict, nav_from_scenario
    from run_demo_v2 import simulate
    message, formation = prepare(
        json.loads(a.message.read_text(encoding='utf-8-sig')),
        json.loads(a.formation.read_text(encoding='utf-8-sig')),
        variant=a.variant)
    def write(name, data):
        (a.out/name).write_text(json.dumps(data, ensure_ascii=False, indent=2), encoding='utf-8')
    write('input_message.json', message); write('input_formation.json', formation)
    source_files = [
        'attack_runtime.py', 'attack_simulation.py', 'target_registry.py',
        'task_attack_policy.py', 'visibility_geometry.py', 'behaviors.py',
        'interop/message.py', 'interop/runtime.py', 'interop/gate.py',
        'interop/routing.py', 'workbench_patrol_starts.py',
        'tools/validate_building_attacks.py']
    write('source_hashes.json', {name: hashlib.sha256((ROOT/name).read_bytes()).hexdigest()
                               for name in source_files})
    print('frozen', a.out, len(formation['constraints']), 'navigation polygons', flush=True)
    started = time.monotonic()
    scene = parse_message(message, formation)
    data = to_v2_dict(scene, message, formation)
    data['objective'] = 'balanced'
    nav = nav_from_scenario(scene)
    planner = InteropPlanner(scene, objective='balanced', data=data)
    def progress(core, fleet, now):
        if now % 100 == 0:
            print(now, {j.job_id: j.status for j in core.jobs.values()}, round(time.monotonic()-started, 1), flush=True)
            write('progress.json', dict(time=now, jobs={j.job_id: j.status for j in core.jobs.values()},
                returns=fleet.return_state))
    report, audit = simulate(data, motion='real', behavior=True, formation=False,
                             planner=planner, nav=nav, max_ticks=a.max_ticks, before_tick=progress)
    write('scenario.json', data); write('report.json', report)
    with (a.out/'trace.jsonl').open('w', encoding='utf-8') as stream:
        for row in audit:
            stream.write(json.dumps(row, ensure_ascii=False)+'\n')
    attack_audit = _audit_summary(audit)
    fired = [
        event for event in attack_audit['events']
        if event['kind'] == 'attack_fired']
    by_job = {}
    for event in fired:
        job_id = event.get('job_id')
        if job_id:
            by_job[job_id] = by_job.get(job_id, 0) + 1
    asl_events = [
        event for event in attack_audit['events']
        if event.get('job_id') == 'T-ASL-01']
    asl_effect = any(
        event['kind'] == 'effect_achieved'
        and event.get('effect_kind') == 'seize' for event in asl_events)
    asl_control = any(
        event['kind'] == 'control_established' for event in asl_events)
    asl_policy = report['attacks']['policy_runs'].get('T-ASL-01')
    checks = {
        'tasks_succeeded': report['all_succeeded'],
        'legacy_attack_fired': (
            bool(fired) if a.variant == 'legacy' else None),
        'disabled_attack_free': (
            not fired and not attack_audit['counts'].get('entity_destroyed')
            if a.variant == 'disabled' else None),
        'explicit_policies_fired': (
            all(by_job.get(task_id, 0) > 0
                for task_id in ('T-PTL-01', 'T-SEC-01', 'T-HLD-01'))
            if a.variant == 'policy' else None),
        'asl_seize_policy_fired': (
            by_job.get('T-ASL-01', 0) > 0
            if a.variant == 'policy' else None),
        'asl_seize_control_kept': (
            asl_control and asl_effect
            if a.variant == 'policy' else None),
    }
    write('validation.json', dict(
        created=datetime.now().isoformat(),
        elapsed_s=time.monotonic()-started,
        variant=a.variant,
        scope=dict(
            motion='real', behavior=True, formation=False,
            navigation_crop=formation['meta']['scene_bounds'],
            geometry=report['attacks']['geometry_info'],
            seed=formation['meta']['attack_simulation']['seed']),
        all_succeeded=report['all_succeeded'], termination_reason=report['termination_reason'],
        jobs={j['job_id']: j['status'] for j in report['jobs']}, return_complete=report['return_complete'],
        return_failures={pid: state for pid, state in report['returns'].items() if state['status']=='failed'},
        attack_counts=attack_audit['counts'],
        policy_runs=report['attacks']['policy_runs'],
        fired_by_job=by_job,
        checks=checks,
        asl_seize=dict(
            effect=_task(message, 'T-ASL')['params'].get('effect'),
            policy_enabled=(a.variant == 'policy'),
            fired=by_job.get('T-ASL-01', 0),
            control_established=asl_control,
            effect_achieved=asl_effect,
            policy_run=asl_policy),
        applicability=dict(
            T_RCN=(
                '该综合楼原任务没有可损毁的 tracking/relay 原目标；'
                '侦察损毁语义由专项测试覆盖，不在此场景虚报。'),
            T_PTL='显式策略攻击脚本实体 RED-PATROL。',
            T_SEC='显式策略攻击原任务闯入目标 N-PROBE-1。',
            T_HLD='显式策略攻击原任务敌方事件目标。',
            T_ASL=(
                '原任务为 seize；显式策略由突击成员执行真实攻击，'
                '夺占完成仍只由原在位控制与 required_control_s 判定，'
                '目标点损毁不替代控制时长。'
                if a.variant == 'policy' else
                '原任务为 seize；未启用新策略，继续旧夺占流程。')),
        attack_events=attack_audit['events']))
    print('completed', report['termination_reason'], report['all_succeeded'], flush=True)


if __name__ == '__main__':
    main()
