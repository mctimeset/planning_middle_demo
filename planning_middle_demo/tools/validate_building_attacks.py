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


def prepare(message, formation):
    from attack_simulation import defaults
    from interop.urban_maps import apply_map_to_formation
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
    formation['meta']['attack_simulation'] = dict(seed=2, config=defaults(),
        entities=[dict(id='RED-PATROL', kind='UGV', team='red', position=[-1280, -1662, .5],
                       inventory={'upper_missile': 5})],
        schedule=[dict(time=750, request=dict(id='RED-PROBE', attacker='RED-PATROL', target='UGV-15',
                                             weapon='upper_missile', source='task'))])
    patrol = next(t for t in message['tasks'] if t['task_type'] == 'T-PTL')
    patrol['params']['attack_actions'] = [dict(id='PATROL-RESPONSE', attacker='assigned',
        target='RED-PATROL', weapon='upper_missile', earliest_s=751)]
    from workbench_patrol_starts import prepare_patrol_starts
    message = prepare_patrol_starts(message, formation, 'overture_full')
    return message, formation


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--message', type=Path, default=ROOT/'interop/scenarios/building_attack.message.json')
    p.add_argument('--formation', type=Path, default=ROOT/'interop/scenarios/building_attack.formation.json')
    p.add_argument('--out', type=Path, required=True)
    p.add_argument('--max-ticks', type=int, default=3600)
    a = p.parse_args()
    a.out.mkdir(parents=True, exist_ok=False)
    from interop.message import parse_message
    from interop.runtime import InteropPlanner, to_v2_dict, nav_from_scenario
    from run_demo_v2 import simulate
    message, formation = prepare(json.loads(a.message.read_text(encoding='utf-8-sig')),
                                 json.loads(a.formation.read_text(encoding='utf-8-sig')))
    def write(name, data):
        (a.out/name).write_text(json.dumps(data, ensure_ascii=False, indent=2), encoding='utf-8')
    write('input_message.json', message); write('input_formation.json', formation)
    source_files = ['attack_runtime.py', 'attack_simulation.py', 'visibility_geometry.py',
                    'behaviors.py', 'interop/gate.py', 'interop/routing.py',
                    'workbench_patrol_starts.py', 'tools/validate_building_attacks.py']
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
    write('validation.json', dict(created=datetime.now().isoformat(), elapsed_s=time.monotonic()-started,
        scope=dict(motion='real', behavior=True, formation=False, navigation_crop=formation['meta']['scene_bounds'],
                   geometry=report['attacks']['geometry_info'], seed=formation['meta']['attack_simulation']['seed']),
        all_succeeded=report['all_succeeded'], termination_reason=report['termination_reason'],
        jobs={j['job_id']: j['status'] for j in report['jobs']}, return_complete=report['return_complete'],
        return_failures={pid: state for pid, state in report['returns'].items() if state['status']=='failed'},
        attacks=[e for e in report['attacks']['events'] if e['kind'] in ('attack_fired', 'attack_resolved', 'entity_destroyed', 'attack_rejected')]))
    print('completed', report['termination_reason'], report['all_succeeded'], flush=True)


if __name__ == '__main__':
    main()
