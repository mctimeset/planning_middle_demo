"""Freeze full-map inputs and verify actual contact-response records."""
import argparse
from collections import defaultdict
import json
import math
from pathlib import Path
import sys
import threading
import time
import traceback

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'planning_middle_demo'))
import desktop_workflow
import workbench_server as backend
from interop.message import parse_message
from interop.runtime import InteropPlanner, nav_from_scenario, to_v2_dict
from run_demo_v2 import simulate

parser = argparse.ArgumentParser()
parser.add_argument('presets', nargs='*', default=['interop_recon', 'interop_patrol',
    'interop_containment', 'interop_hold', 'interop_asl'])
parser.add_argument('--ticks', type=int, default=3600)
parser.add_argument('--tag', default='baseline')
parser.add_argument('--require-multi-platform', action='store_true')
parser.add_argument('--input-dir', type=Path, help='Existing frozen-input parent directory')
args = parser.parse_args()
out = ROOT / '.work/full_map_response' / args.tag
out.mkdir(parents=True, exist_ok=True)

def save(path, value):
    path.write_text(json.dumps(value, ensure_ascii=False, indent=2), encoding='utf-8')

failures = []
for preset in args.presets:
    directory = out / preset
    directory.mkdir(exist_ok=True)
    started = time.perf_counter()
    log = (directory / 'progress.log').open('w', encoding='utf-8', buffering=1)
    done_sampling = threading.Event()
    main_thread = threading.get_ident()
    def sample_stack():
        while not done_sampling.wait(45):
            frame = sys._current_frames().get(main_thread)
            if frame is not None:
                with (directory / 'stack.log').open('a', encoding='utf-8') as stack:
                    stack.write(str(time.time())+'\n'+''.join(traceback.format_stack(frame)))
    threading.Thread(target=sample_stack, daemon=True).start()
    def emit(text):
        print(preset, round(time.perf_counter()-started, 2), text, file=log, flush=True)
        print(preset, round(time.perf_counter()-started, 2), text, flush=True)
    try:
        if args.input_dir and not (directory / 'input.json').exists():
            save(directory / 'input.json', json.loads(
                (args.input_dir / preset / 'input.json').read_text(encoding='utf-8')))
        if (directory / 'input.json').exists():
            draft = json.loads((directory / 'input.json').read_text(encoding='utf-8'))
            emit('restored frozen input')
        else:
            emit('full-map placement start')
            message, formation = backend.interop_inputs_for(preset)
            message['tasks'][0]['params']['random_external_events']['seed'] = 17
            draft, _ = desktop_workflow.validate_draft(backend, dict(
                request=dict(scenario=preset, planner='interop', map_id='overture_full',
                             randomize_tasks=True, task_seed=1, reseed_on_run=False),
                message=message, formation=formation), place_template=True)
            save(directory / 'input.json', draft)
            emit('full-map placement complete')
        message, formation = draft['message'], draft['formation']
        parsed = parse_message(message, formation)
        if parsed.meta.get('map_id') != 'overture_full':
            raise ValueError('Full-map verification requires overture_full input')
        data = to_v2_dict(parsed, message, formation)
        save(directory / 'scenario.json', data)
        emit('conversion complete; navigation start')
        nav = nav_from_scenario(parsed)
        emit('navigation ready; simulation start')
        checks, last_event, last_write = [], 0, time.perf_counter()
        def after_tick(core, fleet, tick):
            global last_event, last_write
            runtime = fleet.attack_runtime
            for event in runtime.sim.events[last_event:]:
                if event['kind'] != 'attack_fired':
                    continue
                attacker = runtime.sim.entities[event['attacker']]
                target = runtime.sim.entities[event['target']]
                profile = runtime.sim.profile(attacker)
                weapon = profile['weapons'][event['weapon']]
                reach = weapon.get('range_m', profile['range_m'])
                sensor_reach = profile.get('sensor_range_m', weapon.get('range_m'))
                gap = math.dist(event['position'], target['position'])
                checks.append(dict(action_id=event['action_id'], time=event['time'],
                    attacker=event['attacker'], target=event['target'], distance_m=gap,
                    range_m=reach, in_range=gap <= reach+1e-6,
                    sensor_range_m=sensor_reach,
                    visible=runtime.sim.visible(attacker, target),
                    position=event['position'], target_position=list(target['position'])))
            last_event = len(runtime.sim.events)
            if time.perf_counter()-last_write >= 15:
                emit('tick %s tasks %s attacks %s' % (tick,
                     [(j.job_id, j.status) for j in core.jobs.values()], len(checks)))
                last_write = time.perf_counter()
                response_kinds = {
                    'external_event_entered_scene',
                    'external_event_detected',
                    'external_contact_approach',
                    'attack_fired', 'attack_resolved', 'entity_destroyed',
                    'attack_policy_waiting', 'attack_policy_stopped',
                    'breach', 'containment_result',
                }
                save(directory / 'checkpoint.json', dict(sim_s=tick,
                    jobs=[dict(id=j.job_id,status=j.status) for j in core.jobs.values()],
                    returns=fleet.return_state,
                    policies=runtime.policy_runs,
                    response_events=[
                        event for event in runtime.sim.events
                        if event.get('kind') in response_kinds]))
            return True
        report, audit = simulate(data, mode='normal', motion='real', behavior=True,
            avoid=draft['request']['avoid'], max_ticks=args.ticks,
            planner=InteropPlanner(parsed, data=data), nav=nav, after_tick=after_tick,
            run_id='full-map-'+preset+'-'+args.tag)
        save(directory / 'report.json', report)
        with (directory / 'audit.jsonl').open('w', encoding='utf-8') as stream:
            for row in audit:
                stream.write(json.dumps(row, ensure_ascii=False)+'\n')
        save(directory / 'fire_checks.json', checks)
        selected = defaultdict(list)
        for row in audit:
            event = row.get('event') or {}
            if event.get('kind') in ('external_event_entered_scene', 'external_event_detected',
                    'external_contact_approach', 'attack_fired', 'attack_resolved',
                    'attack_policy_waiting', 'attack_policy_stopped', 'entity_destroyed',
                    'breach', 'containment_result'):
                selected[event['kind']].append(dict(event, sim_s=row.get('sim_s')))
        save(directory / 'evidence.json', selected)
        attackers = sorted({event['attacker'] for event in selected['attack_fired']})
        batches = defaultdict(set)
        for event in selected['attack_fired']:
            batches[event['time']].add(event['attacker'])
        detected_at = {}
        for event in selected['external_event_detected']:
            detected_at.setdefault(event['target_id'], event['sim_s'])
        approaches_by_target = defaultdict(set)
        for event in selected['external_contact_approach']:
            approaches_by_target[event['target_id']].add(event['pid'])
        attackers_by_target = defaultdict(set)
        for event in selected['attack_fired']:
            attackers_by_target[event['target']].add(event['attacker'])
        approach_after_detection = all(
            event['target_id'] in detected_at
            and event['sim_s'] >= detected_at[event['target_id']]
            for event in selected['external_contact_approach'])
        fire_after_detection = all(
            event['target'] in detected_at
            and event['sim_s'] >= detected_at[event['target']]
            for event in selected['attack_fired'])
        entered_targets = {
            e['target_id'] for e in selected['external_event_entered_scene']}
        detected_targets = set(detected_at)
        breached = {
            e.get('target_id') for e in selected['breach'] if e.get('target_id')}
        closure = selected['containment_result'][-1]['targets'] if selected['containment_result'] else []
        unresolved = [t['target_id'] for t in closure
                      if not t.get('attack_destroyed')
                      and t.get('state') not in ('已拦阻', '已撤离', '已放行')]
        completed_at = max((t.get('destroyed_at_s') if t.get('attack_destroyed')
                            else t.get('resolved_at_s')) or 0 for t in closure) if closure else None
        result_at = selected['containment_result'][-1]['sim_s'] if closure else None
        first_return = min((r['started'] for r in report.get('returns', {}).values()
                            if r.get('started') is not None), default=None)
        containment_expected = any(j.get('_task_type') == 'T-SEC' and j.get('_behavior', {}).get('area') for j in data['jobs'])
        no_early_return = (not unresolved and (not selected['external_event_entered_scene']
                           or bool(closure) and first_return is not None and first_return >= result_at)) if containment_expected else None
        summary = dict(preset=preset, map_id=parsed.meta.get('map_id'),
            map_bounds=parsed.meta.get('map_scene_bounds'), constraints=len(parsed.constraints),
            all_succeeded=report['all_succeeded'], return_complete=report.get('return_complete'),
            termination_reason=report.get('termination_reason'),
            unresolved_targets=unresolved, last_contact_processed_at=completed_at,
            first_return_at=first_return, no_early_return=no_early_return,
            events={key: len(value) for key, value in selected.items()}, attackers=attackers,
            same_tick_multi_platform=any(len(value)>1 for value in batches.values()),
            entered_unique=len(entered_targets),
            detected_unique=len(detected_targets),
            all_targets_detected=entered_targets == detected_targets,
            breach_count=len(selected['breach']),
            breached_targets=sorted(breached),
            approach_platforms=sorted({e['pid'] for e in selected['external_contact_approach']}),
            approach_platforms_by_target={
                target: sorted(pids) for target, pids in sorted(approaches_by_target.items())},
            attack_platforms_by_target={
                target: sorted(pids) for target, pids in sorted(attackers_by_target.items())},
            approach_after_detection=approach_after_detection,
            fire_after_detection=fire_after_detection,
            multi_platform=len(attackers)>=2,
            fire_checks_passed=bool(checks) and all(c['in_range'] and c['visible'] for c in checks),
            elapsed_s=round(time.perf_counter()-started, 3))
        save(directory / 'summary.json', summary)
        emit(json.dumps(summary, ensure_ascii=False))
        if (not summary['all_succeeded'] or not summary['return_complete']
                or summary['no_early_return'] is False
                or not summary['all_targets_detected'] or summary['breach_count']
                or not summary['approach_platforms']
                or not summary['approach_after_detection']
                or not summary['fire_after_detection']
                or not summary['fire_checks_passed']
                or (args.require_multi_platform and not summary['multi_platform'])):
            failures.append(preset)
    except Exception:
        failures.append(preset)
        failure = traceback.format_exc()
        (directory / 'error.txt').write_text(failure, encoding='utf-8')
        emit(failure)
    finally:
        done_sampling.set()
        log.close()

raise SystemExit(bool(failures))
