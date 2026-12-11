"""Summarize saved tests, actual-motion fixtures and full worker traces."""
import json
import hashlib
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / '.work/integration_20261211'


def read(path):
    return json.loads(path.read_text(encoding='utf-8-sig'))


def trace_metrics(directory):
    sensors, holds, containment, events = {}, [], [], []
    sensor_events, resolved_pairs, dispatched_pairs = [], set(), set()
    formation_events, failures = [], []
    path = directory/'trace.jsonl'
    if not path.exists():
        return {}
    for line in path.open(encoding='utf-8'):
        row = json.loads(line)
        event = row.get('event') or {}
        kind = event.get('kind')
        if row.get('kind') == 'job_dispatched':
            dispatched_pairs.update((row['job_id'],pid) for pid in row.get('pids',[]))
        if row.get('kind') == 'job_failed':
            failures.append(row)
        if kind in ('formation_started','formation_assembled','formation_released'):
            formation_events.append(dict(sim_s=row.get('sim_s'),**event))
        if kind == 'sensor_radius_resolved':
            sensors[event['job_id']] = event
            sensor_events.append(event)
            resolved_pairs.update((event['job_id'],pid) for pid in event.get('radii',{}))
        if kind == 'hold_result':
            metrics = event.get('metrics') or {}
            holds.append(dict(job=event.get('job_id'),verdict=event.get('verdict'),
                post_coverage_ratio=metrics.get('post_coverage_ratio'),
                unfilled_posts=metrics.get('unfilled_posts'),
                reassignments=metrics.get('post_reassignments')))
        if kind == 'containment_result':
            containment.append(dict(job=event.get('job_id'),verdict=event.get('verdict'),
                                    metrics=event.get('metrics'),targets=event.get('targets')))
        if kind in ('control_established','target_appeared','warning_issued','warning_effective',
                    'target_withdraw_started','post_reassigned','post_unfilled',
                    'quad_surveillance_started','traffic_wait_timeout'):
            events.append(dict(sim_s=row.get('sim_s'),**event))
    return dict(sensor_resolved_count=len(resolved_pairs),sensor_resolution_events=sensor_events,
                dispatched_sensor_missing_pairs=sorted(dispatched_pairs-resolved_pairs),
                formation_events=formation_events,job_failures=failures,
                sensor_missing={job:event['missing'] for job,event in sensors.items() if event.get('missing')},
                sensors=sensors,hold=holds,containment=containment,key_events=events)


def main():
    tests,fixtures,runs = {},{},{}
    for label in ('A','B','integrated'):
        path=OUT/'tests'/(label+'.json')
        if path.exists():
            tests[label]=read(path)
        path=OUT/'fixtures'/label/'metrics.json'
        if path.exists():
            fixtures[label]=read(path)
        path=OUT/'runs'/label/'metrics.json'
        if path.exists():
            runs[label]=dict(metrics=read(path),execution=trace_metrics(path.parent))
        else:
            log=OUT/'runs'/(label+'.log')
            if log.exists() and 'Traceback (most recent call last)' in log.read_text(encoding='utf-8'):
                directory=OUT/'runs'/label
                progress=read(directory/'progress.json')
                sample=read(directory/'sampling.json')
                runs[label]=dict(metrics=dict(error=log.read_text(encoding='utf-8').strip().splitlines()[-1],
                    wall_s=sample.get('wall_s'),last_sim_s=progress.get('sim_s'),
                    input_sha256={name:hashlib.sha256((directory/name).read_bytes()).hexdigest()
                                  for name in ('input_message.json','input_formation.json') if (directory/name).exists()}),
                    execution=dict(partial=True))
        if label in runs:
            directory=OUT/'runs'/label
            def public_input(value):
                if isinstance(value,dict):
                    return {key:public_input(item) for key,item in value.items()
                            if not key.startswith('_auto_patrol_')}
                if isinstance(value,list):
                    return [public_input(item) for item in value]
                return value
            # The worker rewrites desktop_input with derived checkpoints.
            # Keep the submitted frozen source separate from materialized data.
            runs[label]['frozen_source_sha256']=read(OUT/'frozen_input/sha256.json')
            runs[label]['saved_desktop_sha256']=hashlib.sha256((directory/'desktop_input.json').read_bytes()).hexdigest()
            message=read(directory/'input_message.json')
            runs[label]['public_message_sha256']=hashlib.sha256(json.dumps(public_input(message),
                ensure_ascii=False,sort_keys=True,separators=(',',':')).encode('utf-8')).hexdigest()
            runs[label]['derived_patrol_checkpoint_counts']={task['task_id']:len((task.get('params') or {}).get('_auto_patrol_checkpoints',[]))
                for task in message['tasks'] if task.get('task_type')=='T-PTL'}
    failure_ids=sorted({row[0] for data in tests.values()
                        for row in data['failures']+data['errors']})
    matrix=[]
    for test in failure_ids:
        row=dict(test=test)
        for label,data in tests.items():
            states={test:'pass' for test in data.get('passed',[])}
            states.update({test:'fail' for test,_ in data['failures']})
            states.update({test:'error' for test,_ in data['errors']})
            states.update({test:'skip' for test,_ in data['skipped']})
            row[label]=states.get(test,'absent')
        matrix.append(row)
    integrated_failures=[row for row in matrix if row.get('integrated') in ('fail','error')]
    # Retain the complete status matrix: a pass in either source can expose
    # a branch-specific regression even when the other source already fails.
    new_against_both=[row for row in integrated_failures
                      if row.get('A') not in ('fail','error')
                      and row.get('B') not in ('fail','error')]
    source_pass_regressions=[row for row in integrated_failures
                            if 'pass' in (row.get('A'),row.get('B'))]
    summary=dict(tests={label:dict(tests=len(data.get('collected',[])),passed=len(set(data.get('passed',[]))),
                                failures=len(data['failures']),errors=len(data['errors']),
                                skipped=len(data['skipped']),wall_s=data['wall_s'],
                                missing_modules=data['missing_modules'])
                       for label,data in tests.items()},
                 failure_matrix=matrix,new_against_both=new_against_both,
                 source_pass_regressions=source_pass_regressions,fixtures=fixtures,runs=runs)
    (OUT/'summary.json').write_text(json.dumps(summary,ensure_ascii=False,indent=2),encoding='utf-8')
    lines=['# 测试失败逐项对照','', '| 测试 | A | B | 集成 |', '|---|---|---|---|']
    for row in matrix:
        lines.append('| '+row['test']+' | '+row.get('A','pending')+' | '+row.get('B','pending')+' | '+row.get('integrated','pending')+' |')
    (OUT/'failure_matrix.md').write_text('\n'.join(lines)+'\n',encoding='utf-8')
    print(json.dumps(dict(tests=summary['tests'],new_against_both=new_against_both,
                          source_pass_regressions=source_pass_regressions,
                          runs={label:value['metrics'] for label,value in runs.items()}),ensure_ascii=False,indent=2))


if __name__=='__main__':
    main()
