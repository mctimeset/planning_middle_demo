"""Read-only comparison of the frozen integration and its repair evidence."""
import hashlib
import json
import math
from pathlib import Path

from summarize_integration_evidence import trace_metrics

ROOT = Path(__file__).resolve().parents[2]
OLD = ROOT / '.work/integration_20261211'
OUT = ROOT / '.work/integration_repair_20261211'
RUN = OLD / 'runs/integrated_repair_final5'


def read(path):
    return json.loads(path.read_text(encoding='utf-8-sig'))


def states(data):
    result = dict.fromkeys(data['passed'], 'pass')
    for field, state in (('skipped', 'skip'), ('failures', 'fail'), ('errors', 'error')):
        result.update({node: state for node, _ in data[field]})
    return result


def main():
    results = {label: read(OLD / 'tests' / (label + '.json'))
               for label in ('A', 'B', 'integrated')}
    results['repair'] = read(OUT / 'broad4/tests/integrated.json')
    status = {label: states(data) for label, data in results.items()}
    nodes = sorted({node for data in results.values()
                    for node, _ in data['failures'] + data['errors']})
    matrix = [dict(test=node, **{label: rows.get(node, 'absent')
                                for label, rows in status.items()}) for node in nodes]
    regressed = [r for r in matrix if r['repair'] in ('fail', 'error')
                 and r['integrated'] == 'pass']
    repaired = [r for r in matrix if r['repair'] == 'pass'
                and r['integrated'] in ('fail', 'error')]
    report = read(RUN / 'report.json')
    metrics = read(RUN / 'metrics.json')
    execution = trace_metrics(RUN)
    key_pids = ('rover_24', 'rover_27', 'rover_28')
    homes = {p['pid']: dict(status=p.get('return_status'),
             distance_m=math.dist(p['pos'], p['home']))
             for p in report['platforms'] if p['pid'] in key_pids}
    motion = read(RUN / 'motion_commands.json')
    return_tracks = {}
    for robot in (24, 27, 28):
        commands = [r for r in motion['commands'] if r.get('robot_id') == robot and r['phase'] == 'return']
        if commands:
            return_tracks['rover_%02d' % robot] = dict(
                command_count=len(commands), started_s=commands[0]['at_s'],
                ended_s=commands[-1]['at_s'] + commands[-1]['duration_s'],
                start_pose=commands[0]['start_pose'], end_pose=commands[-1]['end_pose'],
                actual_distance_m=sum(math.dist(r['start_pose'][:3], r['end_pose'][:3]) for r in commands))
    ground = [p for p in report['platforms']
              if p['kind'] in ('UGV', 'TANK')
              and p.get('return_status') != 'not_started']
    air = [p for p in report['platforms']
           if p['kind'] in ('QUAV', 'PLANE')
           and p.get('return_status') != 'not_started']
    # "Returned" is the existing terminal-state criterion.  The route may
    # finish on a legal parking offset near home, so the reported home
    # distance is evidence for inspection rather than a replacement threshold.
    key_returners_returned = (
        set(homes) == set(key_pids)
        and all(p['status'] == 'returned' for p in homes.values()))
    hashes = {name: hashlib.sha256((RUN / name).read_bytes()).hexdigest()
              for name in ('input_message.json', 'input_formation.json')}
    same_inputs = hashes == read(OLD / 'runs/integrated/metrics.json')['input_sha256']
    checks = dict(same_materialized_inputs=same_inputs,
                  five_tasks_succeeded=report['all_succeeded'] and report['done'] == 5,
                  all_returns_complete=report['return_complete'],
                  eighteen_ground_returned=(len(ground) == 18
                      and all(p['return_status'] == 'returned' for p in ground)),
                  eight_air_recovered=(len(air) == 8
                      and all(p['return_status'] == 'recovered' for p in air)),
                  key_returners_returned=key_returners_returned,
                  no_job_failures=not execution['job_failures'],
                  all_dispatched_sensors_resolved=not execution['dispatched_sensor_missing_pairs'],
                  chain_verified=metrics['chain_verification']['passed'],
                  no_motion_discontinuities=not motion['discontinuities'],
                  no_new_regression_nodes=not regressed)
    summary = dict(checks=checks, metrics=metrics, execution=execution,
                   key_returners=homes, ground_return_counts=dict(
                       expected=18, returned=sum(
                           p['return_status'] == 'returned' for p in ground),
                       failed=sum(
                           p['return_status'] == 'failed' for p in ground)),
                   air_return_counts=dict(
                       expected=8, recovered=sum(
                           p['return_status'] == 'recovered' for p in air),
                       failed=sum(
                           p['return_status'] == 'failed' for p in air)),
                   input_sha256=hashes,
                   return_tracks=return_tracks, motion_export=motion['summary'],
                   jobs=[{k: j[k] for k in ('job_id', 'status', 'attempts')} for j in report['jobs']],
                   tests={label: dict(collected=len(data['collected']),
                           passed=len(set(data['passed'])), failure_reports=len(data['failures']),
                           errors=len(data['errors']), wall_s=data['wall_s'])
                          for label, data in results.items()},
                   new_against_previous_integration=regressed,
                   fixed_against_previous_integration=repaired, failure_matrix=matrix)
    (OUT / 'summary.json').write_text(json.dumps(summary, ensure_ascii=False, indent=2), encoding='utf-8')
    lines = ['# 冻结输入修复回归对照', '',
             '| 测试 | A | B | 修复前集成 | 修复后 |', '|---|---|---|---|---|']
    lines += ['| ' + ' | '.join(str(row[k]) for k in ('test', 'A', 'B', 'integrated', 'repair')) + ' |'
              for row in matrix]
    (OUT / 'failure_matrix.md').write_text('\n'.join(lines) + '\n', encoding='utf-8')
    print(json.dumps(dict(checks=checks, tests=summary['tests'],
          regressed=regressed, repaired=repaired, metrics=metrics, homes=homes), ensure_ascii=False, indent=2))


if __name__ == '__main__':
    main()
