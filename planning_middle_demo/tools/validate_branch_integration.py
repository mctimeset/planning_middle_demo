"""Local, non-mutating source baselines and reproducible integration checks.

Run from the integration checkout. Evidence is deliberately kept under .work.
"""
import argparse
import hashlib
import io
import json
import os
from pathlib import Path
import random
import subprocess
import sys
import tarfile
import time

ROOT = Path(__file__).resolve().parents[2]
EVIDENCE = ROOT / '.work/integration_20261211'
REFS = {'main': '2ab2b179019cee2006ef24e5eaac3a534c6d7fb8',
        'A': '97f1913e7640c1b045b0409a32fc90f1a8535c3a',
        'B': 'ed3bba9acc75b25a01c2e171fa7f1dbc3c291d47'}
MODULES = '''air_patrol_deconfliction air_replay_deconfliction assault_approach_sectors
assault_keepout_geometry containment containment_layers containment_outer_threat hold
multitask_startup patrol_coverage_layout return_traffic_yield sensor_ranges tactical_layout
wave_coordination air_motion_completion area_span_rules continuous_motion formation_motion
profile_contract profile_validation quad_coordination speed_return_update task_area_revision
task_motion_configuration task_space_capacity traffic_rules traffic_recovery traffic_snapshot
formation_phases task_objectives task_objective_selection objective_migration config_resolution
editor_config_consistency interop_contracts interop interface_migration flow_v2
motion_evaluation motion_limit_cache vehicle_motion speed_horizon quota_motion
platform_revision platform_status_revision platform_receipts execution_route_reuse
execution_evidence dynamic_fleet_replanning dynamic_resume navigation_state_integrity
return_runtime return_navigation air_station_keeping air_hold_recovery sensor_ranges
task_retry_scopes mixed_fleet task_schematics timing_resolution
workbench_scene workbench_display_records workbench_task_editor'''.split()
MODULES.append('integration_compatibility')


def save(path, data):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(data, ensure_ascii=False, indent=2, default=str), encoding='utf-8')


def prepare():
    EVIDENCE.mkdir(parents=True, exist_ok=True)
    overlap = {}
    for label in ('A', 'B'):
        target = EVIDENCE / 'sources' / label
        if not target.exists():
            archive = subprocess.check_output(['git', 'archive', REFS[label]], cwd=ROOT)
            target.mkdir(parents=True)
            with tarfile.open(fileobj=io.BytesIO(archive)) as bundle:
                bundle.extractall(target, filter='data')
        overlap[label] = subprocess.check_output(
            ['git', 'diff', '--name-only', REFS['main'], REFS[label]], cwd=ROOT,
            text=True).splitlines()
    save(EVIDENCE / 'baseline.json', dict(refs=REFS, interpreter=sys.executable,
         python=sys.version, seed=20261211, native_navigation='off',
         overlapping_files=sorted(set(overlap['A']) & set(overlap['B']))))


def tests(label, full=False):
    import pytest
    code = ROOT if label == 'integrated' else EVIDENCE / 'sources' / label
    os.chdir(code / 'planning_middle_demo')
    sys.path.insert(0, str(code / 'planning_middle_demo'))
    random.seed(20261211)
    missing = []
    files = []
    names = sorted(set(MODULES))
    if full:
        files = ['tests']
    else:
        for name in names:
            if not Path('tests/test_' + name + '.py').exists():
                missing.append(name)
                continue
            files.append('tests/test_' + name + '.py')
    started = time.monotonic()
    data = dict(tests=0, passed=[], failures=[], errors=[], skipped=[],
                missing_modules=missing, collected=[])
    class Evidence:
        def pytest_collection_finish(self, session):
            data['collected'] = [item.nodeid for item in session.items]

        def pytest_collectreport(self, report):
            if report.failed:
                data['errors'].append((report.nodeid, str(report.longrepr)))

        def pytest_runtest_logreport(self, report):
            if report.when == 'call':
                data['tests'] += 1
                if report.passed:
                    data['passed'].append(report.nodeid)
                elif report.failed:
                    data['failures'].append((report.nodeid, str(report.longrepr)))
            elif report.failed:
                data['errors'].append((report.nodeid, str(report.longrepr)))
            if report.skipped:
                data['skipped'].append((report.nodeid, str(report.longrepr)))
    data['exit_code'] = int(pytest.main(files + ['-q', '--tb=short', '--continue-on-collection-errors'],
                                      plugins=[Evidence()]))
    data['wall_s'] = time.monotonic()-started
    data['call_reports_including_subtests'] = data['tests']
    data['tests'] = len(data['collected'])
    data['passed'] = sorted(set(data['passed']))
    save(EVIDENCE / ('full_tests' if full else 'tests') / (label + '.json'), data)
    return data['exit_code']


def pipeline(labels, full=False):
    exit_code = 0
    for label in labels:
        log = EVIDENCE / ('full_tests' if full else 'tests') / (label + '.log')
        log.parent.mkdir(parents=True, exist_ok=True)
        env = dict(os.environ, PYTHONHASHSEED='20261211', MARL_NAV_NATIVE='off',
                   MARL_NAV_CACHE_DIR=str(log.parent / (label + '_cache')),
                   PYTHONIOENCODING='utf-8')
        with log.open('w', encoding='utf-8') as output:
            python = EVIDENCE / 'venv/Scripts/python.exe'
            command = [str(python), str(Path(__file__).resolve()), 'test', '--label', label]
            if full:
                command.append('--full')
            print('START', label, flush=True)
            completed = subprocess.run(command, stdout=output, stderr=subprocess.STDOUT, env=env)
            exit_code = max(exit_code, completed.returncode)
            print('FINISH', label, completed.returncode, flush=True)
            summary = log.with_suffix('.json')
            if summary.exists():
                data = json.loads(summary.read_text(encoding='utf-8'))
                print(json.dumps({key: len(value) if isinstance(value, list) else value
                                  for key, value in data.items()}, ensure_ascii=False), flush=True)
    return exit_code


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('action', choices=('prepare', 'test', 'pipeline'))
    parser.add_argument('--label', default='integrated')
    parser.add_argument('--labels', nargs='+', default=['A', 'B', 'integrated'])
    parser.add_argument('--full', action='store_true')
    parser.add_argument('--evidence', type=Path, help='Separate evidence directory.')
    parser.add_argument('--include-module', action='append', default=[])
    args = parser.parse_args()
    if args.evidence:
        EVIDENCE = args.evidence.resolve()
    MODULES.extend(args.include_module)
    if args.action == 'prepare':
        prepare()
    elif args.action == 'test':
        sys.exit(tests(args.label, args.full))
    else:
        sys.exit(pipeline(args.labels, args.full))
