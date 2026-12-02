"""Replay a frozen workbench input without regenerating its random task."""
import argparse
import hashlib
import importlib.util
import json
from pathlib import Path
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))


def read(path):
    return json.loads(path.read_text(encoding='utf-8-sig'))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('mode', choices=['plan', 'behavior', 'simulate'])
    parser.add_argument('--input', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--baseline-dir', type=Path,
                        help='For plan mode, restore the two measured algorithms from a source snapshot.')
    parser.add_argument('--max-ticks', type=int, default=1200)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)

    def save(name, data):
        (args.output / name).write_text(
            json.dumps(data, ensure_ascii=False, indent=2), encoding='utf-8')

    from interop.message import parse_message
    from interop.scheduler import Planner
    if args.baseline_dir:
        if args.mode != 'plan':
            parser.error('--baseline-dir only applies to plan mode')
        from interop.routing import NoRouteError, Router
        for name, target, method in [('routing', Router, '_astar'),
                                      ('scheduler', Planner, '_evaluate_platform')]:
            module_name = 'interop._benchmark_before_' + name
            spec = importlib.util.spec_from_file_location(
                module_name, args.baseline_dir / (name + '.py'))
            module = importlib.util.module_from_spec(spec)
            sys.modules[module_name] = module
            spec.loader.exec_module(module)
            if name == 'routing':
                module.NoRouteError = NoRouteError
            setattr(target, method, getattr(getattr(module, target.__name__), method))
    save('algorithm_source.json', {
        name: hashlib.sha256((args.baseline_dir / (name + '.py')
              if args.baseline_dir else ROOT / 'interop' / (name + '.py')).read_bytes()).hexdigest()
        for name in ('routing', 'scheduler')})
    message = read(args.input / 'input_message.json')
    formation = read(args.input / 'input_formation.json')
    scenario = parse_message(message, formation)
    save('hashes.json', {str(path): hashlib.sha256(path.read_bytes()).hexdigest()
                        for path in [args.input / 'input_message.json',
                                     args.input / 'input_formation.json',
                                     ROOT / 'config/platform_planning_profiles.json']})
    if args.mode == 'plan':
        from interop.routing import Router
        original = Router.route
        queries = []

        def measured(router, start, goal, *a, **kw):
            started = time.perf_counter()
            row = dict(start=start, goal=goal, air=bool(a and a[0]))
            try:
                route = original(router, start, goal, *a, **kw)
                row['length_m'] = route.length_m
                return route
            except Exception as error:
                row['error'] = str(error)
                raise
            finally:
                row['wall_s'] = time.perf_counter() - started
                queries.append(row)

        Router.route = measured
        started = time.perf_counter()
        plan = Planner(scenario, objective='timeliness').plan()
        save('plan.json', plan.to_dict())
        save('queries.json', queries)
        save('summary.json', dict(wall_s=time.perf_counter() - started,
                                  metrics=plan.metrics.to_dict(),
                                  assignments=len(plan.assignments),
                                  unassigned=plan.unassigned))
    elif args.mode == 'behavior':
        from behaviors import make_behavior
        from behavior_runtime import BehaviorRunner
        from interop.runtime import nav_from_scenario
        saved = read(args.input / 'scenario.json')
        job = saved['jobs'][0]
        plan = read(args.input / 'planning_history.json')[0]
        plan = plan.get('plan', plan)
        assignments = plan['assignments']
        by_unit = {p.unit_id: p for p in scenario.platforms}
        selected = [by_unit[item['unit_id']] for item in assignments]
        pids = ['rover_%02d' % p.robot_id for p in selected]
        params = dict(job['_behavior'])
        params['search_starts'] = {
            pid: item['path'][-1] for pid, item in zip(pids, assignments)}
        params['search_limit_s'] = params['search_deadline_s']
        params['task_limit_s'] = job['window'][1]
        params['_planned_assignments'] = [
            dict(unit_id=pid, path=item['path']) for pid, item in zip(pids, assignments)]
        nav = nav_from_scenario(scenario)
        behavior = make_behavior(dict(job, type='recon', _behavior=params), nav, pids)
        caps = {pid: dict(can_climb=p.is_air, kind=p.platform_class,
                          start_z=p.altitude_m) for pid, p in zip(pids, selected)}
        behavior.set_platform_caps(caps)
        runner = BehaviorRunner(nav, behavior,
            {pid: [*p.position, p.heading_rad] for pid, p in zip(pids, selected)},
            speeds={pid: p.speed_mps for pid, p in zip(pids, selected)}, caps=caps,
            air_nav=getattr(nav, 'air_threat_nav', None))
        started = time.perf_counter()
        for tick in range(221):
            if runner.step():
                break
            if tick % 20 == 0:
                print('tick', tick, 'coverage', behavior.coverage(), flush=True)
        save('summary.json', dict(wall_s=time.perf_counter() - started,
            simulated_s=runner.time, result=behavior.result,
            agents={pid: dict(x=a.x, y=a.y, odometer=a.odometer)
                    for pid, a in runner.agents.items()}))
        save('events.json', runner.events)
        save('samples.json', runner.samples)
    else:
        from interop.runtime import InteropPlanner, nav_from_scenario, to_v2_dict
        from run_demo_v2 import simulate
        data = to_v2_dict(scenario, message, formation)
        planner = InteropPlanner(scenario, objective='makespan', data=data)
        started = time.perf_counter()
        def checkpoint(core, fleet, now):
            if now == 0 and planner.initial_plan is not None:
                save('initial_plan.json', planner.initial_plan.to_dict())
            if now % 60 == 0:
                progress = dict(sim_s=now, jobs=[dict(id=j.job_id,status=j.status)
                    for j in core.jobs.values()])
                save('progress.json', progress)
                print(json.dumps(progress, ensure_ascii=False), flush=True)
        report, audit = simulate(data, mode='normal', motion='real', avoid=True,
            behavior=True, max_ticks=args.max_ticks, planner=planner,
            nav=nav_from_scenario(scenario),
            after_tick=checkpoint)
        save('report.json', report)
        save('audit.json', audit)
        save('summary.json', dict(wall_s=time.perf_counter() - started,
            all_succeeded=report['all_succeeded'], jobs=report['jobs'],
            return_complete=report['return_complete']))
    summary = read(args.output / 'summary.json')
    if args.mode == 'simulate':
        summary['jobs'] = [dict(job_id=job['job_id'], status=job['status'],
                                attempts=job['attempts']) for job in summary['jobs']]
    elif args.mode == 'behavior' and summary['result']:
        summary['result'] = {k: v for k, v in summary['result'].items()
                             if k not in ('covered_cells', 'remaining_cells')}
    print(json.dumps(summary, ensure_ascii=False, indent=2), flush=True)


if __name__ == '__main__':
    main()
