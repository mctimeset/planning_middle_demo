"""Drive identical actual-motion fixtures and frozen workbench inputs on A/B/I."""
import argparse
import contextlib
import hashlib
import importlib.util
import io
import json
import math
import os
from pathlib import Path
import random
import shutil
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / '.work/integration_20261211'
SOURCE = Path('D:/Desktop/tactical-route-control-20261209/.work/multitask_head_20261210')


def save(path, data):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(data, ensure_ascii=False, indent=2, default=str), encoding='utf-8')


def code_root(label):
    return ROOT if label == 'integrated' else OUT / 'sources' / label


def helper(name, source):
    target = OUT / 'helpers' / (name + '.py')
    target.parent.mkdir(parents=True, exist_ok=True)
    if not target.exists():
        shutil.copy2(source, target)
    spec = importlib.util.spec_from_file_location(name, target)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def fixtures(label, output=None):
    directory = Path(output).resolve() if output else OUT/'fixtures'/label
    if output and directory.exists():
        raise FileExistsError('Choose a new fixture output directory: ' + str(directory))
    random.seed(20261211)
    sys.path.insert(0, str(code_root(label) / 'planning_middle_demo'))
    import behavior_runtime
    runners = []
    original = behavior_runtime.BehaviorRunner.__init__

    def capture(self, *args, **kwargs):
        if args[1].kind == 'blockade':
            args[1].set_platform_caps(kwargs.get('caps') or {})
        original(self, *args, **kwargs)
        runners.append(self)
    behavior_runtime.BehaviorRunner.__init__ = capture
    air = helper('canonical_air', OUT/'sources/A/planning_middle_demo/tests/test_air_replay_deconfliction.py')
    quad = helper('canonical_quad', OUT/'sources/B/planning_middle_demo/tools/benchmark_quad_spacing.py')
    containment = helper('canonical_containment', OUT/'sources/A/planning_middle_demo/tools/verify_containment_layering.py')
    refs = json.loads((OUT/'baseline.json').read_text(encoding='utf-8'))['refs']
    source_ref = (subprocess.check_output(['git','rev-parse','HEAD'],cwd=ROOT,text=True).strip()
                  if label == 'integrated' else refs[label])
    result = dict(label=label, seed=20261211, code_root=str(code_root(label)),source_ref=source_ref)
    behavior, runner, tracks = air.FixedWingReplayTests()._orbit_replay(150)
    start = 60
    planar = {pid: [p[:2] for p in points] for pid, points in tracks.items()}
    result['fixed_wing'] = dict(
        min_horizontal_stable_m=air._min_separation(tracks['plane_a'], tracks['plane_b'], start),
        min_3d_m=min(math.dist(a,b) for a,b in zip(tracks['plane_a'],tracks['plane_b'])),
        stable_simultaneous_crossings=air._simultaneous_crossings(planar['plane_a'][start:],planar['plane_b'][start:]),
        self_crossings={pid: air._self_crossings(points) for pid,points in planar.items()},
        reverse_legs={pid: air._reverse_legs(points) for pid,points in planar.items()},
        expected_horizontal_m=air._safety_separation())
    save(directory/'fixed_wing_tracks.json', tracks)
    quad_result = quad.measure()
    save(directory/'quad_tracks.json', quad_result.pop('samples'))
    result['quad'] = quad_result
    with contextlib.redirect_stdout(io.StringIO()):
        try:
            result['containment_script'] = containment.main()
        except Exception as error:
            result['containment_script_error'] = repr(error)
    runner = runners[-1]
    behavior = runner.behavior
    save(directory/'containment_tracks.json', runner.samples)
    save(directory/'containment_events.json', behavior.history)
    ring = [math.dist(row['agents']['p7'][:2], getattr(behavior,'air_orbit_center',behavior.center))
            for row in runner.samples]
    result['containment_actual'] = dict(
        air_radius_min_m=min(ring), air_radius_final_m=ring[-1],
        air_travel_m=runner.agents['p7'].odometer,
        expected_radius_m=behavior.air_orbit_radius_m,
        envelope_radius_m=getattr(behavior,'area_envelope_radius_m',None),
        control_s=getattr(behavior,'control_established_at',None),
        target_states=[dict(id=getattr(x,'id',None), appeared=x.appeared,state=x.state) for x in behavior.targets])
    from interop.runtime import nav_from_scenario, InteropPlanner, to_v2_dict
    from interop.message import parse_message
    from run_demo_v2 import simulate
    tasks = []
    for task_id, point, slots, deps in (
            ('A1',(10,0),1,()),('A2',(20,0),1,()),('A3',(30,0),1,()),
            ('B1',(10,100),2,('A1','A2','A3')),('B2',(30,100),2,('A1','A2','A3'))):
        tasks.append(dict(task_id=task_id,task_type='T-PTL',priority=1,
                          target={'point':list(point)},window={'start_s':0,'end_s':600},
                          required_capabilities={'PTL':1},min_units=slots,max_units=slots,
                          params=dict(duration_s=10,slots=slots),depends_on=list(deps)))
    units = [dict(unit_id='U%d'%index,platform_type='ifv',platform_class='UGV',robot_id=index,
                  capabilities={'RCN':2,'STK':1,'PTL':2,'HLD':2},
                  position=dict(x=(index-1)*4,y=-20),altitude_m=0.,vertical_speed_mps=0.,
                  heading_rad=0.,speed_mps=3.,endurance_s=21600.,status='READY')
             for index in range(1,6)]
    formation = dict(formation=dict(formation_id='F-WAVE',units=units),constraints=[],
                     meta=dict(cell_size_m=1.,plan_id='P-WAVE',grid_bounds_m=[-100,-100,200,200]))
    message = dict(schema_version='0.3',message_id='MSG-WAVE',issued_at='2026-12-10T00:00:00Z',
                   source='UPPER',tasks=tasks)
    scene = parse_message(message, formation)
    data = to_v2_dict(scene, message, formation)
    data['K'] = 1
    planner = InteropPlanner(scene, objective='makespan', data=data)
    positions = []
    def record(core, fleet, now):
        positions.append(dict(t=now, agents={pid:list(state['pos']) for pid,state in fleet.platforms.items()}))
    report, audit = simulate(data, mode='normal', motion='real', behavior=True,
                                  avoid=True, nav=nav_from_scenario(scene),
                                  planner=planner,K=1,max_ticks=600,after_tick=record)
    save(directory/'waves_tracks.json', positions)
    save(directory/'waves_report.json', report)
    save(directory/'waves_audit.json', audit)
    save(directory/'waves_message.json', message)
    save(directory/'waves_formation.json', formation)
    first = {pid for row in audit if row.get('kind')=='job_dispatched'
             and row.get('job_id') in ('A1','A2','A3') for pid in row.get('pids',[])}
    second = {pid for row in audit if row.get('kind')=='job_dispatched'
              and row.get('job_id') in ('B1','B2') for pid in row.get('pids',[])}
    dispatch_s = {}
    for row in audit:
        if row.get('kind')=='job_dispatched':
            dispatch_s.setdefault(row['job_id'],[]).append(row['sim_s'])
    result['waves_actual'] = dict(
        all_succeeded=report.get('all_succeeded'),done=report.get('done'),
        jobs=[dict(id=j['job_id'],status=j['status']) for j in report['jobs']],
        waves=report.get('waves'),transfers=report.get('wave_transfers'),
        reused_pids=sorted(first & second),dispatch_s=dispatch_s,
        first_terminal_s=[row['sim_s'] for row in audit if row.get('job_id') in ('A1','A2','A3')
                          and row.get('kind') in ('job_succeeded','job_failed')],
        formation_events=[row for row in audit
                          if str((row.get('event') or {}).get('kind','')).startswith('formation_')],
        recorded_seconds=len(positions))
    save(directory/'metrics.json', result)
    print(json.dumps(result, ensure_ascii=False), flush=True)


def pipeline(labels, worker=False):
    exit_code = 0
    if worker:
        frozen = OUT/'frozen_input'
        frozen.mkdir(parents=True, exist_ok=True)
        for name in ('request.json','input_message.json','input_formation.json'):
            target = frozen/name
            if not target.exists():
                shutil.copy2(SOURCE/name,target)
        save(frozen/'sha256.json', {p.name:hashlib.sha256(p.read_bytes()).hexdigest()
                                  for p in frozen.glob('*.json') if p.name!='sha256.json'})
    for label in labels:
        directory = OUT/('runs' if worker else 'fixtures')/label
        directory.parent.mkdir(parents=True, exist_ok=True)
        log = directory.parent/(label+'.log')
        env = dict(os.environ,PYTHONHASHSEED='20261211',PYTHONIOENCODING='utf-8',
                   MARL_NAV_NATIVE='off',MARL_NAV_CACHE_DIR=str(directory/'navigation_cache'))
        if worker:
            command = [sys.executable,str(ROOT/'planning_middle_demo/tools/benchmark_multitask_runtime.py'),
                       '--code-root',str(code_root(label)), '--source',str(frozen),'--out',str(directory)]
        else:
            command = [sys.executable,str(Path(__file__).resolve()),'fixture','--label',label]
        print('START',label,'worker' if worker else 'fixtures',flush=True)
        with log.open('w',encoding='utf-8') as stream:
            completed = subprocess.run(command,stdout=stream,stderr=subprocess.STDOUT,env=env)
        exit_code = max(exit_code,completed.returncode)
        print('FINISH',label,completed.returncode,str(log),flush=True)
    return exit_code


if __name__ == '__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('action',choices=('fixture','pipeline','workers'))
    parser.add_argument('--label',default='integrated')
    parser.add_argument('--labels',nargs='+',default=['A','B','integrated'])
    parser.add_argument('--out',help='Separate fixture output directory; existing evidence is preserved.')
    args=parser.parse_args()
    if args.action=='fixture':
        fixtures(args.label,args.out)
    else:
        sys.exit(pipeline(args.labels,worker=args.action=='workers'))
