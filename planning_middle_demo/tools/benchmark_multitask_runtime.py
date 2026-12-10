"""Run the real workbench worker, with the same low-overhead sampler on both sides."""
import argparse
import collections
import hashlib
import json
import os
from pathlib import Path
import sys
import threading
import time

parser=argparse.ArgumentParser()
parser.add_argument('--code-root',default=str(Path(__file__).resolve().parents[2]))
parser.add_argument('--source',required=True)
parser.add_argument('--out',required=True)
parser.add_argument('--fresh',action='store_true')
parser.add_argument('--cache-dir')
args=parser.parse_args()
code=Path(args.code_root).resolve()
source=Path(args.source).resolve()
out=Path(args.out).resolve()
out.mkdir(parents=True,exist_ok=False)
os.environ['MARL_NAV_CACHE_DIR']=str(Path(args.cache_dir).resolve() if args.cache_dir else out/'navigation_cache')
sys.path.insert(0,str(code/'planning_middle_demo'))
request=json.loads((source/'request.json').read_text(encoding='utf-8'))
request['reseed_on_run']=False
if not args.fresh:
    request['randomize_tasks']=False
    desktop=dict(request=request,
        message=json.loads((source/'input_message.json').read_text(encoding='utf-8')),
        formation=json.loads((source/'input_formation.json').read_text(encoding='utf-8')))
    (out/'desktop_input.json').write_text(json.dumps(desktop,ensure_ascii=False),encoding='utf-8')
(out/'request.json').write_text(json.dumps(request,ensure_ascii=False),encoding='utf-8')
(out/'source_sha256.json').write_text(json.dumps({str(path.relative_to(code)):
    hashlib.sha256(path.read_bytes()).hexdigest()
    for path in (code/'planning_middle_demo').rglob('*')
    if path.suffix in ('.py','.c') and not any(
        part in path.parts for part in ('outputs','__pycache__'))},indent=2),encoding='utf-8')

main_id=threading.get_ident()
finished=threading.Event()
self_counts=collections.Counter()
inclusive=collections.Counter()
samples=0
started=time.monotonic()
cpu_started=time.process_time()
def snapshot():
    value=dict(samples=samples,wall_s=time.monotonic()-started,
        self=self_counts.most_common(),inclusive=inclusive.most_common())
    (out/'sampling.json').write_text(json.dumps(value),encoding='utf-8')
def sample():
    global samples
    last=started
    while not finished.wait(.01):
        frame=sys._current_frames().get(main_id)
        chain=[]
        while frame:
            path=frame.f_code.co_filename
            chain.append(f'{Path(path).name}:{frame.f_code.co_name}:{frame.f_lineno}')
            frame=frame.f_back
        if chain:
            samples+=1
            self_counts[chain[0]]+=1
            inclusive.update(set(chain))
        if time.monotonic()-last>=20:
            snapshot()
            print('SAMPLE',round(time.monotonic()-started,1),self_counts.most_common(5),flush=True)
            last=time.monotonic()
sampler=threading.Thread(target=sample,daemon=True)
sampler.start()
try:
    from run_progress import RunProgress
    original_update=RunProgress.update
    original_tick=RunProgress.tick
    def update(self,stage,**fields):
        if self.data['stage']!=stage:
            print('STAGE',stage,round(time.monotonic()-started,3),flush=True)
        return original_update(self,stage,**fields)
    def tick(self,core,fleet,now):
        if now%100==0:
            print('TICK',now,round(time.monotonic()-started,2),flush=True)
            state=dict(sim_s=now,jobs={job.job_id:dict(status=job.status,
                progress=job.progress,work=job.work,attempts=job.attempts)
                for job in core.jobs.values()},returns=fleet.return_state,
                route_failures=[row for row in core.audit
                    if (row.get('event') or {}).get('kind')=='route_failed'][-5:])
            state['failures']=[row for row in core.audit if row['kind']=='job_failed'
                or (row.get('event') or {}).get('kind')=='withdraw_timeout']
            state['behaviors']={}
            for job_id,job in fleet.jobs.items():
                runner=job.get('bh_runner')
                if runner is None:continue
                behavior=runner.behavior
                state['behaviors'][job_id]=dict(phase=behavior.phase,
                    cycles=getattr(behavior,'cycles',None),
                    agents={pid:dict(pos=[agent.x,agent.y,agent.z],
                        target=agent.target,path_points=len(agent.path or []),
                        next_index=getattr(agent.follow,'index',None),
                        speed=getattr(agent,'ground_v',None))
                        for pid,agent in runner.agents.items()})
            (out/'runtime_state.json').write_text(
                json.dumps(state,ensure_ascii=False,default=str),encoding='utf-8')
        return original_tick(self,core,fleet,now)
    RunProgress.update=update
    RunProgress.tick=tick
    from workbench_server import run_worker
    run_worker(out)
    elapsed=time.monotonic()-started
    cpu=time.process_time()-cpu_started
    report=json.loads((out/'report.json').read_text(encoding='utf-8'))
    progress=json.loads((out/'progress.json').read_text(encoding='utf-8'))
    metrics=dict(code_root=str(code),source=str(source),fresh=args.fresh,
        wall_s=elapsed,cpu_s=cpu,stage_times_s=progress['stage_times_s'],
        first_plan_available_s=progress.get('first_plan_available_s'),
        done=report['done'],all_succeeded=report['all_succeeded'],
        return_complete=report['return_complete'],end=report['simulated_until_s'],
        returns=collections.Counter(row['status'] for row in report['returns'].values()),
        chain_verification=report.get('chain_verification'),
        input_sha256={name:hashlib.sha256((out/name).read_bytes()).hexdigest()
                      for name in ('input_message.json','input_formation.json')})
    (out/'metrics.json').write_text(json.dumps(metrics,ensure_ascii=False,indent=2),encoding='utf-8')
    print('FINAL',json.dumps(metrics,ensure_ascii=False),flush=True)
finally:
    finished.set()
    sampler.join()
    snapshot()
