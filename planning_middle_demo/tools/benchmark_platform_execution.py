"""Run the five reduced default crews through native behavior and return logic.

Uses identical open-map geometry to the static comparison. Initial bodies are
separated near each task; task actions and adjudication parameters are intact.
"""
import argparse,json,os,sys,time
from copy import deepcopy
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
os.environ['MARL_NAV_CACHE_DIR']='off'
from tools.benchmark_platform_revision import cases
from interop.demo_defaults import TASK_FLEETS
from interop.message import parse_message,target_point
from interop.runtime import InteropPlanner,to_v2_dict,nav_from_scenario
from run_demo_v2 import simulate


def main():
    ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('--out',type=Path,required=True);ap.add_argument('--case');args=ap.parse_args()
    results=[]
    for name,data in cases().items():
        if args.case and args.case!=name:continue
        message,formation=deepcopy(data['message']),deepcopy(data['formation'])
        formation['meta']['map_scene_bounds']=[-1600,-1600,1600,1600]
        task=message['tasks'][0];counts=dict(TASK_FLEETS[task['task_type']]);center=target_point(task['target'])
        from interop.scheduler import Planner
        seed_plan=Planner(parse_message(message,formation)).plan()
        chosen={a.unit_id for a in seed_plan.assignments}
        selected=[];ground=0;air=0
        for unit in formation['formation']['units']:
            kind=unit['platform_class']
            if unit['unit_id'] not in chosen:continue
            counts[kind]-=1
            if kind in ('UGV','TANK'):
                unit['position']={'x':center[0]-80-(ground%3)*30,'y':center[1]-80+(ground//3)*35};ground+=1
            else:
                unit['position']={'x':center[0]-(400 if kind=='PLANE' else 100),'y':center[1]-120+air*50}
                unit['altitude_m']=350+air*30 if kind=='PLANE' else 60+(air%4)*10;air+=1
            unit['heading_rad']=0
            selected.append(unit)
        formation['formation']['units']=selected
        scenario=parse_message(message,formation);base=to_v2_dict(scenario,message,formation)
        begin=time.perf_counter()
        try:
            report,audit=simulate(base,motion='real',behavior=True,nav=nav_from_scenario(scenario),
                planner=InteropPlanner(scenario,data=base),max_ticks=3600)
            errors=[row.get('event',{}) for row in audit if row.get('event',{}).get('kind') in ('return_failed','route_failed','behavior_result')]
            result=dict(case=name,crew=len(selected),wall_s=time.perf_counter()-begin,
                all_succeeded=report['all_succeeded'],return_complete=report['return_complete'],
                termination=report['termination_reason'],makespan=report['makespan'],simulated_until_s=report['simulated_until_s'],
                jobs=report.get('jobs'),formation=report.get('formation'),events=errors[-12:])
        except Exception as error:
            import traceback
            result=dict(case=name,crew=len(selected),error=type(error).__name__+': '+str(error),trace=traceback.format_exc())
        results.append(result);print(json.dumps({k:v for k,v in result.items() if k not in ('events','jobs','trace')},ensure_ascii=False),flush=True)
        args.out.write_text(json.dumps(results,ensure_ascii=False,indent=2),encoding='utf8')

if __name__=='__main__':main()
