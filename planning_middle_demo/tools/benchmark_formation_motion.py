"""Reproducible before/after transit benchmark; writes only the requested JSON.

Run from the code directory:
  python tools/benchmark_formation_motion.py --out <result.json> --repeat 3
The disabled branch uses the original movement flow. Task inputs, assignment,
randomness, limits, and task decisions are identical between both branches.
"""
import argparse
from copy import deepcopy
import json
import math
import os
from pathlib import Path
import statistics
import sys
import time
from unittest.mock import patch

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
os.environ['MARL_NAV_CACHE_DIR']='off'
from interop.message import parse_message
from interop.runtime import InteropPlanner, to_v2_dict, nav_from_scenario
from interop.routing import Router
from city_nav import NavMap
from run_demo_v2 import simulate


def inputs(kind):
    classes=('UGV','QUAV','PLANE') if kind=='mixed' else (kind,)
    units=[];starts={}
    for cls in classes:
        base={'UGV':1,'QUAV':51,'PLANE':31}[cls]
        speed={'UGV':10,'QUAV':20,'PLANE':60}[cls]
        gap=80 if cls=='PLANE' else 10
        for i in range(3):
            uid=cls+str(i);starts[uid]=[-60+i*60,(len(units)//3-1)*40 if kind=='mixed' else 0]
            units.append(dict(unit_id=uid,robot_id=base+i,platform_class=cls,
                platform_type=cls.lower(),position=dict(x=-800-i*gap,y=-i*gap*.65),
                speed_mps=speed,endurance_s=1800 if cls=='QUAV' else 20000,
                heading_rad=0,altitude_m=350+30*i if cls=='PLANE' else 60 if cls=='QUAV' else 0,
                capabilities=dict(RCN=3,PTL=2,STK=1,HLD=2)))
    message=dict(schema_version='0.3',message_id='formation-benchmark',source='UPPER',
        issued_at='2026-12-01T00:00:00Z',tasks=[dict(task_id='RCN',task_type='T-RCN',priority=1,
        target=dict(area=[[-100,-100],[100,-100],[100,100],[-100,100]]),
        window=dict(start_s=0,end_s=1500),required_capabilities=dict(RCN=1),
        min_units=len(units),max_units=len(units),
        params=dict(duration_s=80,search_deadline_s=120,search_starts=starts,
                    sensor_radius_m=dict(ground=70,air=80),cell=20,coverage_target=.85))])
    formation=dict(formation=dict(formation_id='benchmark',units=units),constraints=[],
        meta=dict(cell_size_m=1,grid_cell_m=4,grid_margin_m=1.5,
                  grid_bounds_m=[-1800,-1200,1800,1200],enforce_platform_profiles=True,
                  enforce_air_turns=True,reuse_stable_plan=True,runtime_replan_period_s=60))
    return message,formation


def measure(kind, enabled):
    message,formation=inputs(kind)
    parsed=parse_message(deepcopy(message),deepcopy(formation))
    data=to_v2_dict(parsed,message,formation)
    planner=InteropPlanner(parsed,data=data)
    nav=nav_from_scenario(parsed)
    counts=dict(router_calls=0,main_route_calls=0,route_ms=0.0,astar_calls=0,nav_searches=0)
    distance=[0.0];fleet_ref=[]
    old_route=Router.route;old_astar=Router._astar;old_nav=NavMap.plan
    route_depth=[0]
    def route(*a,**kw):
        counts['router_calls']+=1
        outer=route_depth[0]==0;route_depth[0]+=1;begin=time.perf_counter()
        try:return old_route(*a,**kw)
        finally:
            route_depth[0]-=1
            if outer:
                counts['main_route_calls']+=1
                counts['route_ms']+=(time.perf_counter()-begin)*1000
    def astar(*a,**kw):counts['astar_calls']+=1;return old_astar(*a,**kw)
    def plan(*a,**kw):counts['nav_searches']+=1;return old_nav(*a,**kw)
    def record(pid,t,dt,phase,before,after,command):distance[0]+=math.dist(before[:3],after[:3])
    def attach(core,fleet,now):
        if not fleet_ref:fleet_ref.append(fleet);fleet.motion_recorder=record
    start=time.perf_counter()
    with patch.object(Router,'route',route),patch.object(Router,'_astar',astar),patch.object(NavMap,'plan',plan):
        report,audit=simulate(data,motion='real',behavior=True,nav=nav,planner=planner,
                              max_ticks=1800,before_tick=attach,formation=enabled)
    elapsed=time.perf_counter()-start
    planning=sum(v['plan']['metrics']['plan_latency_ms'] for v in planner.plan_history)
    results=[r['event'] for r in audit if r.get('kind')=='behavior_event' and
             r.get('event',{}).get('kind')=='report_sent']
    return dict(case=kind,enabled=enabled,wall_s=elapsed,planning_ms=planning,
        path_m=distance[0],task_end_s=report['makespan'],total_sim_s=report['simulated_until_s'],
        all_succeeded=report['all_succeeded'],return_complete=report['return_complete'],
        termination=report['termination_reason'],formation=report['formation'],
        return_errors={p:s.get('reason') for p,s in report.get('returns',{}).items() if s.get('status')=='failed'},
        task_results=[{k:e[k] for k in ('overall','coverage','termination') if k in e} for e in results],**counts)


def main():
    ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('--out',type=Path,required=True)
    ap.add_argument('--repeat',type=int,default=3);ap.add_argument('--cases',default='UGV,QUAV,PLANE,mixed')
    ap.add_argument('--warmup',type=int,default=1)
    args=ap.parse_args();rows=[]
    if args.repeat<1 or args.warmup<0:ap.error('repeat >= 1, warmup >= 0')
    for kind in args.cases.split(','):
        for _ in range(args.warmup):
            for enabled in (False,True):measure(kind,enabled)
        paired={False:[],True:[]}
        for i in range(args.repeat):
            for enabled in ((False,True) if i%2==0 else (True,False)):
                paired[enabled].append(measure(kind,enabled))
        for enabled in (False,True):
            runs=paired[enabled]
            row=dict(runs[-1]);row['runs']=runs
            for key in ('wall_s','planning_ms','route_ms','path_m','total_sim_s'):
                row[key]=statistics.median(r[key] for r in runs)
            rows.append(row);print(json.dumps({k:v for k,v in row.items() if k!='runs'},ensure_ascii=False),flush=True)
    args.out.parent.mkdir(parents=True,exist_ok=True)
    args.out.write_text(json.dumps(dict(repeat=args.repeat,warmup=args.warmup,results=rows),ensure_ascii=False,indent=2),encoding='utf8')


if __name__=='__main__':main()
