"""Compare static body-checked bends with a previous source snapshot.

Both algorithms use the current canonical dimensions and legal selected speed,
isolating curve generation from the simultaneous parameter revision.
"""
import argparse
import importlib.util
import json
import math
from pathlib import Path
import sys
from types import SimpleNamespace
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from behavior_runtime import AgentState
from continuous_motion import advance, segment_checker
from interop.model import Scenario
from interop.routing import Router
from interop.platform_profiles import planning_for
from vehicle_kinematics import clamp_angle


def module(name,path):
    spec=importlib.util.spec_from_file_location(name,path)
    value=importlib.util.module_from_spec(spec);sys.modules[name]=value;spec.loader.exec_module(value)
    return value


def run(kind,router_type,engine):
    obstacle=dict(type='no_go',applies_to='ground',area=dict(polygon=[[-25,-30],[25,-30],[25,30],[-25,30]]))
    scene=Scenario('bend',[],[],constraints=[obstacle],meta=dict(grid_bounds_m=[-250,-200,250,200],
        grid_cell_m=2,enforce_platform_profiles=True))
    router=router_type(scene,[])
    agent=AgentState(kind,-150,0,kind=kind,speed=planning_for(kind)['planning_speed_mps'])
    path=router.route((-150,0),(150,0),platform=agent).path
    agent.path=path;agent.target=path[-1];agent.follow=SimpleNamespace(index=1,done=False)
    agent.yaw=math.atan2(path[1][1]-path[0][1],path[1][0]-path[0][0])
    free=segment_checker(router,agent)
    stops=pivots=0;max_step=max_yaw=0.0;violations=0;trajectory=[]
    for tick in range(12000):
        before=(agent.x,agent.y,agent.yaw,agent.ground_v)
        engine(agent,.1,agent.speed,free)
        after=(agent.x,agent.y,agent.yaw,agent.ground_v)
        moved=math.dist(before[:2],after[:2]);angle=abs(clamp_angle(after[2]-before[2]))
        max_step=max(max_step,moved);max_yaw=max(max_yaw,angle)
        if not router.profile_segment_free(before[:2],after[:2],agent,0,0):violations+=1
        if agent.odometer>5 and math.dist(after[:2],path[-1])>5:
            stops+=before[3]>.05 and after[3]<.05
            pivots+=moved<1e-6 and angle>1e-5
        trajectory.append([round(tick*.1,2),*after])
        if agent.follow.done:break
    return dict(completed=agent.follow.done,midroute_stops=stops,stationary_turn_ticks=pivots,
        simulated_s=(tick+1)*.1,path_m=agent.odometer,max_step_m=max_step,
        max_yaw_step_rad=max_yaw,clearance_violations=violations,route=path,trajectory=trajectory)


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--baseline-root',type=Path,required=True)
    p.add_argument('--out',type=Path,required=True);args=p.parse_args()
    old_router=module('interop._routing_before',args.baseline_root/'interop/routing.py').Router
    old_engine=module('_continuous_before',args.baseline_root/'continuous_motion.py').advance
    rows={kind:dict(before=run(kind,old_router,old_engine),after=run(kind,Router,advance)) for kind in ('UGV','TANK')}
    args.out.write_text(json.dumps(rows,ensure_ascii=False,indent=2),encoding='utf8')
    print(json.dumps({k:{stage:{x:y for x,y in v.items() if x not in ('route','trajectory')}
        for stage,v in stages.items()} for k,stages in rows.items()},ensure_ascii=False))


if __name__=='__main__':main()
