"""Five native presets on identical open-map geometry, static planning only."""
import argparse
from copy import deepcopy
import json
import os
from pathlib import Path
import statistics
import sys
import time
from unittest.mock import patch
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
os.environ['MARL_NAV_CACHE_DIR']='off'


def cases():
    import workbench_server as backend
    from interop.demo_defaults import fit_demo_area_defaults
    result={}
    for name in ('interop_recon','interop_containment','interop_patrol','interop_asl','interop_hold'):
        message,formation=backend.interop_inputs_for(name)
        message=fit_demo_area_defaults(message,[-1600,-1600,1600,1600])
        formation['constraints']=[]
        formation['meta']=dict(grid_bounds_m=[-1600,-1600,1600,1600],grid_cell_m=8,
            cell_size_m=1,enforce_platform_profiles=True,enforce_air_turns=True,
            motion_model='acceleration_limited')
        result[name]=dict(message=message,formation=formation)
    return result


def measure(data):
    from interop.message import parse_message
    from interop.scheduler import Planner
    from interop.routing import Router
    from interop.templates import decompose
    scenario=parse_message(deepcopy(data['message']),deepcopy(data['formation']))
    counts=dict(router_calls=0,main_route_calls=0,route_ms=0.0,astar_calls=0)
    route0,astar0=Router.route,Router._astar;depth=[0]
    def route(*a,**kw):
        counts['router_calls']+=1;outer=depth[0]==0;depth[0]+=1;start=time.perf_counter()
        try:return route0(*a,**kw)
        finally:
            depth[0]-=1
            if outer:counts['main_route_calls']+=1;counts['route_ms']+=(time.perf_counter()-start)*1000
    def astar(*a,**kw):counts['astar_calls']+=1;return astar0(*a,**kw)
    start=time.perf_counter()
    with patch.object(Router,'route',route),patch.object(Router,'_astar',astar):
        plan=Planner(scenario,objective='timeliness').plan()
    classes={}
    for assignment in plan.assignments:
        kind=scenario.platform_map[assignment.unit_id].platform_class
        classes[kind]=classes.get(kind,0)+1
    return dict(platforms=scenario.tasks[0].min_units,slots=len(decompose(scenario)),
        assigned=len(plan.assignments),unassigned=len(plan.unassigned),classes=classes,
        planning_ms=(time.perf_counter()-start)*1000,**counts)


def main():
    ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('--out',type=Path,required=True)
    ap.add_argument('--repeat',type=int,default=3)
    ap.add_argument('--source-root',type=Path,help='可选的原始代码与配置快照')
    ap.add_argument('--inputs',type=Path,help='可选的冻结输入 JSON')
    args=ap.parse_args()
    if args.source_root:sys.path.insert(0,str(args.source_root.resolve()))
    inputs=json.loads(args.inputs.read_text(encoding='utf8')) if args.inputs else cases();rows=[]
    args.out.parent.mkdir(parents=True,exist_ok=True)
    args.out.with_name(args.out.stem+'_inputs.json').write_text(json.dumps(inputs,ensure_ascii=False,indent=2),encoding='utf8')
    for name,data in inputs.items():
        measure(data)
        runs=[measure(data) for _ in range(args.repeat)]
        row=dict(case=name,**runs[-1],runs=runs)
        for key in ('planning_ms','route_ms'):row[key]=statistics.median(x[key] for x in runs)
        rows.append(row);print(json.dumps({k:v for k,v in row.items() if k!='runs'},ensure_ascii=False),flush=True)
        args.out.write_text(json.dumps(dict(repeat=args.repeat,geometry='open map, same preset footprints',results=rows),ensure_ascii=False,indent=2),encoding='utf8')


if __name__=='__main__':main()
