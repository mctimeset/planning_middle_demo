"""Reproducible four-class examples, kept outside the preset catalog."""
from copy import deepcopy
from datetime import datetime
from pathlib import Path
import json
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import workbench_server as server
from interop.message import parse_message
from interop.platform_profiles import planning_for
from interop.runtime import InteropPlanner,to_v2_dict,nav_from_scenario
from run_demo_v2 import simulate

PRESETS=('interop_patrol','interop_containment','interop_recon','interop_asl','interop_hold')
AREA=[[0,-300],[600,-300],[600,300],[0,300]]

def inputs(preset):
    message,formation=deepcopy(server.interop_inputs_for(preset))
    task=message['tasks'][0];message['tasks']=[task]
    for key in ('observation_targets','target_library'):message.pop(key,None)
    kind=task['task_type'];task['task_id']='VERIFY-'+kind[2:];task['description']='四类平台任务区域持续运动验收'
    task.update(min_units=4,max_units=4,window={'start_s':0,'end_s':2400})
    p=task['params'];p['platform_mix']=dict(mode='quota',classes=['UGV','TANK','PLANE','QUAV'],counts={k:1 for k in ('UGV','TANK','PLANE','QUAV')})
    p.update(enforce_platform_profiles=True,enforce_flight_envelope=True)
    for key in ('air_unit','start_units','scout_unit','assessor_unit','observation_target','tracking_target','_auto_search_points'):p.pop(key,None)
    positions=[(-350,-170),(-380,-220),(-410,80),(-360,160)]
    units=[]
    for cls,xy in zip(('UGV','TANK','PLANE','QUAV'),positions):
        unit=next(deepcopy(u) for u in formation['formation']['units'] if u['platform_class']==cls)
        unit.update(position={'x':xy[0],'y':xy[1]},heading_rad=0,status='READY',battery=100,speed_mps=planning_for(cls)['planning_speed_mps'],
                    altitude_m=300 if cls=='PLANE' else 60 if cls=='QUAV' else 0)
        units.append(unit)
    formation['formation']['units']=units
    formation['constraints']=[dict(constraint_id='APPROACH-BLOCK',type='no_go',applies_to='ground',
        area={'polygon':[[-90,-120],[-30,-120],[-30,120],[-90,120]]})]
    formation['meta']=dict(cell_size_m=1,grid_cell_m=2,grid_margin_m=1,map_id='source',
        grid_bounds_m=[-700.5,-700.5,1100.5,700.5],map_scene_bounds=[-700.5,-700.5,1100.5,700.5],
        enforce_platform_profiles=True,enforce_air_turns=True,motion_model='acceleration_limited')
    if kind=='T-PTL':
        task['target']={'patrol_area':deepcopy(AREA)};p.update(cycles=1,duration_s=120,sensor_radius_m={'ground':80,'air':180})
    elif kind=='T-RCN':
        task['target']={'area':deepcopy(AREA)};p.update(search_points=[[150,-150],[450,-150],[150,150],[450,150]],
            duration_s=120,cell=30,search_deadline_s=1000,coverage_target=.6,sensor_radius_m={'ground':80,'air':150},
            wait_for_all_arrivals=True)
    elif kind=='T-SEC':
        task['target']={'defense_area':deepcopy(AREA)};p.update(roles=dict(boundary=2,gate=0,intercept=0,reserve=0,air=2),
            gates=[dict(gate_id='G1',point=[300,-300],width=20,direction=[0,1])],intruders=[],sensor_radius_m=1200,hold_duration_s=70,air_orbit_radius_m=120,
            assembly_point=[-250,0],intercept_post=[300,0],air_altitude_m=60)
    elif kind=='T-HLD':
        task['target']={'key_point':[300,0]};p.update(roles=dict(post=2,reserve=0,support=0,relay=0,air=2),
            positions=[dict(id='P1',point=[270,-50],facing_deg=0,min_units=1),dict(id='P2',point=[270,50],facing_deg=0,min_units=1)],
            min_on_post=2,hold_duration_s=90,sensor_radius_m=1200,observation_ring_m=160,air_orbit_radius_m=120,
            patrol_enabled=False,patrol_radius_m=0,relief={'interval_s':0,'relief_cycles':0},
            assembly_point=[-250,0],enemy_events=[dict(t_s=20,kind='probe',direction='N')],
            counter_attack={'authorized':True,'max_range_m':1200,'allowed_in_position':True},
            withdraw={'allowed':True,'route':[[300,0],[-250,0]],'deadline_s':180})
    else:
        task['target']={'point':[300,0]};p.update(staging_center=[150,0],staging_radius=45,objective_radius=35,
            observe_radius=180,assessment_post=[300,140],assessment_delay=8,confirmation_deadline=500,
            execute_deadline=1200,attack_window=[0,1400],withdraw_point=[-250,0],withdraw_deadline=220,
            required_level=1,payload_required=1)
    request=server.validate_config(dict(scenario='interop_campus_motion20',map_id='source',planner='interop',max_ticks=2200,
        avoid=True,behavior=True,randomize_tasks=False,reseed_on_run=False,objective='makespan'))
    return message,formation,request

def trial(preset):
    message,formation,request=inputs(preset);scene=parse_message(message,formation)
    data=to_v2_dict(scene,message,formation);planner=InteropPlanner(scene,data=data)
    nav=nav_from_scenario(scene)
    report,audit=simulate(data,planner=planner,max_ticks=request['max_ticks'],motion='real',avoid=True,behavior=True,nav=nav)
    failures=[row for row in audit if row.get('kind')=='job_failed' or row.get('event',{}).get('kind') in ('motion_constraint_failed','route_failed')]
    return report,audit,failures

def export(preset):
    message,formation,request=inputs(preset)
    name=datetime.now().strftime('workbench_%Y%m%d_%H%M%S_%f')+'_'+message['tasks'][0]['task_type'][2:]+'_continuous'
    out=server.OUTPUTS/name;out.mkdir(parents=True,exist_ok=False)
    for filename,value in [('request.json',request),('desktop_input.json',dict(request=request,message=message,formation=formation))]:
        (out/filename).write_text(json.dumps(value,ensure_ascii=False,indent=2),encoding='utf8')
    server.run_worker(out)
    return out,server.read_json(out/'report.json')

if __name__=='__main__':
    export_mode='--export' in sys.argv
    selected=[p for p in PRESETS if p in sys.argv] or PRESETS
    for preset in selected:
        if export_mode:
            path,report=export(preset);print(path.name,report['all_succeeded'],report['return_complete'],flush=True)
        else:
            report,audit,failures=trial(preset)
            print(preset,json.dumps(dict(success=report['all_succeeded'],returned=report['return_complete'],end=report['simulated_until_s'],failures=failures[-3:]),ensure_ascii=False),flush=True)
