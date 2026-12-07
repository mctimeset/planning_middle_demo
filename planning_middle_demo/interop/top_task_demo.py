"""Assemble a fictional local replay from a top-level JSON message.

Template defaults remain owned by the existing editor scenario files. This
adapter changes data representation and scene placement, not planner rules.
The resulting request always uses the local simulator without a platform link.
"""
from copy import deepcopy
import json
import math
import threading
_DEPLOYED={}
_DEPLOY_LOCK=threading.Lock()
from pathlib import Path

from .console_api import parse_top_task, top_task_object, _polygon_centroid
from .errors import WireError
from .geometry import point_in_polygon
from .message import parse_message
from .platform_protocol import PlatformLinkConfig

ROOT = Path(__file__).resolve().parents[1]


def _load(name):
    return json.loads((ROOT / 'interop' / 'scenarios' / name).read_text('utf-8-sig'))


def _xy(value):
    if isinstance(value, dict):
        return [float(value['x']), float(value['y'])]
    return [float(value[0]), float(value[1])]


def _region(task):
    """Template region or an envelope of the template's point geometry."""
    target = task['target']
    for key in ('area', 'defense_area', 'patrol_area', 'sector'):
        if key in target:
            raw = target[key]
            return [_xy(p) for p in (raw.get('polygon') if isinstance(raw, dict) else raw)]
    center = _xy(next(iter(target.values())))
    params = task['params']
    points = [center]
    for row in params.get('positions') or []:
        points.append(_xy(row['point']))
    for key in ('staging_center', 'assessment_post', 'withdraw_point'):
        if isinstance(params.get(key), (list, tuple, dict)):
            points.append(_xy(params[key]))
    radius = max([math.dist(center, point) for point in points] +
                 [float(params.get('objective_radius', params.get('observation_ring_m', 1)))])
    return [[center[0]-radius, center[1]-radius], [center[0]+radius, center[1]-radius],
            [center[0]+radius, center[1]+radius], [center[0]-radius, center[1]+radius]]




def _center(points):
    return _polygon_centroid([dict(x=p[0], y=p[1]) for p in points])








def _validate_map_geometry(task, geometry, map_id):
    from map_coordinates import validate_message
    validate_message({"tasks":[task]},geometry["bounds"])


def prepare_formation(formation, map_id, *, place_default=False):
    """Load native geometry; choose legal home nodes only for default rosters."""
    from .urban_maps import apply_map_to_formation
    formation, geometry = apply_map_to_formation(formation, map_id, place_fleet=False)
    if place_default:
        from .mesh_maps import deploy_fleet
        from .urban_maps import load_map
        key=(map_id,formation['meta']['map_sha256'],tuple((u['robot_id'],u['platform_class']) for u in formation['formation']['units']))
        with _DEPLOY_LOCK:
            if key not in _DEPLOYED:
                heights=[u.get('altitude_m',0) for u in formation['formation']['units']]
                for unit in formation['formation']['units']:unit['altitude_m']=0
                placement_doc=dict(load_map(map_id))
                placement_doc['nodes']=sorted(placement_doc.get('nodes',[]),key=lambda p:(p[0]+160)**2+(p[1]+160)**2)[:512]
                deploy_fleet(formation,placement_doc)
                for unit,height in zip(formation['formation']['units'],heights):unit['altitude_m']=height
                _DEPLOYED[key]=({u['robot_id']:deepcopy(u['position']) for u in formation['formation']['units']},deepcopy(formation['meta']['mesh_deployment']))
            positions,record=_DEPLOYED[key]
            for unit in formation['formation']['units']:unit['position']=deepcopy(positions[unit['robot_id']])
            formation['meta']['mesh_deployment']=deepcopy(record)
    formation.setdefault('meta',{})['interface_world_coordinates']=True
    return formation, geometry


def build_demo_input(payload, config=None):
    from .workbench_defaults import load_defaults
    from .urban_maps import _map_items, apply_map_to_formation, MAP_IDS
    from .demo_defaults import platform_runtime_inputs
    from .zkk_command_edit import build_task, type_mapping
    from types import SimpleNamespace
    from workbench_task_editor import TASK_DEMO_FILES
    from map_coordinates import validate_message, STANDARD
    envelope=deepcopy(top_task_object(payload));config=config or PlatformLinkConfig.load()
    top=parse_top_task(envelope,config);defaults=load_defaults()
    options=envelope.get('demo_options',{})
    if not isinstance(options,dict) or set(options)-{'map_id','max_ticks','coordinate_mode'}:raise WireError('demo_options 字段无效')
    if options.get('coordinate_mode') not in (None,'scene','map_world'):raise WireError('坐标直接使用地图世界值')
    map_id=options.get('map_id',defaults['default_map'])
    if map_id not in MAP_IDS:raise WireError('请选择已登记的米制地图')
    geometry=_map_items(map_id)
    validate_message({'tasks':[{'task_id':top.goal_id,'target':{'area':top.area_points}}]},geometry['bounds'])
    template=TASK_DEMO_FILES[top.task_type];message=_load(template+'.message.json')
    formation=deepcopy(envelope.get('formation')) if 'formation' in envelope else _load(template+'.formation.json')
    message,formation=platform_runtime_inputs(message,formation)
    root=formation['formation'];root['team_id']=top.team_id
    for unit in root['units']:
        if unit.get('team_id',top.team_id)!=top.team_id:raise WireError('平台 team_id 与顶级任务不一致')
        unit['team_id']=top.team_id
    supplied='formation' in envelope
    formation,geometry=prepare_formation(formation,map_id,place_default=not supplied)
    root=formation['formation']
    polygon=[[a['x'],a['y'],a.get('z',0)] for a in top.area_points]
    center=_polygon_centroid(top.area_points);z=sum(a['z'] for a in top.area_points)/len(top.area_points)
    # Generate task-specific stations in the received region, without altering it.
    command_type={'T-RCN':1,'T-PTL':2,'T-ASL':5,'T-HLD':3,'T-SEC':4}[top.task_type]
    mapping=dict(type_mapping(config,command_type))
    mapping["duration_s"]=config.get("goal_type_map.%d.duration_s"%top.goal_type,mapping["duration_s"])
    command=SimpleNamespace(battle_id=top.battle_id,team_id=top.team_id,text=top.goal_name,
        index=2,command_type=command_type,command_ids=[],params={})
    original=message['tasks'][0]
    counts=original.get('params',{}).get('platform_mix',{}).get('counts',{})
    selected=[]
    for kind,count in counts.items():selected.extend([u for u in root['units'] if u['platform_class']==kind][:count])
    selected=selected or root['units'][:original['min_units']]
    task=build_task(mapping,top.goal_id,dict(point=[center[0],center[1],z],region=polygon),
        selected,command,None,message['tasks'][0])
    original=message['tasks'][0]
    task['min_units']=original['min_units'];task['max_units']=original['max_units']
    task['params'].pop('_zkk_command',None)
    if 'min_key_point_coverage' in original.get('params',{}):task['params']['min_key_point_coverage']=original['params']['min_key_point_coverage']
    if original.get('params',{}).get('platform_mix'):task['params']['platform_mix']=deepcopy(original['params']['platform_mix'])
    if top.task_type in ('T-SEC','T-RCN','T-PTL'):
        task['target']={next(iter(original['target'])):polygon}
    message.update(message_id='zkk-'+top.goal_id,source='UPPER',issued_at=top.received_at,
        tasks=[task],console=top.to_dict())
    validate_message(message,geometry['bounds'])
    parsed=parse_message(message,formation)
    ticks=options.get('max_ticks',defaults['default_max_ticks'])
    if type(ticks) is not int or not 10<=ticks<=7200:raise WireError('max_ticks 必须为10～7200的整数')
    report=dict(format='top-task-local-demo/v1',template=template,coordinate_mode='map_world',
        coordinate_system=dict(STANDARD),original_area_points=deepcopy(top.area_points),
        local_area_points=polygon,source_center=center,local_center=center,scale=1.0,
        map=dict(id=map_id,scene_bounds=geometry['bounds']),formation_source='request' if 'formation' in envelope else 'matching_demo_template')
    message.setdefault('_meta',{})['top_task_demo']=dict(original_payload=envelope,adaptation=report)
    request=dict(scenario='zkk_task',mode='normal',motion='real',avoid=True,behavior=True,
        max_ticks=ticks,objective=defaults['default_objective'],effect_kind='damage',planner='interop',
        map_id=map_id,randomize_tasks=False,task_seed=1,reseed_on_run=False,live=False,ground_road_mode='free')
    return dict(top_task=top.to_dict(),message=message,formation=formation,request=request,adaptation=report,
        input_contract=dict(schema_version=parsed.schema_version,tasks=1,platforms=len(parsed.platforms),task_type=top.task_type))
