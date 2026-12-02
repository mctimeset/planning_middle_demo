"""Publish the supplied four-platform reference and its explicit model settings.

Numeric JSON fields use two decimals. Exact conversion values are retained as
decimal strings in numeric_precision.internal_values and restored by loaders.
Run with --source <平台规划参数_标准化修订版.json>.
"""
import argparse
from copy import deepcopy
import hashlib
import json
import math
from decimal import Decimal, ROUND_HALF_UP
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def restore(payload):
    value = deepcopy(payload)
    for pointer, precise in value.pop('numeric_precision', {}).get('internal_values', {}).items():
        keys = pointer.split('/')
        node = value
        for key in keys[:-1]:
            node = node[int(key)] if isinstance(node, list) else node[key]
        key = int(keys[-1]) if isinstance(node, list) else keys[-1]
        node[key] = float(precise)
    return value


def publish(payload):
    value = deepcopy(payload)
    precise = {}
    def walk(node, path=''):
        if isinstance(node, dict):
            return {k: walk(v, path+'/'+k if path else k) for k,v in node.items()}
        if isinstance(node, list):
            return [walk(v, path+'/'+str(i)) for i,v in enumerate(node)]
        if type(node) is float:
            rounded = float(Decimal(str(node)).quantize(Decimal('.01'),rounding=ROUND_HALF_UP))
            if rounded != node:
                precise[path] = repr(node)
            return int(rounded) if rounded.is_integer() else rounded
        return node
    value = walk(value)
    value['numeric_precision'] = dict(display_decimal_places=2, internal_values=precise)
    return json.dumps(value, ensure_ascii=False, indent=2)+'\n'


def synchronize(source, planning_source=None):
    ref = restore(json.loads(source.read_text(encoding='utf-8-sig')))
    previous = restore(json.loads((ROOT/'config/platform_planning_profiles.json').read_text(encoding='utf8')))
    old = {p['platform_id']: p for p in previous['platforms']}
    ref['schema_version'] = '2.1.0'
    ref['parameter_policy']['precision'] = ('数值字段显示最多两位小数，整数直接显示；'
        'numeric_precision.internal_values保存内部计算原值的十进制字符串，运行时恢复原精度。')
    ref['parameter_policy']['runtime_model'] = ('runtime_model_defaults登记本项目运动与碰撞代理配置；'
        '基础资料未提供的数值继续保留null及其原状态。')
    settings = ref.setdefault('runtime_model_defaults', {})
    supplement_path = planning_source or ROOT/'config/platform_planning_summary.json'
    supplement = restore(json.loads(supplement_path.read_text(encoding='utf8'))) if supplement_path.exists() else None
    supplemental = {p['platform_id']: p for p in supplement['platforms']} if supplement else {}
    if supplement and set(supplemental) != {'UGV','MBT','FWUAV','QUAV'}:
        raise ValueError('规划汇总必须包含四类平台')
    if supplement:
        for item in supplement['platforms']:
            p,t,e=item['planning'],item['turning_rule'],item['envelope']
            for k in ('max_speed_mps','planning_speed_mps','max_acceleration_mps2','max_deceleration_mps2',
                      'min_turn_radius_ref_m','max_yaw_acceleration_rad_s2','max_lateral_acceleration_mps2',
                      'max_yaw_rate_rad_s','mission_time_budget_s','mission_path_budget_m'):
                if not math.isfinite(p[k]) or p[k]<=0:raise ValueError('规划参数必须是正数: '+k)
            if not 0<=p['max_reverse_speed_mps']<=p['max_speed_mps']:raise ValueError('倒车速度范围无效')
            if not 0<=t['min_continuous_speed_mps']<=p['planning_speed_mps']<=p['max_speed_mps']:raise ValueError('连续运动速度范围无效')
            if any(e[k]<=0 for k in ('length_m','width_m','height_m')):raise ValueError('碰撞体尺寸须为正数')
    if supplement:
        (ROOT/'config/platform_planning_summary.json').write_text(publish(supplement),encoding='utf8')
    profiles = []
    for platform in ref['platforms']:
        pid = platform['platform_id']; basic = platform['basic_parameters']; kin = platform['kinematic_parameters']
        profile = deepcopy(old[pid])
        profile.update(platform_name=platform['platform_name'], model=platform['model'],
                       manufacturer=platform['manufacturer'], platform_type=platform['platform_type'])
        profile.pop('note', None)
        defaults = settings.setdefault(pid, dict(planning=deepcopy(profile['planning']),
                         turning_rule=deepcopy(profile['turning_rule']), envelope=deepcopy(profile['envelope'])))
        defaults.setdefault('provenance', '沿用项目已配置的加减速、预算、安全余量和未公开参数的运动代理值。')
        planning = defaults['planning']; body = defaults['envelope']; turning = defaults['turning_rule']
        speed_record = kin.get('max_forward_speed', kin.get('max_horizontal_speed'))
        maximum = speed_record['value']
        planning['max_speed_mps'] = maximum
        planning['planning_speed_mps'] = min(planning['planning_speed_mps'], maximum)
        if pid == 'FWUAV':
            # The supplied reference radius is evaluated at published cruise.
            # Cruise is also the conservative continuous-flight model floor;
            # the unpublished manufacturer's stall/minimum speed stays null.
            cruise = kin['cruise_speed']['value']
            planning['planning_speed_mps'] = cruise
            planning['min_turn_radius_ref_m'] = platform['supplementary_parameters']['reference_turn_radius']['value']
            turning.update(radius_floor_m=planning['min_turn_radius_ref_m'], min_continuous_speed_mps=cruise)
            defaults['provenance'] = ('巡航与半径取基准资料；模型连续飞行下限采用巡航速度；'
                '模型最高速度保守取资料公布下界46.3米/秒；'
                '未公布的高度采用原项目4.1米碰撞代理；加减速、任务预算、升降率与安全余量沿用现有配置。')
        if pid == 'QUAV':
            planning['max_climb_mps'] = kin['max_climb_rate']['value']
            planning['max_descent_mps'] = kin['max_descent_rate']['value']
        for key, record_key in (('length_m', 'overall_length' if pid=='MBT' else 'length'),
                                ('width_m', 'wingspan' if pid=='FWUAV' else 'width'), ('height_m','height')):
            if basic.get(record_key, {}).get('value') is not None:
                body[key] = basic[record_key]['value']
        body['footprint_radius_m'] = math.hypot(body['length_m'], body['width_m'])/2+body['horizontal_margin_m']
        profile.update(planning=deepcopy(planning), turning_rule=deepcopy(turning), envelope=deepcopy(body),
                       model_configuration_note=defaults['provenance'])
        if pid in supplemental:
            for section in ('planning','turning_rule','envelope','terrain','flight','launch_recovery'):
                if section in supplemental[pid]:profile[section]=deepcopy(supplemental[pid][section])
            e=profile['envelope']
            e['footprint_radius_m']=math.hypot(e['length_m'],e['width_m'])/2+e['horizontal_margin_m']
        profiles.append(profile)
        # Match the document's configuration records and its repeated index.
        for record in platform['planning_configuration'].values():
            for path in record.get('legacy_paths', []):
                section, key = path.split('.')
                if section in profile and key in profile[section] and record.get('status')!='not_applicable':
                    record.update(value=profile[section][key], status='available',
                        origin='project_model_configuration', data_type='工程估算值', confidence='中',
                        constraint_eligibility='model_convention')
        for key,record in platform['planning_parameters'].items():
            if key.startswith('planning_configuration.'):
                platform['planning_parameters'][key] = deepcopy(platform['planning_configuration'][key.split('.',1)[1]])
    text = publish(ref)
    source.write_text(text, encoding='utf8')
    (ROOT/'config/platform_parameter_reference.json').write_text(text, encoding='utf8')
    output = dict(schema_version='2.1.0', reference_file='platform_parameter_reference.json',
                  reference_sha256=hashlib.sha256(text.encode()).hexdigest(),
                  planning_summary_file='platform_planning_summary.json' if supplement else None,
                  notes=['基准实物参数、任务选定参数和碰撞代理参数分项登记。',
                         '包络长宽高为物理尺寸，安全余量为单侧值；圆包络由尺寸实时计算。'],
                  turning_formula=previous['turning_formula'], platforms=profiles)
    (ROOT/'config/platform_planning_profiles.json').write_text(publish(output), encoding='utf8')
    catalog=restore(json.loads((ROOT/'config/platform_references.json').read_text(encoding='utf8')))
    previous_references=catalog.get('profiles',{})
    catalog.update(format='platform-reference-catalog/v2',review_date='2026-12-01',
        source_document='platform_parameter_reference.json',
        purpose='四类平台基准资料；规划与碰撞代理配置见同源platform_planning_profiles.json')
    catalog['profiles']={}
    for kind,pid in {'UGV':'UGV','TANK':'MBT','PLANE':'FWUAV','QUAV':'QUAV'}.items():
        p=next(p for p in ref['platforms'] if p['platform_id']==pid)
        catalog['profiles'][kind]=dict(reference=p['model'],platform_id=pid,
            parameters=deepcopy(p['basic_parameters']),
            kinematic_parameters=deepcopy(p['kinematic_parameters']),
            gazebo_parsed=previous_references.get(kind,{}).get('gazebo_parsed'),
            gazebo_parsed_scope='保留的原始模型解析记录；当前基准参数由本条parameters给出。')
    (ROOT/'config/platform_references.json').write_text(publish(catalog),encoding='utf8')
    visual_path=ROOT/'assets_src/visualization3d/platforms.json'
    visual=restore(json.loads(visual_path.read_text(encoding='utf8')))
    for kind,pid in {'UGV':'UGV','TANK':'MBT','PLANE':'FWUAV','QUAV':'QUAV'}.items():
        profile=next(p for p in profiles if p['platform_id']==pid)
        visual['platforms'][kind]['size_m']=[profile['envelope'][key] for key in ('length_m','width_m','height_m')]
        visual['platforms'][kind]['dimension_source']='config/platform_planning_profiles.json#'+pid+'.envelope'
    visual_path.write_text(publish(visual),encoding='utf8')
    return output


if __name__ == '__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source',type=Path,required=True)
    parser.add_argument('--planning-source',type=Path)
    args=parser.parse_args();result=synchronize(args.source,args.planning_source)
    print('Published '+', '.join(p['platform_id']+': '+p['model'] for p in result['platforms']))
