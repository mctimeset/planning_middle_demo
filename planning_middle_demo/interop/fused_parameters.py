"""Presentation and accounting rules for the fused platform configuration."""
from copy import deepcopy
import math

REVISION = 'fusion-20261210'
UNLIMITED_TIME = 1e30
OPERATING_MARGINS_M = {
    'UGV': (0.5, 0.15),
    'MBT': (1.0, 0.25),
    'FWUAV': (15.0, 5.0),
    'QUAV': (2.0, 0.25),
}
BASE_FIELDS = [('physical.mass_kg','平台质量','kg'),('envelope.length_m','碰撞体长度','m'),('envelope.width_m','碰撞体宽度／翼展','m'),('envelope.height_m','碰撞体高度','m'),('range.max_range_m','最大里程','m'),('range.hover_range_factor','悬停等效里程系数','—')]
MOTION_FIELDS = [('planning.max_speed_mps','最大运动速度','m/s'),('turning_rule.min_continuous_speed_mps','最低连续运动速度','m/s'),('planning.max_acceleration_mps2','最大加速度','m/s²'),('planning.max_deceleration_mps2','最大减速度','m/s²'),('turning_rule.radius_floor_m','行进转弯半径下限','m'),('planning.max_yaw_rate_rad_s','转向角速度上限','rad/s'),('planning.max_climb_mps','最大爬升速度','m/s'),('planning.max_descent_mps','最大降落速度','m/s')]
NAMES={'radar_range_m':('雷达检测距离','m'),'point_cloud_range_m':('点云距离','m'),'upper_min_pitch_deg':('上装最小俯仰角','°'),'upper_max_pitch_deg':('上装最大俯仰角','°'),'upper_yaw_rate_rad_s':('上装最大旋转速度','rad/s'),'smoke_effect':('烟雾弹有效范围','—')}
WEAPONS={'upper_missile':'上导弹','lower_missile':'下导弹','right_rocket':'右火箭弹','left_rocket':'左火箭弹','machine_gun':'机枪','missile':'导弹','assault_shell':'攻坚弹','grenade':'榴弹','heat_shell':'破甲弹','ap_shell':'穿甲弹','tracking_left':'左跟踪导弹','tracking_right':'右跟踪导弹','tracking':'跟踪导弹','smoke_left':'左烟雾弹','smoke_right':'右烟雾弹'}

def task_label(key):
    if key in NAMES:return NAMES[key]
    for prefix,label in [('front','底盘前摄像头'),('rear','底盘后摄像头'),('left','底盘左摄像头'),('right','底盘右摄像头'),('commander','炮长周视景'),('camera','摄像头')]:
        for axis,title in [('h','第一轴视角'),('v','第二轴视角')]:
            if key==prefix+'_fov_'+axis+'_deg':return label+title,'°'
    for prefix,label in WEAPONS.items():
        if key==prefix+'_count':return label+'初始数量','—'
        if key==prefix+'_speed_mps':return label+'初始速度','m/s'
    return key,'—'

def editor_rows(kind,profile):
    rows=[]
    for group,fields in [('基本与里程参数',BASE_FIELDS),('运动与任务规划参数',MOTION_FIELDS),('摄像机、雷达与弹药参数',[('task_function.'+k,*task_label(k)) for k in profile['task_function']])]:
        for key,name,unit in fields:
            section,field=key.split('.')
            if key=='range.hover_range_factor' and kind!='QUAV':continue
            if key.startswith('planning.max_cl') or key.startswith('planning.max_desc'):
                if kind not in ('QUAV','PLANE'):continue
            value=profile[section][field]
            rows.append(dict(key=key,edit_key=key,name=name,unit=unit,value=value,status='available',value_type='number' if isinstance(value,(int,float)) else 'text',group=group))
    if kind == 'PLANE':
        for field, label in (('max_roll_rate_rad_s', '滚动速率上限'),
                             ('instantaneous_turn_rate_rad_s', '瞬时盘旋角速度上限')):
            if field in profile.get('flight', {}):
                key = 'flight.' + field
                rows.append(dict(key=key, edit_key=key, name=label, unit='rad/s',
                                 value=profile['flight'][field], status='available', value_type='number',
                                 group='运动与任务规划参数'))
    return rows

def configure(profile):
    if profile.get('parameter_revision')!=REVISION:return profile
    p=profile['planning'];r=profile['turning_rule'];e=profile['envelope']
    p['planning_speed_mps']=max(r['min_continuous_speed_mps'],min(p['planning_speed_mps'],p['max_speed_mps']))
    p['mission_path_budget_m']=profile['range']['max_range_m'];p['mission_time_budget_s']=UNLIMITED_TIME
    p['can_stop_on_route']=r['min_continuous_speed_mps']==0
    p['min_altitude_agl_m']=0.;p['max_altitude_agl_m']=UNLIMITED_TIME
    horizontal_margin,vertical_margin=OPERATING_MARGINS_M.get(
        profile.get('platform_id'),(0.,0.))
    e['horizontal_margin_m']=horizontal_margin
    e['vertical_margin_m']=vertical_margin
    e['footprint_radius_m']=(math.hypot(e['length_m'],e['width_m'])/2
                             +horizontal_margin)
    return profile

def hover_rate(spec):
    return max(0.,float(spec.get('hover_range_factor',0)))*float(spec.get('max_speed_mps',0))

def inventory(functions):
    return {key[:-6]:int(value) for key,value in functions.items() if key.endswith('_count')}


def sync_range_status(state):
    """Use one battery baseline across task changes, hovering and recovery."""
    budget=state.get('_mission_budget')
    spec=(state.get('return_profile') or {}).get('motion') or {}
    if budget is None or not spec.get('range_based'):return
    initial=state.setdefault('_range_initial_battery',state['battery'])
    state['battery']=initial*max(0.,1-budget.used_path/spec['max_range_m'])
    state['range_status']=budget.snapshot()
