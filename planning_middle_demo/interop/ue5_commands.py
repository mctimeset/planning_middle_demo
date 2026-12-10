"""UE5 command bodies defined by 22_need_下达, separate from Gazebo replay."""
import json
import math
from pathlib import Path
from .ros2_plan_node import PlanSchedule
from .platform_protocol import normalize_base

AIR_CLASSES = {'PLANE', 'QUAV'}
GROUND_CLASSES = {'UGV', 'TANK'}
FILENAME = 'ue5_motion_commands.json'


def platform_identity(robot_id, platform_class, team_id=1, car_id=None):
    if platform_class not in AIR_CLASSES | GROUND_CLASSES:
        raise ValueError('UE5 平台类别无效：'+str(platform_class))
    if type(robot_id) is not int or not 1 <= robot_id <= 99:
        raise ValueError('UE5 平台序号须为1—99之间的整数')
    if type(team_id) is not int or team_id not in (1, 2):
        raise ValueError('UE5 阵营须为1或2')
    expected=team_id*100+robot_id
    if car_id is not None and (type(car_id) is not int or car_id != expected):
        raise ValueError('UE5 平台编号须与阵营及平台序号一致：'+str(expected))
    return expected


def read_formation(directory):
    path=Path(directory)/'input_formation.json'
    result=json.loads(path.read_text(encoding='utf-8')) if path.is_file() else {}
    final=Path(directory)/'final_config.json'
    if final.is_file():
        latest=json.loads(final.read_text(encoding='utf-8')).get('formation',{})
        root=result.setdefault('formation',{})
        units={u['robot_id']:u for u in root.get('units',[])}
        units.update({u['robot_id']:u for u in latest.get('formation',{}).get('units',[])})
        root['units']=list(units.values())
    return result


class UE5CommandSchedule:
    def __init__(self, plan, formation=None, time_scale=1.):
        self.schedule=PlanSchedule(plan,time_scale)
        if len(self.schedule.platforms)!=len(plan.get('platforms',[])):
            raise ValueError('UE5 平台运动话题重复')
        self.plan=plan
        root=(formation or {}).get('formation',{})
        units={}
        for unit in root.get('units',[]):
            no=unit['robot_id']
            if no in units:raise ValueError('UE5 平台序号重复')
            units[no]=unit
        self.identities={}
        used=set()
        for topic, platform in self.schedule.platforms.items():
            no=platform['robot_id'];unit=units.get(no,platform)
            kind=unit.get('platform_class')
            if kind is None:raise ValueError('UE5 指令缺少平台类别，请保留对应运行的 input_formation.json')
            identity=platform_identity(no,kind,unit.get('team_id',root.get('team_id',1)),unit.get('car_id'))
            if identity in used:raise ValueError('UE5 平台编号重复：'+str(identity))
            used.add(identity)
            self.identities[topic]=dict(robot_id=identity,source_robot_id=no,
                platform_class=kind,unit_id=unit.get('unit_id',platform.get('unit_id')),
                initial_pose=list(platform['initial_pose']))
        if set(self.schedule.rows)-set(self.identities):raise ValueError('UE5 运动话题缺少对应平台')
        # Validate every interval before connecting or sending any command.
        for topic,rows in self.schedule.references.items():
            for at,reference in rows:self.body(topic,at,reference)

    def body(self, topic, elapsed, reference=None):
        schedule=self.schedule
        identity=self.identities[topic]
        reference=reference or schedule.reference_at(topic,elapsed)
        if reference is None:
            rows=schedule.references[topic]
            previous=next((row for at,row in reversed(rows) if at<=elapsed),None)
            pose=(previous or {}).get('end_pose',identity['initial_pose'])
            return self._body(identity,pose,pose,(0.,)*6,0.,False)
        before=reference.get('start_pose');after=reference.get('end_pose')
        if not isinstance(before,list) or not isinstance(after,list) or len(before)!=4 or len(after)!=4:
            raise ValueError('UE5 指令需要完整的 start_pose 和 end_pose')
        if not all(type(v) in (int,float) and math.isfinite(v) for v in before+after):
            raise ValueError('UE5 位姿须为有限数值')
        twist=reference['twist']
        velocity=tuple(float(twist.get(g,{}).get(a,0))/schedule.time_scale for g in ('linear','angular') for a in 'xyz')
        duration=float(reference['duration_s'])*schedule.time_scale
        fraction=min(1.,max(0.,(elapsed-float(reference.get('at_s',0))*schedule.time_scale)/duration)) if duration>0 else 1.
        returning=reference.get('phase') in ('return','landing','formation_return') or reference.get('behavior_phase') in ('撤离','返航','编队返航')
        return self._body(identity,before,after,velocity,fraction,returning)

    @staticmethod
    def _body(identity,before,after,velocity,fraction,returning):
        if identity['platform_class'] in GROUND_CLASSES:
            yaw=before[3]+math.remainder(after[3]-before[3],2*math.pi)*fraction
            x=velocity[0]*math.cos(yaw)-velocity[1]*math.sin(yaw)
            y=velocity[0]*math.sin(yaw)+velocity[1]*math.cos(yaw)
            speed=math.hypot(x,y)
            heading=math.atan2(y,x) if speed>1e-9 else yaw
            return dict(CarlD=identity['robot_id'],ControlType=1,
                MoveDirection=float((90-math.degrees(heading))%360),MoveSpeed=float(speed),OtherParameter=0)
        return dict(CarID=identity['robot_id'],MoveTags=[normalize_base(after[:3],'MoveTags')],
            IsBack=bool(returning),Speed=float(math.sqrt(sum(v*v for v in velocity[:3]))),
            DefaultState=False,SetHight=float(after[2]),TagID=0,Fire=False)

    def commands_at(self,elapsed):
        return [self.body(topic,elapsed) for topic in self.schedule.rows]

    def export(self,directory):
        rows=[]
        for topic,references in self.schedule.references.items():
            for at,reference in references:
                rows.append(dict(at_s=at,duration_s=reference['duration_s']*self.schedule.time_scale,
                    task_id=reference.get('task_id'),subtask_id=reference.get('subtask_id'),command=self.body(topic,at,reference)))
        rows.sort(key=lambda r:(r['at_s'],r['command'].get('CarlD',r['command'].get('CarID'))))
        data=dict(format='ue5-motion-22-need/v1',run_id=Path(directory).name,time_scale=self.schedule.time_scale,
            position_units='m',speed_units='m/s',time_units='s',
            platforms=list(self.identities.values()),summary=dict(self.plan['summary']),commands=rows)
        (Path(directory)/FILENAME).write_text(json.dumps(data,ensure_ascii=False,allow_nan=False,separators=(',',':')),encoding='utf-8')
        return data['summary']
