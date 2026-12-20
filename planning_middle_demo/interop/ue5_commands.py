"""UE5 command bodies defined by 22_下达, separate from Gazebo replay."""
from interop.performance import timed
import json
import math
from bisect import bisect_right
from pathlib import Path
from .ros2_plan_node import PlanSchedule
from .platform_protocol import normalize_base

AIR_CLASSES = {'PLANE', 'QUAV'}
GROUND_CLASSES = {'UGV', 'TANK'}
GEAR_NEUTRAL = 10  # GearAndControl.Empty
GEAR_FORWARD = 11  # GearAndControl.Forward
MAX_AIR_TAGS = 32
FILENAME = 'ue5_motion_commands.json'
LEGACY_FORMAT = 'ue5-motion-22-need/v2'
BATCH_FORMAT = 'ue5-motion-22-need/v3'
FORMAT = 'ue5-motion-22-need/v4'
PUBLISH_RATE_HZ = 2
PERIOD_S = 1.0 / PUBLISH_RATE_HZ
CM_PER_M = 100.0
STICKS = ('Throttle','Yaw','Pitch','Roll')


def _stick(value, limit):
    if not math.isfinite(limit) or limit <= 0:
        raise ValueError('四旋翼摇杆标定上限须大于零')
    return max(-1., min(1., value / limit)) if value else 0.


def _quav_axes(velocity, limits):
    # Body +Y and positive yaw point left. UE positive inputs point right.
    forward, left, up, _, _, yaw = velocity
    vertical = limits['max_climb_mps' if up >= 0 else 'max_descent_mps']
    return dict(Throttle=_stick(up, vertical), Yaw=_stick(-yaw, limits['max_yaw_rate_rad_s']),
                Pitch=_stick(-left, limits['max_speed_mps']), Roll=_stick(forward, limits['max_speed_mps']))


def _pose_cm(pose):
    """Convert only the position, preserving yaw in radians."""
    return [v * CM_PER_M for v in pose[:3]] + [pose[3]]


def _tag_cm(point):
    xyz = normalize_base(point, 'MoveTags')
    return {axis: xyz[axis] * CM_PER_M for axis in 'xyz'}


def ground_gear(speed):
    return GEAR_FORWARD if speed > 0 else GEAR_NEUTRAL


def _average_control(samples, period):
    """Integrate short inputs over one output interval. Gaps contribute zero."""
    first = samples[0][0]
    if len(samples) == 1 and abs(samples[0][1] - period) < 1e-9:
        return first
    if 'CarlD' not in first:
        return dict(first, **{k: max(-1., min(1., sum(c[k]*dt for c,dt in samples)/period))
                              for k in STICKS})
    # Average vectors, not compass angles (e.g. 359 and 1 degrees).
    x = y = 0.
    for c,dt in samples:
        angle = math.radians(c['MoveDirection'])
        distance = c['MoveSpeed'] * dt
        x += math.cos(angle) * distance
        y += math.sin(angle) * distance
    speed = math.hypot(x, y) / period
    if speed < 1e-9:
        return dict(first, MoveSpeed=0., GearOrControl=GEAR_NEUTRAL)
    return dict(first, MoveSpeed=speed, MoveDirection=math.degrees(math.atan2(y, x)) % 360.,
                GearOrControl=GEAR_FORWARD)


def _smooth_ground(rows):
    """Average adjacent moving samples without leaking speed into a stop."""
    speeds = [row['command']['MoveSpeed'] for row in rows]
    for i, speed in enumerate(speeds):
        if not speed:
            continue
        delta = 0.
        for j in (i-1,i+1):
            if 0 <= j < len(rows) and speeds[j]:
                turn = rows[j]['command']['MoveDirection'] - rows[i]['command']['MoveDirection']
                if abs(math.remainder(turn,360)) < 90:
                    delta += (speeds[j]-speed)*.25
        rows[i]['command']['MoveSpeed'] = speed + delta


def _append_waypoint(points, point):
    """Drop duplicates and forward collinear samples, preserving bends and reversals."""
    if point == points[-1]:
        return
    if len(points) >= 2:
        start, middle = points[-2:]
        axis = [b-a for a,b in zip(start, point)]
        norm2 = sum(x*x for x in axis)
        if norm2:
            t = sum((m-a)*x for m,a,x in zip(middle,start,axis)) / norm2
            if 0 < t < 1 and math.dist(middle, [a+t*x for a,x in zip(start,axis)]) <= 1e-7:
                points[-1] = point
                return
    points.append(point)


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
        if 'platform_parameter_overrides' in latest.get('meta',{}):
            result.setdefault('meta',{})['platform_parameter_overrides']=latest['meta']['platform_parameter_overrides']
        root=result.setdefault('formation',{})
        units={u['robot_id']:u for u in root.get('units',[])}
        units.update({u['robot_id']:u for u in latest.get('formation',{}).get('units',[])})
        root['units']=list(units.values())
    return result


class UE5CommandSchedule:
    def __init__(self, plan, formation=None, time_scale=1.):
        if plan.get('position_units', 'm') != 'm':
            raise ValueError('UE5 导出需要以米为单位的项目运动轨迹')
        self.schedule=PlanSchedule(plan,time_scale)
        if len(self.schedule.platforms)!=len(plan.get('platforms',[])):
            raise ValueError('UE5 平台运动话题重复')
        self.plan=plan
        self.quav_limits = None
        root=(formation or {}).get('formation',{})
        units={}
        for unit in root.get('units',[]):
            no=unit['robot_id']
            if no in units:raise ValueError('UE5 平台序号重复')
            units[no]=unit
        self.identities={}
        used=set()
        overrides_used=set()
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
            if unit.get('_ue5_car_id') is not None:
                target = unit['_ue5_car_id']
                if type(target) is not int or not 1 <= target <= 2147483647:
                    raise ValueError('UE5 CarID 须为正 int32')
                if target in overrides_used:
                    raise ValueError('UE5 CarID 重复：'+str(target))
                overrides_used.add(target)
                self.identities[topic]['ue5_car_id'] = target
            if kind == 'QUAV' and self.quav_limits is None:
                from .profile_configuration import resolved_profile
                overrides=(formation or {}).get('meta',{}).get('platform_parameter_overrides')
                self.quav_limits = resolved_profile('QUAV',overrides)['planning']
        if set(self.schedule.rows)-set(self.identities):raise ValueError('UE5 运动话题缺少对应平台')
        # Validate every interval before connecting or sending any command.
        for topic,rows in self.schedule.references.items():
            for at,reference in rows:self.body(topic,at,reference)

    def body(self, topic, elapsed, reference=None):
        schedule=self.schedule
        identity=self.identities[topic]
        reference=reference or schedule.reference_at(topic,elapsed)
        if reference is None:
            index=bisect_right(schedule.starts[topic],elapsed)-1
            previous=schedule.references[topic][index][1] if index>=0 else None
            pose=(previous or {}).get('end_pose',identity['initial_pose'])
            return self._body(identity,pose,pose,(0.,)*6,0.,False,self.quav_limits)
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
        return self._body(identity,before,after,velocity,fraction,returning,self.quav_limits)

    @staticmethod
    def _body(identity,before,after,velocity,fraction,returning,quav_limits=None):
        # Keep unavailable interface fields as JSON null; retain existing controls.
        if identity['platform_class'] in GROUND_CLASSES:
            yaw=before[3]+math.remainder(after[3]-before[3],2*math.pi)*fraction
            x=velocity[0]*math.cos(yaw)-velocity[1]*math.sin(yaw)
            y=velocity[0]*math.sin(yaw)+velocity[1]*math.cos(yaw)
            speed=math.hypot(x,y)
            heading=math.atan2(y,x) if speed>1e-9 else yaw
            return dict(CarlD=identity['robot_id'],ControlType=1,
                MoveDirection=float((90-math.degrees(heading))%360),MoveSpeed=float(speed),
                SteerWheel=None,Accelerograph=None,Brake=None,GearOrControl=ground_gear(speed),
                Light=None,TurretY=None,TurretX=None,PanoramicSightH=None,
                PanoramicSightV=None,WorkState=None,BulletSwitch=None,
                SmokeState=None,Grenade=None,OtherParameter=None,WorkState_Che=None)
        if identity['platform_class']=='QUAV' and quav_limits is not None:
            return dict(CarID=identity['robot_id'],MoveTags=[],IsBack=None,Speed=None,
                DefaultState=None,SetHight=None,Identify=None,ThermalEffect=None,TagID=None,
                Fire=None,ReservedParam1=None,ReservedParam2=None,**_quav_axes(velocity,quav_limits))
        tag = _tag_cm(after[:3])
        return dict(CarID=identity['robot_id'],MoveTags=[tag],
            IsBack=bool(returning),Speed=float(math.sqrt(sum(v*v for v in velocity[:3]))),
            DefaultState=False,SetHight=tag['z'],Identify=None,
            ThermalEffect=None,TagID=0,Fire=False,ReservedParam1=None,ReservedParam2=None,
            Throttle=None,Yaw=None,Pitch=None,Roll=None)

    def commands_at(self,elapsed):
        return [self.body(topic,elapsed) for topic in self.schedule.rows]

    def _period_control(self, topic, at):
        rows = self.schedule.rows[topic]
        refs = self.schedule.references[topic]
        index = max(0, bisect_right(self.schedule.starts[topic], at) - 1)
        samples = []
        reference = None
        while index < len(rows) and rows[index][0] < at + PERIOD_S:
            start, end, _ = rows[index]
            lo, hi = max(start, at), min(end, at + PERIOD_S)
            if hi > lo:
                row = refs[index][1]
                if reference is None:
                    reference = row
                samples.append((self.body(topic, (lo + hi) / 2, row), hi - lo))
            index += 1
        if not samples:
            return {}, self.body(topic, at)
        return reference, _average_control(samples, PERIOD_S)

    def _air_rows(self, topic, terminal_at):
        """Batch waypoints on the same clock, without repeating long straight legs."""
        identity = self.identities[topic]
        pose = identity['initial_pose'][:3]
        rows = self.schedule.rows[topic]
        refs = self.schedule.references[topic]
        index = 0
        batch = None

        def finish(end):
            tags = points[1:] or points
            if reference is None:
                command = self._body(identity, points[0], points[0], (0.,)*6, 0., False)
            else:
                command = self.body(topic, start, reference)
            command['MoveTags'] = [_tag_cm(p) for p in tags]
            command['SetHight'] = command['MoveTags'][-1]['z']
            command['Speed'] = length / (end - start)
            return dict(at_s=start, duration_s=end-start, terminal=start==terminal_at,
                        task_id=(reference or {}).get('task_id'),
                        subtask_id=(reference or {}).get('subtask_id'), command=command)

        for tick in range(round(terminal_at * PUBLISH_RATE_HZ)):
            at = tick / PUBLISH_RATE_HZ
            end = at + PERIOD_S
            waypoints = [pose]
            sample = None
            distance = 0.
            changes = set()
            # Split a source leg only at tick boundaries. Retain every turn
            # within the tick, even when more than one source phase is present.
            while index < len(rows) and rows[index][0] < end:
                lo, hi, _ = rows[index]
                row = refs[index][1]
                if hi > max(at, lo):
                    before, after = row['start_pose'][:3], row['end_pose'][:3]
                    ratio = min(1., (end - lo) / (hi - lo))
                    point = after if ratio == 1. else [
                        a + ratio*(b-a) for a,b in zip(before, after)]
                    step = math.dist(pose, point)
                    dz = point[2] - pose[2]
                    changes.add((row.get('task_id'), row.get('subtask_id'), row.get('phase'),
                                 row.get('behavior_phase'), step > 0, (dz > 0) - (dz < 0)))
                    if sample is None or (not distance and step):
                        sample = row
                    _append_waypoint(waypoints, point)
                    pose = point
                    distance += step
                if hi > end:
                    break
                index += 1
            key = frozenset(changes)
            if len(waypoints)-1 > MAX_AIR_TAGS:
                raise ValueError('固定翼单周期关键航点超过 32 个')
            if batch is not None and (batch != key or len(key) > 1
                                      or len(points)+len(waypoints)-2 > MAX_AIR_TAGS):
                yield finish(at)
                batch = None
            if batch is None:
                batch, start, reference = key, at, sample
                points, length = waypoints, distance
            else:
                for point in waypoints[1:]:
                    _append_waypoint(points, point)
                length += distance
        if batch is not None:
            yield finish(terminal_at)
        start, reference, points, length = terminal_at, None, [pose], 0.
        yield finish(terminal_at + PERIOD_S)

    @timed('ue5_export')
    def export(self,directory):
        rows=[]
        terminal_tick = math.ceil(round(self.schedule.duration * PUBLISH_RATE_HZ, 7))
        for topic in self.schedule.rows:
            kind = self.identities[topic]['platform_class']
            if kind == 'PLANE':
                rows.extend(self._air_rows(topic, terminal_tick / PUBLISH_RATE_HZ))
                continue
            first = len(rows)
            for tick in range(terminal_tick+1):
                at = tick / PUBLISH_RATE_HZ
                reference, command = self._period_control(topic, at)
                if tick == terminal_tick:
                    if kind == 'QUAV':
                        command.update(dict.fromkeys(STICKS, 0.0))
                    else:
                        command.update(MoveSpeed=0.0,GearOrControl=GEAR_NEUTRAL)
                rows.append(dict(at_s=at,duration_s=PERIOD_S,
                    task_id=(reference or {}).get('task_id'),subtask_id=(reference or {}).get('subtask_id'),
                    terminal=tick==terminal_tick,command=command))
            if kind in GROUND_CLASSES:
                _smooth_ground(rows[first:])
        rows.sort(key=lambda row: row['at_s'])
        summary=dict(self.plan['summary'],command_count=len(rows),platform_count=len(self.identities),
                     recommended_time_scale=self.schedule.time_scale,
                     publish_rate_hz=PUBLISH_RATE_HZ,air_mode='plane_waypoints_quav_sticks')
        data=dict(format=FORMAT,run_id=Path(directory).name,time_scale=self.schedule.time_scale,
            publish_rate_hz=PUBLISH_RATE_HZ,duration_s=(terminal_tick+1)/PUBLISH_RATE_HZ,
            motion_duration_s=self.schedule.duration,
            position_units='cm',speed_units='m/s',time_units='s',
            platforms=[dict(p, initial_pose=_pose_cm(p['initial_pose'])) for p in self.identities.values()],
            summary=summary,commands=rows)
        from . import command_storage
        command_storage.write_plan(Path(directory)/FILENAME, data)
        return data['summary']

    def pose_at(self,topic,elapsed):
        index=bisect_right(self.schedule.starts[topic],elapsed)-1
        if index<0:return self.identities[topic]['initial_pose']
        start,row=self.schedule.references[topic][index]
        duration=float(row['duration_s'])*self.schedule.time_scale
        fraction=min(1.,max(0.,(elapsed-start)/duration)) if duration else 1.
        before,after=row['start_pose'],row['end_pose']
        return [before[i]+(after[i]-before[i])*fraction for i in range(3)]+[
            before[3]+math.remainder(after[3]-before[3],2*math.pi)*fraction]


class UE5FileSchedule:
    """Validate each platform timeline before combining simultaneous updates."""
    def __init__(self,data):
        legacy = data.get('format') == LEGACY_FORMAT
        current = data.get('format') == FORMAT
        rate = data.get('publish_rate_hz')
        # Existing v4 runs used 10 Hz. Validate the original time grid before
        # combining periodic controls for playback; keep waypoint events intact.
        if (data.get('format') not in (FORMAT, BATCH_FORMAT, LEGACY_FORMAT)
                or rate not in ((PUBLISH_RATE_HZ, 10) if current else (2,))):
            raise ValueError('UE5 命令文件版本或频率无效，请重新生成任务演示')
        period = 1. / rate
        if data.get('summary',{}).get('status')!='complete':
            raise ValueError('需要完整的UE5运动指令')
        units = data.get('position_units')
        if units not in ('m', 'cm'):
            raise ValueError('UE5 命令文件须注明位置单位 m 或 cm')
        self.platforms={}
        for platform in data.get('platforms',[]):
            number=platform.get('robot_id');pose=platform.get('initial_pose')
            if type(number) is not int or number<=0 or number in self.platforms:
                raise ValueError('UE5命令文件的平台编号无效或重复')
            if platform.get('platform_class') not in AIR_CLASSES|GROUND_CLASSES:
                raise ValueError('UE5命令文件缺少平台类别')
            if 'ue5_car_id' in platform and (type(platform['ue5_car_id']) is not int or not 1 <= platform['ue5_car_id'] <= 2147483647):
                raise ValueError('UE5 CarID 须为正 int32')
            if not isinstance(pose,list) or len(pose)!=4 or not all(type(v) in (int,float) and math.isfinite(v) for v in pose):
                raise ValueError('UE5命令文件的初始位姿无效')
            self.platforms[number]=dict(platform, initial_pose=_pose_cm(pose)) if units == 'm' else platform
        groups={}
        pending={}
        next_at = dict.fromkeys(self.platforms, 0.)
        self.duration=data.get('duration_s')
        if type(self.duration) not in (int,float) or not math.isfinite(self.duration) or self.duration < period or round(self.duration*rate)/rate != self.duration:
            raise ValueError('UE5命令总时长无效')
        terminal_at = (round(self.duration*rate)-1)/rate
        for row in data.get('commands',[]):
            at=row.get('at_s');duration=row.get('duration_s');body=row.get('command')
            if (type(at) not in (int,float) or not math.isfinite(at) or not 0 <= at <= terminal_at
                    or type(duration) not in (int,float) or not math.isfinite(duration) or duration <= 0):
                raise ValueError('UE5命令起始时间或时长无效')
            if not isinstance(body,dict) or ('CarlD' in body)==('CarID' in body):
                raise ValueError('UE5命令编号字段无效')
            number=body.get('CarlD',body.get('CarID'));platform=self.platforms.get(number)
            if type(number) is not int or platform is None or ('CarlD' in body)!=(platform['platform_class'] in GROUND_CLASSES):
                raise ValueError('UE5命令与平台类别或编号不匹配')
            ground = 'CarlD' in body
            sticks = current and platform['platform_class']=='QUAV'
            if (legacy or ground or sticks) and (round(at*rate)/rate != at or duration != period):
                raise ValueError('UE5 周期命令与文件发布频率不一致')
            if abs(at-next_at[number]) > 1e-7:
                raise ValueError('UE5平台命令时间轴不连续：'+str(number))
            next_at[number] = at+duration
            if not legacy and row.get('terminal') is not (at == terminal_at):
                raise ValueError('UE5末帧标识与时间不一致')
            speed = body.get('MoveSpeed' if ground else 'Speed')
            if not sticks and (type(speed) not in (int,float) or not math.isfinite(speed) or speed < 0):
                raise ValueError('UE5运动速度无效')
            # Only field names are needed here. Loaded positions are already in cm.
            required=UE5CommandSchedule._body(platform,(0.,)*4,(0.,)*4,(0.,)*6,0.,False)
            if not set(required)<=set(body):raise ValueError('UE5命令缺少规范字段')
            if ground:
                if legacy:
                    body = dict(body, GearOrControl=ground_gear(speed))
                elif body['GearOrControl'] != ground_gear(speed):
                    raise ValueError('UE5地面档位与速度不匹配')
            elif sticks:
                if body['MoveTags'] != [] or any(body[k] is not None for k in ('Speed','SetHight','IsBack')):
                    raise ValueError('四旋翼摇杆命令不能同时指定航点、速度或返航')
                for k in STICKS:
                    if type(body[k]) not in (int,float) or not -1 <= body[k] <= 1:
                        raise ValueError('四旋翼摇杆须为 -1 至 1 的数值：'+k)
                if at == terminal_at and any(body[k] for k in STICKS):
                    raise ValueError('四旋翼末帧须四轴归零')
            else:
                tags = body['MoveTags']
                if not isinstance(tags,list) or not 1 <= len(tags) <= MAX_AIR_TAGS:
                    raise ValueError('UE5空中航点数量无效')
                for tag in tags:
                    if not isinstance(tag,dict) or any(type(tag.get(k)) not in (int,float) or not math.isfinite(tag[k]) for k in 'xyz'):
                        raise ValueError('UE5航点必须包含有效的三维坐标')
                height = body['SetHight']
                if height is not None and (type(height) not in (int,float) or not math.isfinite(height)):
                    raise ValueError('UE5 目标高度无效')
                if units == 'm':
                    body = dict(body, MoveTags=[_tag_cm(tag) for tag in tags],
                                SetHight=None if height is None else height * CM_PER_M)
            if rate == 10 and (ground or sticks) and at < terminal_at:
                tick = round(at * rate)
                stride = rate // PUBLISH_RATE_HZ
                bucket = (tick // stride) / PUBLISH_RATE_HZ
                samples = pending.setdefault(number, [])
                samples.append((body, period))
                if len(samples) < stride and tick + 1 < round(terminal_at * rate):
                    continue
                body = _average_control(samples, len(samples) * period)
                samples.clear()
                at = bucket
            values=groups.setdefault(at,{})
            if number in values:raise ValueError('同一周期包含重复平台命令')
            values[number]=body
        if not groups or not self.platforms:
            raise ValueError('UE5命令文件为空')
        times=sorted(groups)
        if (times[-1] != terminal_at or set(groups[terminal_at]) != set(self.platforms)
                or any(abs(end-self.duration)>1e-7 for end in next_at.values())):
            raise ValueError('UE5命令末帧不完整或时长不匹配')
        for number,body in groups[times[-1]].items():
            if current and self.platforms[number]['platform_class']=='QUAV':
                continue
            if body.get('MoveSpeed' if 'CarlD' in body else 'Speed')!=0:
                raise ValueError('UE5命令缺少末尾零速度指令')
        self.frames=[(at,list(groups[at].values())) for at in times]
