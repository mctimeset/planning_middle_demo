"""Shared motion for locally simulated red platforms and virtual scene events."""

from itertools import combinations
import math

from behaviors import Behavior

from .message import CLASS_RANGES, _as_point, _integer, _number, parse_formation
from .platform_profiles import editor_profiles
from .scene_rules import DAMAGE_TARGETS, TRACKABLE, compatible


MAX_BLUE = 15


def _object(value, allowed, required, label):
    if (not isinstance(value, dict) or set(value) - set(allowed)
            or not set(required) <= set(value)):
        raise ValueError(f'{label}配置字段无效')


def config_of(formation):
    return ((formation or {}).get('meta') or {}).get('dual_team')


def prepare(spec, blue, blue_meta, job_ids, max_ticks):
    """Validate a versioned scene description and build the red roster."""
    _object(spec, ('version', 'red_units', 'events', 'bindings', 'red_overrides', 'task_roster'), ('version', 'red_units'), '双边演示')
    if type(spec['version']) is not int or spec['version'] not in (1,2):
        raise ValueError('双边演示配置版本无效')
    automatic = spec['version']==2
    task_roster = spec.get('task_roster', False)
    if type(task_roster) is not bool or (task_roster and not automatic):
        raise ValueError('双边任务配置格式无效')
    if automatic and spec.get('events'):
        raise ValueError('自动双边演示由模型生成事件')
    raw = spec['red_units']
    if not isinstance(raw, list) or (not raw and not automatic):
        raise ValueError('红方须至少配置一台平台')
    if not blue:
        raise ValueError('请先加载蓝方初始平台')
    if not automatic and len(blue) > MAX_BLUE:
        raise ValueError('蓝方须配置 1 至 15 台平台')
    if any(p.team_id != 1 for p in blue):
        raise ValueError('双边演示的主编成须为蓝方')
    if any(p.car_id is not None and p.car_id != 100 + p.robot_id for p in blue):
        raise ValueError('蓝方场景编号须按 100 加阵营内编号填写')
    normalized, red = _red_roster(spec, blue_meta)
    seen = {p.car_id for p in red}
    event_rows = spec.get('events', [])
    if not isinstance(event_rows, list) or len(event_rows) > 100:
        raise ValueError('双边演示最多配置 100 条事件')
    actors = seen | {100 + p.robot_id for p in blue}
    classes = {p.team_id*100+p.robot_id:p.platform_class for p in [*blue, *red]}
    for jid, task in job_ids.items():
        if type(getattr(task, 'params', {}).get('platform_replacement', False)) is not bool:
            raise ValueError(f'{jid} 平台替补须为布尔值')
    bindings = spec.get('bindings', {})
    if not isinstance(bindings, dict):
        raise ValueError('任务关联须为对象')
    for jid, link in bindings.items():
        if jid not in job_ids:
            raise ValueError(f'{jid} 关联任务不存在')
        _object(link, ('members','targets','team_id'), ('members','targets'), jid)
        side = link.get('team_id', 1)
        if type(side) is not int or side not in (1, 2) or (side == 2 and not automatic):
            raise ValueError(f'{jid} 任务阵营无效')
        for key, team in [('members', side), ('targets', 3-side)]:
            values = link[key]
            if (not isinstance(values,list) or any(type(v) is not int or v not in actors
                    or v//100 != team for v in values) or len(set(values)) != len(values)):
                raise ValueError(f'{jid} 平台编号重复、阵营不符或未参演')
        task = job_ids[jid]
        typ = getattr(task, 'task_type', None)
        if typ in ('T-SEC','T-HLD') and link['members']:
            from .scene_activity import layout
            layout(task, [classes[c] for c in link['members']], blue_meta.get('map_scene_bounds'))
        if typ in ('T-PTL','T-RCN','T-ASL') and not link['members']:
            raise ValueError(f'{jid} 请勾选本方执行平台')
        if typ == 'T-ASL':
            if len(link['targets']) != 1:
                raise ValueError(f'{jid} 须指定一个对方平台')
            target_kind = classes[link['targets'][0]]
            if target_kind not in TRACKABLE:
                raise ValueError(f'{jid} 四旋翼为观察平台，请更换任务目标')
            for cid in link['members']:
                if not compatible(classes[cid], target_kind):
                    raise ValueError(f'{jid} 平台 {cid} 与目标类型不兼容。四旋翼仅可观察，固定翼目标须由固定翼执行')
        if automatic and not link['members']:
            raise ValueError(f'{jid} 请勾选执行平台')
        if typ != 'T-ASL' and typ and _number(task.params.get('hold_duration_s',task.params.get('duration_s',120)),jid) <= 0:
            raise ValueError(f'{jid} 作业时长须为正数')
    if automatic and set(bindings)!=set(job_ids):
        raise ValueError('自动演示须为每项任务指定执行平台')
    events = []
    for number, event in enumerate(event_rows, 1):
        label = f'场景事件 {number}'
        _object(event, ('at_s', 'arrival_car_id', 'waypoint', 'source_car_id',
                        'target_car_id', 'effect', 'job_id'),
                ('source_car_id', 'target_car_id', 'effect'), label)
        source = _integer(event['source_car_id'], label)
        target = _integer(event['target_car_id'], label)
        if source not in actors or target not in actors or source//100 == target//100:
            raise ValueError(f'{label}须引用本轮两个不同阵营的平台')
        effect = event['effect']
        if effect not in ('discover', 'miss', 'hit'):
            raise ValueError(f'{label}结果无效')
        if effect != 'discover' and not DAMAGE_TARGETS[classes[source]]:
            raise ValueError(f'{label} 四旋翼仅支持发现事件')
        item = dict(event_id=f'E{number}', source_car_id=source, target_car_id=target, effect=effect)
        job = event.get('job_id')
        if job is not None:
            if not isinstance(job, str) or job not in job_ids:
                raise ValueError(f'{label}关联任务不存在')
            if job in bindings and (target if target >= 200 else source) not in bindings[job]['targets']:
                raise ValueError(f'{label} 红方平台未关联到任务 {job}')
            item['job_id'] = job
        if 'at_s' in event and not ({'arrival_car_id', 'waypoint'} & event.keys()):
            tick = _integer(event['at_s'], f'{label}触发秒数')
            if not 0 <= tick < max_ticks:
                raise ValueError(f'{label}触发秒数超出运行时间')
            item['at_s'] = tick
        elif 'at_s' not in event and {'arrival_car_id', 'waypoint'} <= event.keys():
            arrival = _integer(event['arrival_car_id'], f'{label}路径平台编号')
            point = _integer(event['waypoint'], f'{label}路径点序号')
            row = next((row for row in normalized if row['car_id'] == arrival), None)
            if row is None or not 1 <= point <= len(row['waypoints']):
                raise ValueError(f'{label}引用的红方路径点不存在')
            item.update(arrival_car_id=arrival, waypoint=point)
        else:
            raise ValueError(f'{label}须选择时间或红方到点作为触发条件')
        events.append(item)
    dependencies = {}
    for row in normalized:
        index = row['start_event']
        if index is not None:
            if index > len(events):
                raise ValueError(f"平台 {row['car_id']} 的启动事件引用无效")
            dependencies[row['car_id']] = events[index-1].get('arrival_car_id')
    for cid in dependencies:
        visited = set()
        node = cid
        while node in dependencies:
            if node in visited:
                raise ValueError(f'平台 {cid} 的启动事件存在循环依赖')
            visited.add(node)
            node = dependencies[node]
    return normalized, red, events


def _red_roster(spec, blue_meta):
    raw = spec['red_units']
    automatic = spec['version'] == 2
    task_roster = spec.get('task_roster', False)
    bounds = blue_meta.get('map_scene_bounds')
    overrides = spec.get('red_overrides', blue_meta.get('platform_parameter_overrides', {}))
    if not isinstance(overrides, dict) or set(overrides)-set(CLASS_RANGES):
        raise ValueError('红方平台参数格式无效')
    profiles = editor_profiles(overrides)
    normalized, units, seen = [], [], set()
    extra_fields = ('sensor','payload','payload_kg','battery','endurance_s','vertical_speed_mps',
                    'work_rate','move_cost','work_cost','capabilities','platform_type')
    for index, row in enumerate(raw, 1):
        label = f'红方平台 {index}'
        keys = ('car_id', 'platform_class', 'position', 'altitude_m', 'heading_rad',
                'status', 'behavior', 'waypoints', 'speed_mps', 'start_event')
        _object(row, keys + extra_fields, ('car_id', 'platform_class', 'position'), label)
        kind = row['platform_class']
        if not isinstance(kind, str) or kind not in CLASS_RANGES:
            raise ValueError(f'{label}类别无效')
        cid = _integer(row['car_id'], f'{label}编号')
        lo, hi = CLASS_RANGES[kind]
        if not 200 + lo <= cid <= 200 + hi or cid in seen:
            raise ValueError(f'{label}编号须为 {200 + lo} 至 {200 + hi} 的唯一整数')
        seen.add(cid)
        behavior = row.get('behavior', 'hold')
        if behavior not in ('hold', 'route', 'loop'):
            raise ValueError(f'{label}行为无效')
        status = row.get('status', 'READY')
        if status not in ('READY', 'OFFLINE'):
            raise ValueError(f'{label}状态须为 READY 或 OFFLINE')
        raw_waypoints = row.get('waypoints', [])
        if not isinstance(raw_waypoints, list) or len(raw_waypoints) > 32:
            raise ValueError(f'{label}最多设置 32 个路径点')
        waypoints = [_as_point(point, f'{label}路径点') for point in raw_waypoints]
        min_points = {'hold': 0, 'route': 1, 'loop': 2}[behavior]
        if len(waypoints) < min_points or (behavior == 'hold' and waypoints):
            raise ValueError(f'{label}的路径点数量与行为不匹配')
        if behavior == 'loop' and len(set(waypoints)) < 2:
            raise ValueError(f'{label}的循环路径须包含至少两个不同位置')
        if kind == 'PLANE' and status == 'READY' and behavior != 'loop' and not (task_roster and behavior == 'hold'):
            raise ValueError(f'{label}的固定翼平台须配置循环路径')
        pos = _as_point(row['position'], f'{label}初始位置')
        if bounds and any(not (bounds[0] <= x <= bounds[2] and bounds[1] <= y <= bounds[3])
                          for x, y in [pos, *waypoints]):
            raise ValueError(f'{label}初始位置或路径点超出地图')
        profile = profiles[kind]
        z = _number(row.get('altitude_m', 0), f'{label}高度')
        if (kind in ('UGV', 'TANK') and (z < 0 or (not automatic and z != 0))) or (kind == 'PLANE' and status == 'READY' and z <= 0):
            raise ValueError(f'{label}高度与平台类别不符')
        yaw = _number(row.get('heading_rad', 0), f'{label}朝向')
        speed = _number(row.get('speed_mps', profile['speed_mps']), f'{label}速度')
        start_event = row.get('start_event')
        if start_event is not None:
            start_event = _integer(start_event, f'{label}启动事件序号')
            if start_event < 1 or behavior == 'hold' or kind == 'PLANE':
                raise ValueError(f'{label}仅支持可停平台的路径行为等待事件启动')
        normalized.append(dict(start_event=start_event, car_id=cid, platform_class=kind, position=list(pos),
                               altitude_m=z, heading_rad=yaw, speed_mps=speed,
                               status=status, behavior=behavior, waypoints=[list(p) for p in waypoints]))
        units.append(dict(unit_id=f'red:{cid}', robot_id=cid-200, car_id=cid, team_id=2,
                          platform_class=kind, position=list(pos), altitude_m=z,
                          heading_rad=yaw, speed_mps=speed,
                          endurance_s=profile['endurance_s'], status=status))
        units[-1].update({key:row[key] for key in extra_fields if key in row})
    red = []
    if units:
        red, _, _, _ = parse_formation(dict(formation=dict(units=units), meta=dict(
            environment=blue_meta.get('environment', 'urban'), enforce_platform_profiles=True,
            platform_parameter_overrides=overrides)))

    return normalized, red


def placement_scene(task, scenario):
    """Use the executing team's platform profiles for station and route checks."""
    from dataclasses import replace
    spec = scenario.meta.get('dual_team') or {}
    link = spec.get('bindings', {}).get(task.task_id, {})
    if link.get('team_id') != 2 or (scenario.platforms and scenario.platforms[0].team_id == 2):
        return scenario
    _, red = _red_roster(spec, scenario.meta)
    return replace(scenario, platforms=red)


def check_spacing(blue, red):
    from traffic_contract import separated
    from quad_coordination import pair_spacing
    for first, second in combinations([*blue, *red], 2):
        a = (*first.position, first.altitude_m, first.heading_rad)
        b = (*second.position, second.altitude_m, second.heading_rad)
        both_quad = first.platform_class == second.platform_class == 'QUAV'
        if ((both_quad and math.dist(a[:2], b[:2]) < pair_spacing(first, second))
                or not separated(a, a, first, b, b, second)):
            raise ValueError(f'平台 {first.team_id*100+first.robot_id} 和 '
                             f'{second.team_id*100+second.robot_id} 初始净空不足')


def check_deployment(blue, red, meta, constraints):
    from .mesh_maps import validate_positions
    from .model import Scenario
    check_spacing(blue, red)
    if meta.get('map_scene_bounds'):
        validate_positions(Scenario('red', red, [], constraints=constraints,
                                    meta=dict(meta, enforce_platform_profiles=True)),
                           tasks=False, obstacle_cache={})


class PresetBehavior(Behavior):
    """Provide destinations to the same motion runner used by task behaviors."""
    kind = 'scene_route'
    label = '预设行为'
    continuous = True

    def __init__(self, nav, pid, position, spec):
        super().__init__(dict(job_id=f'preset:{pid}', pos=position), nav, [pid],
                         params=dict(enforce_platform_profiles=True))
        self.position = position
        self.points = spec['waypoints']
        self.loop = spec['behavior'] == 'loop'
        self.index = 0
        self.visited = set()
        self.start_event = spec['start_event']
        self.started = self.start_event is None

    def step(self, poses, t, dt):
        pid = self.pids[0]
        if not self.started:
            self.phase = '等待场景事件'
            return dict(targets={pid: self.position}, phase=self.phase, done=False)
        target = self.points[self.index] if self.points else self.position
        current = poses[pid][:2]
        if self.points and math.dist(current, target) <= arrival_radius(self, pid):
            self.visited.add(self.index + 1)
            if self.loop or self.index + 1 < len(self.points):
                self.index = (self.index + 1) % len(self.points)
                target = self.points[self.index]
        self.phase = ('待命' if not self.points else '到达'
                      if not self.loop and len(self.visited) == len(self.points) else '沿路径运动')
        return dict(targets={pid: target}, phase=self.phase, done=False)


def arrival_radius(behavior, pid):
    # Aircraft may round the waypoint under their normal motion constraints.
    return max(1., behavior.speeds[pid] * .15)


class Scene:
    def __init__(self, spec, blue, meta, core, fleet, max_ticks, tasks):
        from behavior_runtime import BehaviorRunner
        from fleet import pid_of
        from motion_contract import envelope

        self.version = spec['version']
        configs, units, self.pending = prepare(spec, blue, meta, tasks, max_ticks)
        rosters = {1: [100 + p.robot_id for p in blue], 2: [p.car_id for p in units]}
        bindings = {}
        for jid, link in spec.get('bindings', {}).items():
            opponents = rosters[3 - link.get('team_id', 1)] if self.version == 2 else []
            bindings[jid] = dict(link, targets=link['targets'] or opponents)
        assigned = {cid for link in bindings.values() for cid in link['members']}
        from .scene_reserves import pool
        self.reserve_ids = pool(spec, blue, configs, tasks)
        self.red_members = {p.car_id: p for p in units
                            if p.car_id in assigned or p.car_id in self.reserve_ids}
        task_roster = spec.get('task_roster', False)
        from traffic_contract import Traffic
        self.core, self.fleet = core, fleet
        fleet.traffic = Traffic(fleet)
        self.models = {}
        self.runners = {}
        self.events = []
        self.blocked = {}
        self.health = {}
        self.discovered = set()
        for p in [*blue, *units]:
            cid = p.team_id * 100 + p.robot_id
            red = p.team_id == 2
            pid = f'red:{cid}' if red else pid_of(p.robot_id)
            shape = envelope(p)
            self.models[cid] = dict(car_id=cid, team_id=p.team_id, pid=pid,
                                    robot_id=p.robot_id, kind=p.platform_class,
                                    pos=list(p.position), z=p.altitude_m, yaw=p.heading_rad,
                                    battery=p.battery, status=p.status, speed_mps=p.speed_mps,
                                    can_act=bool(DAMAGE_TARGETS[p.platform_class]),
                                    sensor_range_m=(p.sensor_spec or {}).get('range_m'),
                                    envelope_m=[shape[key] for key in
                                                ('length_m', 'width_m', 'height_m')])
            self.health[cid] = 2
            st = fleet.platforms.setdefault(pid, dict(pos=p.position, z=p.altitude_m,
                yaw=p.heading_rad, battery=p.battery, ammo=p.ammo, active=False, dead=False))
            st.update(pos=p.position, z=p.altitude_m, yaw=p.heading_rad)
            st['scene_profile'] = dict(kind=p.platform_class, speed=p.speed_mps,
                                       motion=p.motion_spec, enforce_profiles=True)
            if p.status in ('OFFLINE', 'LOST'):
                st['disabled'] = True
        # Assigned red units share the local scheduler. Their scene ids stay
        # separate from the numbered fleet used by external interfaces.
        from contracts_v2 import Platform
        for cid, p in self.red_members.items():
            pid = self.models[cid]['pid']
            core.platforms[pid] = Platform(
                pid=pid, kind=p.platform_class, robot_no=cid, pos=tuple(p.position),
                speed=p.speed_mps, work_rate=p.work_rate, battery=p.battery,
                payload=p.payload, sensor=p.sensor, can_climb=p.is_air,
                move_cost=p.move_cost, work_cost=p.work_cost, ammo=p.ammo or 0,
                alive=p.status=='READY', pos_topic=f'scene://{pid}/pose',
                payload_kg=p.payload_kg, sensor_spec=p.sensor_spec, motion_spec=p.motion_spec,
                endurance_s=p.endurance_s, yaw=p.heading_rad)
            fleet.home[pid] = tuple(p.position)
            if not p.is_air and hasattr(fleet, 'ground_homes'):
                fleet.ground_homes[pid] = tuple(p.position)
        for spec, p in zip(configs, units):
            if p.status != 'READY':
                continue
            cid = spec['car_id']
            pid = self.models[cid]['pid']
            if cid in self.red_members or (task_roster and spec['behavior'] == 'hold'):
                continue
            behavior = PresetBehavior(fleet.nav, pid, p.position, spec)
            cap = dict(can_climb=p.is_air, kind=p.platform_class, motion=p.motion_spec,
                       start_z=p.altitude_m, heading_initialized=True)
            self.runners[cid] = BehaviorRunner(fleet.nav, behavior,
                {pid: (*p.position, p.heading_rad)}, speeds={pid: p.speed_mps},
                caps={pid: cap}, air_nav=getattr(fleet.nav, 'air_nav', None))
        self.initial = [dict(row) for row in self.models.values()]
        self.task_events = {}
        for event in self.pending:
            if 'job_id' in event:
                row = self.task_events.setdefault(event['job_id'], dict(configured=0, triggered=0))
                row['configured'] += 1
        from .scene_tasks import SceneSchedule
        from .scene_interactions import Interactions
        self.interactions = Interactions(self) if self.version==2 else None
        self.schedule = SceneSchedule(self, bindings, tasks)
        if self.schedule.links:
            fleet.scene_schedule = core.scene_schedule = self.schedule
        core.audit.append(dict(kind='dual_team_started', sim_s=0, platforms=self.initial))

    def _emit(self, kind, tick, event, **fields):
        row = dict(kind=kind, sim_s=tick, **event, **fields)
        self.core.audit.append(row)
        self.events.append(row)

    @property
    def events_pending(self):
        return bool(self.pending or (self.interactions and self.interactions.hidden))

    def _available(self, cid):
        model = self.models[cid]
        if model['status'] in ('OFFLINE', 'LOST'):
            return False
        state = self.fleet.platforms[model['pid']]
        return not (state.get('dead') or state.get('disabled'))

    def can_damage(self, source, target):
        a, b = self.models[source], self.models[target]
        return a['team_id'] != b['team_id'] and compatible(a['kind'], b['kind'])

    def _settle(self, event, tick, impacts=None):
        source, target = event['source_car_id'], event['target_car_id']
        if not self._available(source) or not self._available(target):
            self._emit('virtual_skipped', tick, event, reason='platform_unavailable')
            return False
        if event['effect'] == 'discover':
            self.discovered.add(target)
            self._emit('virtual_discovered', tick, event)
        else:
            if not self.can_damage(source, target):
                self._emit('virtual_skipped', tick, event, reason='incompatible_platforms')
                return False
            self._emit('virtual_fire', tick, event)
            if impacts is None:
                self.apply_impact(event, tick)
            else:
                impacts.append(event)
        if event.get('automatic'):
            return True
        for cid, runner in self.runners.items():
            behavior = runner.behavior
            if f'E{behavior.start_event}' == event['event_id'] and self._available(cid):
                behavior.started = True
                self._emit('virtual_route_started', tick, event, pid=self.models[cid]['pid'],
                           car_id=cid)
        return True

    def apply_impact(self, event, tick):
        target = event['target_car_id']
        # Simultaneous animations share one health value and a single terminal event.
        if not self.can_damage(event['source_car_id'], target) or self.health[target] <= 0:
            self._emit('virtual_skipped', tick, event, reason='target_unavailable')
            return
        if event['effect'] != 'hit':
            self._emit('virtual_miss', tick, event)
            return
        self._emit('virtual_hit', tick, event)
        self.health[target] -= 1
        self._emit('virtual_damaged', tick, event, health=self.health[target])
        if self.health[target] == 0:
            pid = self.models[target]['pid']
            self._emit('virtual_disabled', tick, event, health=0, pid=pid)
            self.fleet.deactivate(pid)
            if pid in self.core.platforms:
                self.core.notify_member_lost(pid, tick)

    def advance(self, now):
        from motion_contract import ConstraintViolation
        traffic = self.fleet.traffic
        base = max(0., now - 1.)
        samples = []
        if now:
            for cid, runner in self.runners.items():
                if not self._available(cid):
                    continue
                pid = self.models[cid]['pid']
                st = self.fleet.platforms[pid]
                agent = runner.agents[pid]
                runner.traffic_peers = lambda: traffic.subjects(
                    base + getattr(runner, '_control_offset', 0.), exclude=(pid,))

                def guard(pid, offset, dt, before, after, commit=True):
                    if commit:
                        traffic.commit(pid, base+offset, dt, before, after)
                    else:
                        traffic.check(pid, agent.kind, base+offset, dt, before, after)

                runner.transition_guard = guard
                runner.time = base
                reason = None
                try:
                    runner.step()
                    if runner.events and runner.events[-1].get('kind') == 'motion_constraint_failed':
                        reason = runner.events[-1].get('reason')
                except ConstraintViolation as error:
                    reason = str(error)
                if reason and reason != self.blocked.get(pid):
                    self._emit('virtual_motion_blocked', now, {}, pid=pid, reason=reason)
                self.blocked[pid] = reason
                if reason:
                    runner.behavior.phase = '运动受阻'
                st.update(pos=(agent.x, agent.y), z=agent.z, yaw=agent.yaw,
                          _motion_v=agent.air_v if agent.can_climb else agent.ground_v,
                          _motion_target=agent.target)
                samples_to_save = [s for s in runner.samples if round(s['t']*10) % 5 == 0]
                if runner.samples and runner.samples[-1] not in samples_to_save:
                    samples_to_save.append(runner.samples[-1])
                for sample in samples_to_save:
                    x, y, yaw, z = sample['agents'][pid]
                    samples.append(dict(pid=pid, t=sample['t'], pos=[x, y], yaw=yaw,
                                        z=z, phase=sample['phase']))
                runner.samples.clear()
                runner.events.clear()
        if samples:
            self.core.audit.append(dict(kind='dual_team_samples', sim_s=now, samples=samples))
        if self.interactions:
            self.interactions.advance(now)
            return
        remaining = []
        for event in self.pending:
            runner = self.runners.get(event.get('arrival_car_id'))
            triggered = (event['at_s'] <= now if 'at_s' in event else
                         runner is not None and event['waypoint'] in runner.behavior.visited)
            if triggered:
                jid = event.get('job_id')
                if jid in self.schedule.links:
                    status = self.core.jobs[jid].status
                    if status in ('succeeded', 'failed', 'excluded'):
                        self._emit('virtual_skipped', now, event, reason='task_finished')
                        continue
                    if not self.schedule.groups.get(jid):
                        remaining.append(event)
                        continue
                outcome = self._settle(event, now)
                if outcome and 'job_id' in event:
                    self.task_events[event['job_id']]['triggered'] += 1
            else:
                remaining.append(event)
        self.pending = remaining

    def report(self):
        platforms = []
        for cid, model in self.models.items():
            st = self.fleet.platforms[model['pid']]
            runner = self.runners.get(cid)
            status = ('LOST' if st.get('dead') else 'OFFLINE' if st.get('disabled') else
                      'DAMAGED' if self.health[cid] < 2 else model['status'])
            platforms.append(dict(model, pos=list(st['pos']), z=st['z'], yaw=st['yaw'],
                                  status=status, health=self.health[cid], max_health=2,
                                  phase=runner.behavior.phase if runner and status != 'LOST' else None))
        return dict(version=self.version, bindings=self.schedule.bindings, tasks=self.schedule.report(),
                    tracking_subtasks=self.schedule.tracking_subtasks,
                    platforms=platforms, events=self.events, task_events=self.task_events,
                    pending_event_ids=[e['event_id'] for e in self.pending])
