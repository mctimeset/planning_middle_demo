# -*- coding: utf-8 -*-
"""behavior_runtime.py —— 把行为状态机接到运动层（逐拍 Twist + A* 路径）。

分层：
  behaviors.py     只决定"下一目标点/阶段/事件"（纯决策，可单测）
  city_nav.py      只负责"目标点 → 绕障路径 → 逐拍速度"（纯几何）
  本文件           把两者接起来：每 1 个仿真步执行一次行为决策，步内用
                   10 拍 × 0.1 s 的闭环跟随把平台开到目标点，记录轨迹。

里程与时间口径：1 个仿真步 = 1 s（与 planning_middle_demo 的整数步一致），
步内控制周期 0.1 s。平台速度按 m/s 配置，每拍位移为 speed × 0.1 米。
"""
import math
from dataclasses import dataclass, field

import city_nav
from city_nav import PathFollower, distance
from motion import AirLoiter, Pose
from vehicle_kinematics import approach, clamp_angle, limits_for, turn_radius_for


@dataclass
class AgentState:
    pid: str
    x: float
    y: float
    yaw: float = 0.0
    speed: float = 0.8
    z: float = 0.0              # 当前高度（场景单位/米）
    altitude: float = 0.0       # 巡航高度：0 = 地面平台
    can_climb: bool = False
    kind: str = ''
    environment: str = ''
    path: list = field(default_factory=list)
    index: int = 0
    follow: object = None
    target: list = None
    loiter: object = None
    path_meta: dict = None
    odometer: float = 0.0      # 累计行程（场景单位），供能耗记账
    air_v: float = 0.0
    ground_v: float = 0.0
    target_moving: bool = False
    target_vel: tuple = (0.0, 0.0)
    target_time: float = 0.0
    target_moving_until: float = 0.0
    loiter_target: tuple = None
    loiter_requested_radius: float = None
    heading_initialized: bool = False
    threat_exit_target: list = None
    last_route_plan_t: float = -1e9
    steering_target: tuple = None
    motion_spec: dict = field(default_factory=dict)

    @property
    def pose(self):
        return (self.x, self.y, self.yaw)


class BehaviorRunner:
    def __init__(self, nav, behavior, starts, speeds=None, dt=0.1,
                 ticks_per_step=10, caps=None, air_nav=None,
                 formation=False, planned_paths=None):
        self.nav = nav
        self.air_nav = air_nav
        self.behavior = behavior
        self.continuous = getattr(behavior, 'continuous', False)
        self.strict_flight = bool(behavior.params.get('enforce_flight_envelope'))
        self.enforce_profiles = bool(behavior.params.get('enforce_platform_profiles') or
                                     getattr(nav,'enforce_platform_profiles',False))
        self.strict_flight = self.strict_flight or self.enforce_profiles
        self.transition_guard = None
        self.traffic_peers = lambda: []
        self.dt = dt
        self.ticks_per_step = ticks_per_step
        speeds = speeds or {}
        caps = caps or {}
        air_alt = (behavior.params.get('air_altitude') or {})
        self.agents = {}
        for pid, start in starts.items():
            cap = caps.get(pid) or {}
            can_climb = bool(cap.get('can_climb'))
            base_z = float(cap.get('start_z') or 0.0)
            altitude = (max(base_z, float(air_alt.get(pid, base_z)))
                        if can_climb else 0.0)
            if self.enforce_profiles and can_climb:
                limits=limits_for(__import__('types').SimpleNamespace(kind=str(cap.get('kind') or 'QUAV'),motion_spec=cap.get('motion') or {}),float(speeds.get(pid,.8)))
                if not limits.min_altitude_agl <= altitude <= limits.max_altitude_agl:
                    raise ValueError('platform_altitude_out_of_range')
            self.agents[pid] = AgentState(
                pid=pid, x=float(start[0]), y=float(start[1]),
                yaw=float(start[2]) if len(start) > 2 else 0.0,
                speed=float(speeds.get(pid, 0.8)),
                z=base_z, altitude=altitude, can_climb=can_climb,
                kind=str(cap.get('kind') or ''),
                environment=str((cap.get('motion') or {}).get(
                    'environment') or ''),
                motion_spec=cap.get('motion') or {},
                air_v=((limits.min_continuous_speed
                        if self.enforce_profiles else .75*float(speeds.get(pid,.8)))
                       if can_climb and altitude > 0 else 0.0),
                heading_initialized=bool(
                    cap.get('heading_initialized', False)))
            # Station keeping dithers the motion target inside a window that
            # can be wider than arrive_tol (hold posts patrol laterally).
            # Traffic peers judge "parked" against that whole window.
            window_fn = getattr(behavior, 'motion_window', None)
            self.agents[pid].arrive_tol = (
                float(window_fn(pid)) if callable(window_fn)
                else float(behavior.params.get('arrive_tol') or 0.0))
        self.time = 0.0
        self.samples = []
        self.events = []
        self.routes = []
        self._follower = PathFollower()
        # 每台平台一个跟随器：``PathFollower.max_linear`` 是"场景单位/秒"，
        # 若所有平台共用默认 0.8，就会把 4.1 编成表里的 8 m/s 地面平台、
        # 30 m/s 飞机全部压成 0.8 m/s——小场景看不出来，几百米的封控区里
        # 拦截组永远追不上目标。默认值只留作未登记速度时的兜底。
        self._followers = {}
        # 同一架飞机可能连续多拍收到同一逻辑航点；只在投影首次变化时
        # 记一次事件，避免把诊断信息刷满事件列表。
        self._last_safe_targets = {}
        self._last_snapped_targets = {}
        # Cross-job ground coordination is supplied by MockFleet once per
        # simulation step.  Each job owns a separate runner, so without this
        # snapshot two tasks can route different platforms through the same
        # street at the same time and visually stack them.
        self.peer_ground_positions = {}
        # Optional per-peer context for the parked-window judgement above.
        self.platform_kinds = {}
        self.peer_arrive_tols = {}
        # Real per-peer cruise caps and measured speeds.  A synthetic peer
        # with a placeholder speed misjudges both the pivot capability and
        # the crossing-yield horizon of the platform it represents.
        self.peer_speeds = {}
        self.peer_ground_speeds = {}
        # 行为层给出的"限速系数"（默认 1.0 = 平台全速）
        self._speed_scale = {}
        # 空中平台的盘旋限速单独放一张表：地面跟随器读 _speed_scale，
        # 空中直飞读这张，互不干扰（封控/坚守的既有速度不受影响）。
        self._air_speed_scale = {}
        # Fixed-wing stations that overlap in plan view are assigned stable
        # concentric rings.  The registry is keyed by the exact member set so
        # a rebuilt loiter keeps the same centre/radius instead of leapfrogging
        # to the next ring every time.
        self._air_orbit_groups = {}
        # A moving target can change by tens of centimetres on every 0.1 s
        # control tick.  Re-running a full A* search at that cadence makes the
        # software look frozen and produces a dense fan of path segments.  The
        # route remains valid between updates; force=True and explicit
        # planned_routes still bypass this throttle when safety requires it.
        self.dynamic_replan_interval_s = 1.0
        self.behavior.speeds = speeds
        self._last_phase = None
        self._job = behavior.job_id
        self._site = list(behavior.site)
        self._inside = False
        self.behavior.station_holds = self._station_holds
        from task_area_motion import TaskAreaMotion
        self.task_motion=TaskAreaMotion(self)
        self.ingress_formation = None
        if formation:
            from formation_motion import IngressFormation
            self.ingress_formation = IngressFormation(self, planned_paths)
        from quad_coordination import QuadSlots
        self.quad_slots = QuadSlots(self) if self.enforce_profiles else None

    def _station_holds(self, pid, target, tolerance=0.35):
        agent = self.agents.get(pid)
        if agent and getattr(agent,'_task_station_loop',None):
            return distance(target,agent._task_station_anchor)<=tolerance
        return bool(agent and agent.can_climb and agent.z > 0
                    and agent.loiter
                    and (agent.loiter.matches(target, tolerance)
                         or (agent.loiter_target is not None
                             and distance(target, agent.loiter_target)
                             <= tolerance))
                    and distance((agent.x, agent.y), agent.loiter.center)
                    <= agent.loiter.radius + 0.5)

    def _set_air_loiter(self, agent, target, radius=None):
        if agent.kind == 'QUAV':
            self._set_target(agent,target)
            return
        target = [float(target[0]), float(target[1])]
        default_radius = getattr(
            self.behavior, 'air_orbit_radius_effective_m', None)
        if self.behavior.phase == '撤离':
            # Withdrawal targets are destinations, not observation stations.
            # Reusing the 45+ m observation orbit here made aircraft circle far
            # outside the withdrawal point until the deadline expired.
            default_radius = self.behavior.params.get(
                'withdraw_air_orbit_radius_m', 8.0)
        elif default_radius is None:
            default_radius = self.behavior.params.get(
                'air_orbit_radius_m', 3.0)
        # ``air_orbit_radius_m=0`` means "derive the orbit from the configured
        # station speed and bank angle" in the task behaviours.  Passing that
        # zero straight to AirLoiter used to collapse the circle to its 0.5 m
        # safety floor.  A 30 m/s fixed wing then had to obey the yaw-rate
        # limit, slowing to 0.95 * 0.35 * 0.5 = 0.166 m/s and taking about a
        # minute to reach a station only a few metres away.  Resolve the
        # automatic radius here, before AirLoiter applies its kinematic limit.
        configured_radius = float(default_radius or 0.0)
        if radius is not None:
            radius = float(radius)
        elif configured_radius > 0.0:
            radius = configured_radius
        else:
            orbit_speed = max(0.2, float(
                self.behavior.params.get(
                    'air_orbit_speed_mps',
                    min(6.0, agent.speed) if not self.strict_flight
                    else agent.speed)))
            bank = math.radians(max(5.0, min(45.0, float(
                self.behavior.params.get('air_bank_deg', 15.0)))))
            radius = min(
                80.0,
                max(10.0, orbit_speed * orbit_speed
                    / (9.8 * math.tan(bank))))
        radius = (float(radius)
                  if radius is not None else
                  float(default_radius))
        requested_radius = radius
        if self.strict_flight:
            limits = limits_for(agent, agent.speed)
            yaw_limit = min(limits.max_yaw_rate, float(
                self.behavior.params.get(
                    'air_max_yaw_rate', limits.max_yaw_rate)))
            radius = max(radius, limits.min_turn_radius,
                         agent.speed / (.95*yaw_limit))
        agent.loiter_requested_radius = requested_radius
        center = list(target)
        # Two fixed-wing stations can be only a few tens of metres apart
        # while the certified turn radius is ~180 m.  Their independent
        # circles then overlap almost completely and replay shows repeated
        # crossing loops even though each controller is individually valid.
        # Put overlapping fixed-wing orbits on one centre with a radial
        # separation; concentric tracks cannot intersect.
        coordinated_orbit = False
        orbit_direction = None
        if agent.kind == 'PLANE' and agent.altitude > 0:
            peer_orbits = []
            for other in self.agents.values():
                if (getattr(other, 'disabled', False) or other.pid == agent.pid or other.kind != 'PLANE'
                        or other.altitude <= 0
                        or getattr(other, 'loiter', None) is None):
                    continue
                peer_center = getattr(other.loiter, 'center', None)
                peer_radius = float(
                    getattr(other.loiter, 'radius', 0.0) or 0.0)
                if peer_center is None or peer_radius <= 0.0:
                    continue
                overlap = max(peer_radius, radius) * 0.9
                if distance(center, peer_center) > overlap:
                    continue
                peer_orbits.append((other.pid, peer_center, peer_radius))
            if peer_orbits:
                coordinated_orbit = True
                from motion_contract import envelope
                try:
                    body = float(envelope(agent.kind)['footprint_radius_m'])
                except (ValueError, KeyError):
                    body = 8.0
                separation = max(
                    float(self.behavior.params.get(
                        'air_orbit_radial_separation_m') or 0.0),
                    2.0 * body + 10.0)
                members = tuple(sorted(
                    [agent.pid] + [item[0] for item in peer_orbits]))
                group = self._air_orbit_groups.get(members)
                if group is None:
                    # The innermost current orbit defines the shared centre;
                    # ties use the lowest pid so the result is deterministic.
                    _peer, peer_center, peer_radius = min(
                        peer_orbits, key=lambda item: (item[2], item[0]))
                    group = dict(
                        center=(float(peer_center[0]), float(peer_center[1])),
                        base_radius=min(
                            [item[2] for item in peer_orbits] + [radius]),
                        separation_m=separation,
                    )
                    self._air_orbit_groups[members] = group
                center = list(group['center'])
                rank = members.index(agent.pid)
                separation = float(group['separation_m'])
                radius = float(group['base_radius']) + rank * separation
                peer = next(item for item in peer_orbits
                            if item[0] != agent.pid)
                peer_agent = self.agents.get(peer[0])
                orbit_direction = getattr(
                    getattr(peer_agent, 'loiter', None), 'direction', None)
                agent.loiter_target = None
                coordinated = dict(
                    peer=peer[0],
                    group=list(members),
                    ring=rank,
                    center_m=[round(center[0], 2), round(center[1], 2)],
                    radius_m=round(radius, 2),
                    radial_separation_m=round(separation, 2),
                )
                if getattr(agent, '_air_orbit_coordinated', None) != coordinated:
                    agent._air_orbit_coordinated = coordinated
                    self.events.append(dict(
                        t=round(self.time, 2),
                        kind='air_orbit_coordinated',
                        job_id=self._job,
                        pid=agent.pid,
                        **coordinated))
        threat_map = (getattr(self.nav, 'air_threat_map', None)
                      or self.air_nav)

        def clear(candidate, orbit_radius):
            if threat_map is None and not self.strict_flight:
                return True
            samples = max(24, int(math.ceil(
                2.0 * math.pi * orbit_radius / 1.0)))
            for index in range(samples):
                angle = 2.0 * math.pi * index / samples
                point = (candidate[0] + orbit_radius * math.cos(angle),
                         candidate[1] + orbit_radius * math.sin(angle))
                if not (self._air_point_clear(agent, point) if self.strict_flight
                        else threat_map.free(point)):
                    return False
            return True

        if self.strict_flight and requested_radius == 0.0:
            # Enter a cooperative hold tangentially from the actual pose.
            # A circle centered on the aircraft first requires a radial
            # capture maneuver, which can overshoot a nearby map boundary.
            # Both tangent circles preserve the current heading and radius.
            tangent_centers = [
                [agent.x-sign*radius*math.sin(agent.yaw),
                 agent.y+sign*radius*math.cos(agent.yaw)]
                for sign in (1.0, -1.0)
            ]
            tangent = next((candidate for candidate in tangent_centers
                            if clear(candidate, radius)), None)
            if tangent is not None:
                center = tangent

        if not clear(center, radius) and not coordinated_orbit:
            logical = getattr(agent, '_requested_target', target)
            dx, dy = center[0] - logical[0], center[1] - logical[1]
            norm = math.hypot(dx, dy)
            if norm <= 1e-9:
                dx, dy, norm = 1.0, 0.0, 1.0
            for offset in (0.5 * index for index in range(1, 61)):
                candidate = [
                    center[0] + dx / norm * offset,
                    center[1] + dy / norm * offset]
                if clear(candidate, radius):
                    center = candidate
                    break
            else:
                for trial in (() if self.strict_flight else (1.5, 1.0, 0.5)):
                    if clear(center, trial):
                        radius = trial
                        break
        if (self.strict_flight and not coordinated_orbit
                and not clear(center, radius)):
            candidates = [(target[0]+offset*math.cos(angle), target[1]+offset*math.sin(angle))
                for offset in (radius*.5, radius, radius*2)
                for angle in (i*math.pi/4 for i in range(8))]
            center = next((list(point) for point in candidates if clear(point, radius)), None)
            if center is None:
                self.behavior.result = dict(overall='failed', termination='air_orbit_infeasible',
                    coverage=(self.behavior.coverage() if hasattr(self.behavior, 'coverage') else 0.0),
                    coverage_target=self.behavior.params.get('coverage_target', 1.0))
                self.behavior.emit('air_motion_infeasible', pid=agent.pid,
                                   reason='找不到符合转弯能力的安全盘旋区域')
                self.behavior._finish('air_orbit_infeasible')
                return
        safe_transition = (
            threat_map.segment_free if threat_map is not None else None)
        if (threat_map is not None and not coordinated_orbit
                and distance((agent.x, agent.y), center) > radius + 1.0):
            # A holding circle may be safe while its entry from the current
            # pose crosses a blocked region. Fly the validated approach first;
            # a distant circle's radial controller has no path around it and
            # would keep pressing against the same boundary indefinitely.
            agent.loiter = None
            agent.loiter_target = None
            self._set_target(agent, center)
            return
        limits = limits_for(agent, agent.speed)
        if self.strict_flight:
            yaw_rate = min(limits.max_yaw_rate, float(
                self.behavior.params.get('air_max_yaw_rate', limits.max_yaw_rate)))
            yaw_accel = min(limits.max_yaw_accel, float(
                self.behavior.params.get('air_max_yaw_accel', limits.max_yaw_accel)))
            orbit_speed = max(limits.min_continuous_speed,
                              agent.speed * self._air_speed_scale.get(
                                  agent.pid, 1.0))
            # The physical radius must carry the minimum continuous speed at
            # the certified yaw limit; otherwise AirLoiter rejects the orbit.
            radius = max(radius, orbit_speed / (0.95 * yaw_rate) + 0.01)
        else:
            yaw_rate = float(self.behavior.params.get(
                'air_max_yaw_rate', 0.35))
            yaw_accel = float(self.behavior.params.get(
                'air_max_yaw_accel', 0.45))
            orbit_speed = agent.speed
        agent.loiter = AirLoiter(
            center, orbit_speed, radius=radius,
            max_yaw_rate=yaw_rate,
            max_yaw_accel=yaw_accel,
            safe_transition=safe_transition,
            min_speed=(limits.min_continuous_speed
                       if self.strict_flight else 0.0),
            initial_speed=agent.air_v if self.strict_flight else None,
            max_accel=limits.max_accel,
            max_decel=limits.max_decel,
            direction=orbit_direction)
        agent.loiter_target = tuple(target)

    def _align_initial_air_heading(self, agent, path):
        """Align a newly launched aircraft once, before its first translation."""
        if (not agent.can_climb or agent.altitude <= 0
                or agent.odometer > 1e-6
                or agent.heading_initialized):
            return
        start = (agent.x, agent.y)
        for point in (path or [])[1:]:
            dx, dy = float(point[0]) - start[0], float(point[1]) - start[1]
            if math.hypot(dx, dy) > 0.1:
                agent.yaw = math.atan2(dy, dx)
                agent.air_turn_rate = 0.0
                agent.heading_initialized = True
                return

    # ---- 目标点 → 路径 ----
    def replace_agent(self, old_pid, new_pid, start, speed, caps=None):
        """编成内改派：把行为状态机里的一个席位换到新平台。

        新平台从自己的当前位姿开始（不是旧平台的位姿），行为层随后按原
        角色/扇区/检查点给它派活；旧平台的跟随器、限速与盘旋状态清掉。
        """
        self.agents.pop(old_pid, None)
        self.behavior._effective_targets.pop(old_pid, None)
        cap = caps or {}
        can_climb = bool(cap.get('can_climb'))
        base_z = float(cap.get('start_z') or 0.0)
        air_alt = (self.behavior.params.get('air_altitude') or {})
        altitude = (max(base_z, float(air_alt.get(new_pid, base_z)))
                    if can_climb else 0.0)
        self.agents[new_pid] = AgentState(
            pid=new_pid, x=float(start[0]), y=float(start[1]),
            yaw=float(start[2]) if len(start) > 2 else 0.0,
            speed=float(speed), z=base_z, altitude=altitude,
            can_climb=can_climb, kind=str(cap.get('kind') or ''),
            air_v=cap.get('air_v', 0.0))
        self._followers.pop(old_pid, None)
        self._speed_scale.pop(old_pid, None)
        self._air_speed_scale.pop(old_pid, None)
        if hasattr(self.behavior, 'speeds'):
            self.behavior.speeds[new_pid] = float(speed)
        if hasattr(self.behavior, 'platform_caps'):
            self.behavior.platform_caps.pop(old_pid, None)
            self.behavior.platform_caps[new_pid] = dict(cap)
        if hasattr(self.behavior, 'replace_agent'):
            self.behavior.replace_agent(old_pid, new_pid, can_climb)
        return self.agents[new_pid]


    def _climb_rate(self):
        """爬升率（场景单位/步）；参数可调，缺省 8，约 0.8/拍。"""
        try:
            return max(1.0, float((self.behavior.params or {}).get('climb_rate', 8.0)))
        except (TypeError, ValueError):
            return 8.0

    def _log_route_failed(self, agent, target, reason):
        key = (agent.pid, round(target[0], 2), round(target[1], 2), reason)
        previous = getattr(self, '_last_route_failures', None)
        if previous is None:
            self._last_route_failures = previous = {}
        if key != previous.get(agent.pid):
            previous[agent.pid] = key
            self.events.append(dict(t=round(self.time, 2), kind='route_failed',
                                    job_id=self._job, pid=agent.pid,
                                    reason=reason, target=target))

    def _plan_leg(self, agent, target):
        """规划一段路。出发点落在膨胀障碍里时吸附到最近可通行点再试。

        替身模式时代由 approach 路线的 nearest_free 兜底（mock_fleet 同款）；
        行为层改为从原始位姿直接起跑后必须自己兜：simple_city 的 J6 巡逻
        曾因 rover_01 出生点在膨胀圈内，start_in_obstacle 后永久 0 进度，
        该平台一直占着不放，连带 J5 每轮都因"成员忙"派不出去。吸附位移
        用 start_snapped 事件显式记录，不悄悄挪点、不计里程。
        """
        threat_plan = self._plan_threat_aware(agent, target, is_air=False)
        if threat_plan is not None:
            return threat_plan
        if getattr(self.nav, 'prefer_scoped_router', False):
            # Dense imported maps contain hundreds of real footprints.  The
            # unified 5 m risk router shares its grid cache with planning and
            # is materially faster than rebuilding a 1 m city NavMap for every
            # behavior leg.  Fall through to NavMap only if this route fails.
            scoped = self._plan_scoped_route(
                agent, target, is_air=False)
            if self.enforce_profiles and scoped is not None:
                return scoped
            if scoped is not None and len(scoped.get('path') or []) >= 2:
                return scoped
        # 连续巡逻与侦察用平滑后的折点，避免密集短航点在高速转向时诱发绕点。
        options = dict(densify=0 if self.continuous else 0.5,
                       corner_radius=turn_radius_for(agent.kind or 'UGV', agent.speed))
        try:
            return self.nav.plan((agent.x, agent.y), target, **options)
        except city_nav.NavError as exc:
            if str(exc) != 'start_in_obstacle':
                self._log_route_failed(agent, target, str(exc))
                return None
            try:
                snapped, offset = self.nav.nearest_free(
                    (agent.x, agent.y), max_radius=6.0)
            except city_nav.NavError:
                self._log_route_failed(agent, target, str(exc))
                return None
            self.events.append(dict(
                t=round(self.time, 2), kind='start_snapped',
                job_id=self._job, pid=agent.pid,
                from_pose=[round(agent.x, 2), round(agent.y, 2)],
                to=[round(snapped[0], 2), round(snapped[1], 2)],
                offset=round(offset, 2),
                note='出生/当前点在膨胀障碍内，吸附到最近可通行点'))
            agent.x, agent.y = float(snapped[0]), float(snapped[1])
            try:
                return self.nav.plan((agent.x, agent.y), target, **options)
            except city_nav.NavError as exc2:
                self._log_route_failed(agent, target, str(exc2))
                return None

    def _plan_air_leg(self, agent, target):
        """规划空中平台到下一行为目标的避威胁折线。

        空地共用的 NavMap 不能直接复用：对空威胁不应阻塞地面平台，
        对地威胁也不应改变飞行路线。这里只使用 air/all 作用域的威胁图。
        """
        scoped_plan = self._plan_scoped_route(
            agent, target, is_air=True)
        if scoped_plan is not None:
            return scoped_plan
        if self.air_nav is None:
            return None
        try:
            return self.air_nav.plan((agent.x, agent.y), target, densify=0)
        except city_nav.NavError as exc:
            self._log_route_failed(agent, target, str(exc))
            return None

    def _plan_scoped_route(self, agent, target, is_air):
        """按地面/空中和巡航高度规划硬障碍与威胁航段。"""
        avoid_threats = bool(getattr(self.nav, 'avoid_threats', False))
        router = (getattr(self.nav, 'threat_router', None)
                  if avoid_threats
                  else getattr(self.nav, 'route_router', None))
        if is_air:
            router = getattr(self.nav, 'air_motion_router', None) or router
        if router is None:
            return None
        start = (agent.x, agent.y)
        goal = (float(target[0]), float(target[1]))
        try:
            route = router.route(
                start, goal, is_air=bool(is_air),
                altitude_m=agent.altitude if is_air else None,
                platform=agent if self.enforce_profiles or (is_air and self.strict_flight) else None)
        except ValueError as exc:
            self._log_route_failed(agent, target, 'threat_route:%s' % exc)
            # 暴露度模式没有安全路径时停在当前位置。退回直飞/直走会把
            # 已确认的风险规避重新变成穿区路线。
            return dict(
                path=[[agent.x, agent.y]],
                length=0.0,
                straight_length=distance(start, goal),
                straight_line_ok=False,
                min_clearance=None,
                mode='threat_route_blocked',
                route_source='threat_aware_route')
        agent._route_router = router
        return dict(
            path=[[float(p[0]), float(p[1])] for p in route.path],
            length=route.length_m,
            straight_length=distance(start, goal),
            straight_line_ok=bool(len(route.path) == 2),
            min_clearance=(router.margin_m
                           if is_air and router is getattr(self.nav, 'air_motion_router', None)
                           else router.threat_clearance_m),
            mode=(('air_threat_astar' if avoid_threats else 'air_scope_route')
                  if is_air else 'ground_threat_astar'),
            route_source=('threat_aware_route' if avoid_threats
                          else 'scoped_route'))

    def _plan_threat_aware(self, agent, target, is_air):
        """暴露度目标仍使用带安全间隔的威胁路由器。"""
        if not getattr(self.nav, 'avoid_threats', False):
            return None
        return self._plan_scoped_route(agent, target, is_air)

    def _safe_air_target(self, agent, target):
        """把空中行为目标投影到 air/all 威胁区外。

        盘旋、环绕观察等行为可能在威胁区内生成下一拍目标。若直接交给
        ``NavMap.plan``，规划会以 ``goal_in_obstacle`` 失败，调用方随后
        退回直飞，飞机就会从威胁区中间穿过去。
        """
        threat_map = (
            getattr(self.nav, 'air_threat_map', None)
            or self.air_nav)
        if (target is None or threat_map is None
                or not agent.can_climb or agent.altitude <= 0):
            return target
        try:
            # A point projected only a few centimetres outside an inflated
            # threat boundary is technically safe but impossible for a
            # rate-limited fixed-wing aircraft to hold.  Keep a goal margin
            # that leaves enough room to turn and establish a stable orbit.
            # The value can be tuned by the scenario without changing the
            # threat semantics.
            goal_margin = max(
                0.0, float((self.behavior.params or {}).get(
                    'air_goal_clearance_m', 3.0)))
            safe_radius = max(
                float(getattr(threat_map, 'radius', 0.0) or 0.0),
                float(getattr(threat_map, 'radius', 0.0) or 0.0)
                + goal_margin)
            if threat_map.free(target, radius=safe_radius):
                return target
            x0, y0, x1, y1 = threat_map.bounds
            span = max(float(x1) - float(x0), float(y1) - float(y0))
            safe, _ = threat_map.nearest_free(
                target, max_radius=max(8.0, span), step=0.25,
                radius=safe_radius)
            return safe
        except city_nav.NavError as exc:
            self._log_route_failed(agent, target, 'safe_air_goal:%s' % exc)
            # 找不到安全目标时停在当前位置，不能为追赶不合法目标而主动
            # 飞入适用威胁区。
            return [agent.x, agent.y]

    def _air_boundary_map(self):
        return (getattr(self.nav, 'air_threat_map', None)
                or self.air_nav)

    def _safe_motion_target(self, agent, target):
        """Move a station the smallest distance its own envelope can occupy.

        Behaviours derive stations on the fly (gate centres, boundary
        samples, sight-line posts).  A wide platform can sit partly inside a
        building at that derived point even though the planner's nominal
        target was clear, and the next control tick then rejects the whole
        attempt as ``platform_envelope_blocked``.  Snapping with the
        platform's own profile router keeps station semantics while making
        the point physically executable.
        """
        if target is None or not getattr(self, 'enforce_profiles', False):
            return target
        scoped = (self._air_router() if agent.can_climb
                  else getattr(self.nav, 'route_router', None))
        if scoped is None:
            return target
        point = (float(target[0]), float(target[1]))
        z = (float(getattr(agent, 'altitude', 0.0) or 0.0)
             if agent.can_climb else 0.0)
        try:
            router = scoped.profile_router(agent)
            turn_free=getattr(scoped,'profile_turn_free',None)
            def clear(candidate):
                candidate=tuple(candidate[:2])
                return (scoped.profile_segment_free(candidate,candidate,agent,z,z)
                        and (agent.can_climb or router.point_free(candidate)
                             and (turn_free is None or turn_free(candidate,agent))))
            if clear(point):return target
            cache=getattr(self,'_ground_station_cache',{})
            cache_key=(agent.pid,point)
            snapped=cache.get(cache_key)
            if snapped is None:
                snapped=router.nearest_free(point,is_air=bool(agent.can_climb),
                    altitude_m=z if agent.can_climb else None)
                if not agent.can_climb and not clear(snapped):
                    snapped=None
                    for radius in (.5,1,2,4,8,12,20,32):
                        for index in range(16):
                            theta=2*math.pi*index/16
                            candidate=(point[0]+radius*math.cos(theta),
                                       point[1]+radius*math.sin(theta))
                            if clear(candidate):snapped=list(candidate);break
                        if snapped is not None:break
                    if snapped is None:return target
                if len(cache)>=4096:cache.clear()
                cache[cache_key]=snapped
                self._ground_station_cache=cache
        except Exception:
            return target
        key = (agent.pid, round(point[0], 2), round(point[1], 2))
        if key != self._last_snapped_targets.get(agent.pid):
            self._last_snapped_targets[agent.pid] = key
            self.events.append(dict(
                t=round(self.time, 2), kind='target_clearance_snap',
                job_id=self._job, pid=agent.pid,
                requested=[round(point[0], 2), round(point[1], 2)],
                effective=[round(float(v), 2) for v in snapped]))
        return snapped

    def _air_router(self):
        return (getattr(self.nav, 'air_motion_router', None)
                or getattr(self.nav, 'route_router', None))

    def _air_point_clear(self, agent, point):
        """Height-aware hard-obstacle and explicit air-threat check."""
        if not agent.can_climb or agent.altitude <= 0:
            return True
        router = self._air_router()
        if self.enforce_profiles and router is not None:
            return router.profile_segment_free(point,point,agent,agent.altitude,agent.altitude)
        if router is not None and hasattr(router, 'point_free'):
            if not router.point_free(
                    point, is_air=True, altitude_m=agent.altitude):
                return False
        boundary = self._air_boundary_map()
        return boundary is None or boundary.free(point)

    def _air_segment_clear(self, agent, start, end):
        """Reject turns that would enter a building below the cruise level."""
        if not agent.can_climb or agent.altitude <= 0:
            return True
        router = self._air_router()
        if self.enforce_profiles and router is not None:
            return router.profile_segment_free(start,end,agent,agent.altitude,agent.altitude)
        if router is not None and hasattr(router, 'segment_free'):
            if not router.segment_free(
                    start, end, is_air=True, altitude_m=agent.altitude):
                return False
        boundary = self._air_boundary_map()
        return boundary is None or boundary.segment_free(start, end)

    def _plan_air_local(self, agent, goal):
        """Build a short recovery leg against buildings and air threats."""
        start = (agent.x, agent.y)
        router = self._air_router()
        if router is not None:
            try:
                return [[float(point[0]), float(point[1])]
                        for point in router.route(
                            start, goal, is_air=True,
                            altitude_m=agent.altitude,
                            platform=agent if self.strict_flight else None).path]
            except ValueError:
                pass
        boundary = self._air_boundary_map()
        if boundary is None:
            return None
        try:
            return [[float(point[0]), float(point[1])]
                    for point in boundary.plan(
                        start, goal, densify=0)['path']]
        except city_nav.NavError:
            return None

    def _follower_for(self, pid):
        follower = self._followers.get(pid)
        if follower is None:
            agent = self.agents.get(pid)
            speed = float(getattr(agent, 'speed', 0.8) or 0.8)
            # 跟随器参数要跟速度同量级：一拍走 ``speed*dt`` 米，若航点容差
            # 只有 0.35 m，高速平台会"一步跨过航点"，前瞻点落到身后，于是
            # 原地打转。容差/前瞻按每拍位移放大，小场景（0.8 m/s）保持原值。
            limits = limits_for(agent, speed)
            step_move = max(speed * self.dt, 1e-3)
            follower = PathFollower(
                max_linear=max(0.2, speed),
                max_angular=limits.max_yaw_rate,
                max_linear_accel=limits.max_accel,
                max_linear_decel=limits.max_decel,
                max_angular_accel=limits.max_yaw_accel,
                max_lateral_accel=limits.max_lateral_accel,
                lookahead=max(1.0, 3.0 * step_move),
                waypoint_tol=max(0.35, 1.6 * step_move))
            self._followers[pid] = follower
        # 行为层可以给"限速系数"：区域封控的占位/门哨在岗时按巡逻速度走，
        # 前出拦阻恢复全速。跟随器缓存复用，这里每步刷新上限即可。
        agent = self.agents.get(pid)
        if agent is not None:
            scale = float(self._speed_scale.get(pid, 1.0))
            follower.max_linear = max(0.2, float(agent.speed) * scale)
        return follower

    def _ground_separation_scale(self, agent):
        """Ease a trailing ground platform when it closes on its leader.

        Static A* paths only avoid map obstacles, so several platforms routed
        through the same corridor can share almost the same centre line.  The
        planner's staging slots are distinct, but the bodies still overlap for
        tens of seconds while catching up.  Compare remaining target distance
        and yield to the platform already ahead along the route.  This is a
        small longitudinal speed guard: it keeps the convoy separated without
        changing the planned target or adding another artificial wait.
        """
        if agent.can_climb and agent.altitude > 0 or agent.target is None:
            return 1.0
        ground = [
            other for other in self.agents.values()
            if other.pid != agent.pid
            and not getattr(other, 'disabled', False)
            and not (other.can_climb and other.altitude > 0)
        ]
        if not ground and not self.peer_ground_positions:
            return 1.0
        from traffic_contract import peer_is_parked
        from types import SimpleNamespace
        nav_radius = max(0.0, float(getattr(self.nav, 'radius', 0.0) or 0.0))
        safe_gap = max(3.0, nav_radius * 2.8)
        stop_gap = max(1.6, nav_radius * 1.5)
        own_remaining = distance((agent.x, agent.y), agent.target)
        scale = 1.0
        for other in ground:
            gap = distance((agent.x, agent.y), (other.x, other.y))
            if gap >= safe_gap:
                continue
            if other.target is None:
                other_ahead = other.pid < agent.pid
            else:
                other_remaining = distance((other.x, other.y), other.target)
                # A platform already parked on its own distinct staging slot is
                # an endpoint, not a moving convoy leader.  Let the arriving
                # platform pass it; otherwise dense ring slots deadlock at the
                # boundary while one parker "owns" the corridor forever.
                # Station keeping dithers inside the arrival tolerance, so
                # judge the whole parked window, not a sub-metre snap.
                if peer_is_parked(other):
                    continue
                # The platform closer to its assigned slot has right of way.
                # Use platform id to break a near tie deterministically so two
                # platforms never both stop at the same separation boundary.
                other_ahead = (
                    other_remaining + 0.2 < own_remaining
                    or (abs(other_remaining - own_remaining) <= 0.2
                        and other.pid < agent.pid))
            if not other_ahead:
                continue
            local = ((gap - stop_gap) / max(safe_gap - stop_gap, 1e-6))
            scale = min(scale, max(0.0, min(1.0, local)))
        # Other jobs share the same map but have their own runners.  The list
        # is refreshed by MockFleet before every behaviour step.  Only a peer
        # that is itself still travelling owns the corridor: a platform
        # parked on its own task post or home is an endpoint, and yielding to
        # it from beyond its body froze arriving vehicles a stop-gap away
        # from their seats forever (multitask ASL attempt 2 never registered
        # objective arrival).  Real occupancy of parked bodies is still
        # enforced every tick by safe_speed and the swept-envelope guard.
        peer_safe_gap = max(4.5, safe_gap)
        peer_stop_gap = max(2.4, stop_gap)
        for pid, point in sorted(self.peer_ground_positions.items()):
            if pid >= agent.pid or len(point) < 2:
                continue
            if len(point) >= 4:
                peer = SimpleNamespace(
                    pid=pid, x=point[0], y=point[1],
                    kind=(self.platform_kinds or {}).get(pid, 'UGV'),
                    speed=float((self.peer_speeds or {}).get(pid, 1.0)),
                    ground_v=float((self.peer_ground_speeds or {}).get(pid, 0.0)),
                    target=(point[2], point[3]),
                    arrive_tol=(self.peer_arrive_tols or {}).get(pid, 0.0))
                if peer_is_parked(peer):
                    continue
            gap = distance((agent.x, agent.y), (point[0], point[1]))
            if gap >= peer_safe_gap:
                continue
            local = ((gap - peer_stop_gap)
                     / max(peer_safe_gap - peer_stop_gap, 1e-6))
            scale = min(scale, max(0.0, min(1.0, local)))
        return scale

    def _reuse_ground_route(self, agent, target):
        """Reconnect an executable suffix instead of solving the whole map again.

        Moving endpoints and braking for a pivot do not invalidate the distant
        part of a static route. Only the current join and changed final segment
        need revalidation. Dynamic peers remain checked at every control tick.
        """
        if (not self.enforce_profiles or agent.can_climb or not agent.path
                or agent.follow is None or agent.target is None
                or distance(target, agent.target) > 20.0):
            return None
        if getattr(agent, '_traffic_escape_active', False):
            # A stall escape deliberately leaves the certified corridor to
            # loop around a parked body.  Splicing the unchanged target back
            # onto the old suffix every second re-installed the braked leg
            # and the vehicle circled in place; let the escape finish first.
            return None
        router = (getattr(self.nav, 'threat_router', None)
                  if getattr(self.nav, 'avoid_threats', False)
                  else getattr(self.nav, 'route_router', None))
        if router is None or getattr(agent, '_route_router', None) is not router:
            return None
        if (agent.path_meta or {}).get('mode') == 'threat_route_blocked':
            return None
        if distance(agent.path[-1], agent.target) > 0.05:
            # The active route ends at a truncated, reachable endpoint rather
            # than the authored goal.  Re-splicing the unreachable goal would
            # fail the join check every tick and force a full rebuild loop.
            return None
        index = min(agent.follow.index, len(agent.path)-1)
        remaining = [tuple(point) for point in agent.path[index:]]
        start = (agent.x, agent.y)
        goal = tuple(target)
        # A brake to a pivot can overshoot the guide waypoint by a fraction of
        # a metre. Reusing that passed point as the next splice target flips the
        # heading backwards, so the controller brakes/pivots again and the
        # periodic rebuild keeps re-inserting it: a permanent in-place spin.
        # Drop leading waypoints that already lie behind the current motion and
        # join the first forward waypoint instead.
        if len(remaining) >= 2:
            forward = (remaining[1][0] - remaining[0][0],
                       remaining[1][1] - remaining[0][1])
            norm = math.hypot(*forward)
            if norm > 1e-9:
                forward = (forward[0] / norm, forward[1] / norm)
                while len(remaining) >= 2:
                    to_point = (remaining[0][0] - start[0],
                                remaining[0][1] - start[1])
                    along = to_point[0] * forward[0] + to_point[1] * forward[1]
                    if along >= -0.05:
                        break
                    remaining = remaining[1:]
        # Replace the previous endpoint; appending it would grow the route
        # on every update and retain obsolete moving-target positions.
        path = [start] + remaining[:-1] + [goal]
        path = [point for i, point in enumerate(path)
                if i == 0 or distance(point, path[i-1]) > 1e-9]
        if len(path) < 2:
            path = [start, goal]
        joins = [(path[0], path[1]), (path[-2], path[-1])]
        for first, second in joins:
            if not router.profile_segment_free(first, second, agent, agent.z, agent.z):
                return None
            if (getattr(self.nav, 'avoid_threats', False)
                    and router._segment_hits_threat(first, second, router.ground_threats)):
                return None
        straight = distance(start, goal)
        return dict(path=[list(point) for point in path],
                    length=sum(distance(a,b) for a,b in zip(path,path[1:])),
                    straight_length=straight, straight_line_ok=len(path)==2,
                    min_clearance=(agent.path_meta or {}).get('min_clearance'),
                    route_source=(agent.path_meta or {}).get('route_source','scoped_route'),
                    mode='validated_route_reuse')

    def _set_target(self, agent, target, force=False,
                    planned_route=None, pursuit=False, now=None):
        """设定目标点并规划路径；``force`` 用于安全投影触发重规划时强制重算。

        原先重规划分支调用 ``_set_target(agent, agent.target)`` 会因"目标没变"
        直接返回，跟随器拿着旧路径每拍再触发一次安全投影，形成原地打转
        （仿真 300 拍仍停在原地，占位永远凑不齐）。
        """
        source_target = ([float(target[0]), float(target[1])]
                         if target is not None else None)
        target = self._safe_air_target(agent, target)
        target = self._safe_motion_target(agent, target)
        if target is None:
            return
        target = [float(target[0]), float(target[1])]
        agent._requested_target = list(source_target or target)
        now = float(self.time if now is None else now)
        if source_target is not None:
            # 原始航点保留在任务中，到点判定使用满足平台约束的实际接近点。
            if hasattr(self.behavior, 'set_effective_target'):
                self.behavior.set_effective_target(
                    agent.pid, source_target, target)
            key = (agent.pid,
                   round(source_target[0], 2), round(source_target[1], 2),
                   round(target[0], 2), round(target[1], 2))
            if (distance(source_target, target) > 0.05
                    and key != self._last_safe_targets.get(agent.pid)):
                self._last_safe_targets[agent.pid] = key
                self.events.append(dict(
                    t=round(self.time, 2), kind='waypoint_safe_projection',
                    job_id=self._job, pid=agent.pid,
                    logical_target=[round(v, 2) for v in source_target],
                    effective_target=[round(v, 2) for v in target],
                    reason='air_threat_avoidance'))
        moved = (0.0 if agent.target is None
                 else distance(target, agent.target))
        if agent.target is not None:
            if moved > 1e-6:
                dt = max(0.05, now - agent.target_time)
                agent.target_vel = (
                    (target[0] - agent.target[0]) / dt,
                    (target[1] - agent.target[1]) / dt)
                agent.target_time = now
                hold = 10.0 if math.hypot(*agent.target_vel) > 0.5 else 2.0
                agent.target_moving_until = now + hold
                agent.loiter = None
            if not force and moved < 0.35:
                agent.target_moving = now < agent.target_moving_until
                if not (agent.path and agent.follow is not None
                        and agent.follow.done
                        and distance(agent.path[-1], target) > 0.05):
                    return
                # The previous leg ended at a truncated reachable endpoint
                # short of the authored goal.  Re-planning the same goal is
                # the only way to register the effective seat; returning here
                # left the state machine waiting for an unreachable point.
        else:
            agent.target_time = now
            agent.target_vel = (0.0, 0.0)
        agent.target_moving = now < agent.target_moving_until
        discrete_patrol = self.behavior.kind == 'patrol' and self.continuous
        if discrete_patrol:
            # Dense patrol vertices are successive stationary waypoints, not
            # one moving target. A one-second pursuit throttle skips about
            # nine vertices at the fixed-wing minimum speed.
            agent.target_moving = False
            agent.target_moving_until = 0.0
        dynamic_target = (not discrete_patrol and agent.target is not None
                          and moved >= 0.35 and (pursuit or agent.target_moving))
        if (dynamic_target and not force and planned_route is None
                and agent.path
                and now - agent.last_route_plan_t
                < self.dynamic_replan_interval_s):
            # Keep following the last validated route until its update
            # deadline.  Crucially, do not overwrite agent.target: the next
            # tick must still see the accumulated target displacement and
            # eventually trigger a real replan.
            return
        agent.last_route_plan_t = now
        if planned_route is not None and agent.can_climb and agent.altitude > 0:
            boundary = getattr(self.nav, 'air_threat_map', None) or self.air_nav
            path = planned_route.get('path') or []
            if boundary is not None and (
                    not path or distance(path[-1], target) > 0.35
                    or any(not boundary.segment_free(a, b)
                           for a, b in zip(path, path[1:]))):
                # Keep the real position and rebuild only the unexecutable
                # air leg. Reusing the unsafe global leg caused an endless
                # stop/retry cycle at the first boundary.
                planned_route = None
        if planned_route is not None:
            plan = dict(planned_route)
            plan.setdefault('route_source', 'planned_threat_route')
            if (self.enforce_profiles and not agent.can_climb
                    and plan.get('path')):
                # The planned route was validated when the plan was made,
                # from the platform's dispatch pose.  By release time the
                # vehicle waits at a staging seat elsewhere; blindly
                # installing the stale polyline drove it backwards along
                # the old approach and into the building the approach had
                # skirted (multitask ASL retry: platform_envelope_blocked).
                # Re-plan from the real current pose instead.
                router = getattr(self.nav, 'route_router', None)
                path = plan['path']
                stale = (distance(path[0], (agent.x, agent.y)) > 1.0
                         or (router is not None and any(
                             not router.profile_segment_free(
                                 a, b, agent, agent.z, agent.z)
                             for a, b in zip(path, path[1:]))))
                if stale:
                    planned_route = None
                    plan = None
        if planned_route is not None:
            agent.target = target
            agent.path = plan['path']
            previous = agent.follow
            agent.follow = self._follower_for(agent.pid).reset()
            if (pursuit and previous is not None
                    and not previous.replan
                    and hasattr(previous, "v")
                    and hasattr(previous, "w")):
                agent.follow.v, agent.follow.w = previous.v, previous.w
            agent.path_meta = plan
            self._align_initial_air_heading(agent, agent.path)
            self.routes.append(dict(pid=agent.pid, job_id=self._job,
                                    t=round(self.time, 2),
                                    from_pose=[round(agent.x, 2), round(agent.y, 2),
                                               round(agent.z, 2)],
                                    to=target, path=[[round(p[0], 2), round(p[1], 2)]
                                                     for p in plan['path']],
                                    length=plan['length'],
                                    straight=plan['straight_length'],
                                    straight_line_ok=plan['straight_line_ok'],
                                    min_clearance=plan['min_clearance'],
                                    mode='planned_threat_route'))
            return
        air_plan = (self._plan_air_leg(agent, target)
                    if agent.can_climb and agent.altitude > 0 else None)
        if air_plan is not None:
            agent.target = target
            agent.path = air_plan['path']
            previous = agent.follow
            agent.follow = self._follower_for(agent.pid).reset()
            if (pursuit and previous is not None
                    and not previous.replan
                    and hasattr(previous, "v")
                    and hasattr(previous, "w")):
                agent.follow.v, agent.follow.w = previous.v, previous.w
            agent.path_meta = dict(
                air_plan, mode=air_plan.get('mode', 'air_threat_astar'),
                route_source=air_plan.get('route_source',
                                          'planned_threat_route'),
                altitude=agent.altitude)
            self._align_initial_air_heading(agent, agent.path)
            self.routes.append(dict(
                pid=agent.pid, job_id=self._job, t=round(self.time, 2),
                from_pose=[round(agent.x, 2), round(agent.y, 2),
                           round(agent.z, 2)],
                to=target,
                path=[[round(p[0], 2), round(p[1], 2)]
                      for p in air_plan['path']],
                length=air_plan['length'],
                straight=air_plan['straight_length'],
                straight_line_ok=air_plan['straight_line_ok'],
                min_clearance=air_plan['min_clearance'],
                mode=air_plan.get('mode', 'air_threat_astar'),
                altitude=agent.altitude))
            return
        if agent.can_climb and agent.altitude > 0:
            # 空中平台越障直飞：已知静态建筑高度低于巡航高度，2D 地图上的
            # 膨胀障碍不适用。航路仍记录直线长度，便于核对"直飞 vs 绕行"。
            # 注意：只有配了巡航高度（air_altitude）的空中平台才直飞；
            # 没配高度的飞机仍按地面 A* 处理，避免"z=0 却穿楼"。
            straight = distance((agent.x, agent.y), target)
            agent.target = target
            agent.path = [[agent.x, agent.y], [target[0], target[1]]]
            agent.follow = self._follower_for(agent.pid).reset()
            agent.path_meta = dict(length=straight, straight_length=straight,
                                   straight_line_ok=True, min_clearance=None,
                                   mode='air_direct', altitude=agent.altitude)
            self._align_initial_air_heading(agent, agent.path)
            self.routes.append(dict(pid=agent.pid, job_id=self._job,
                                    t=round(self.time, 2),
                                    from_pose=[round(agent.x, 2), round(agent.y, 2),
                                               round(agent.z, 2)],
                                    to=target,
                                    path=[p[:] for p in agent.path],
                                    length=straight, straight=straight,
                                    straight_line_ok=True, min_clearance=None,
                                    mode='air_direct', altitude=agent.altitude))
            return
        planning_target = target
        if pursuit and math.hypot(*agent.target_vel) > 0.2:
            # Aim ahead of a moving station so reaching last tick's point
            # does not repeatedly stop the acceleration-limited follower.
            horizon = min(0.8, 4.0 / max(math.hypot(*agent.target_vel), 1e-6))
            predicted = [target[0] + agent.target_vel[0] * horizon,
                         target[1] + agent.target_vel[1] * horizon]
            if self.nav.segment_free(target, predicted):
                planning_target = predicted
        if (self.enforce_profiles and not agent.can_climb
                and agent.path and agent.target is not None
                and not force and planned_route is None):
            # A station-keeping target slides a few centimetres per control
            # tick.  Re-splicing the polyline origin onto the current pose
            # changed the curve signature every tick, so the certified curve
            # was rebuilt (and braked) before the vehicle could accelerate:
            # a 15 m/s tank crawled at 0.6 m/s towards a post whose loiter
            # point kept sliding.  When only the endpoint moved slightly and
            # the existing route already ends within the arrival window,
            # keep following the certified curve; the logical target below
            # still tracks the station, and the swept guard stays active.
            endpoint_drift = distance(agent.path[-1], planning_target)
            station_window = max(
                0.45, float(getattr(agent, 'arrive_tol', 0.0) or 0.0))
            near_station = distance(
                (agent.x, agent.y), agent.path[-1]) <= station_window
            router_now = getattr(self.nav, 'route_router', None)
            tail_clear = (router_now is None or len(agent.path) < 2
                          or router_now.profile_segment_free(
                              agent.path[-2], planning_target,
                              agent, agent.z, agent.z))
            if (endpoint_drift <= station_window
                    and distance(agent.target, target) <= station_window
                    and agent.follow is not None
                    and not agent.follow.done
                    and not getattr(agent, 'replan_after_stop', False)
                    and not near_station
                    and tail_clear
                    and (agent.path_meta or {}).get('mode')
                    not in ('threat_route_blocked',)):
                agent.target = target
                if hasattr(self.behavior, 'set_effective_target'):
                    self.behavior.set_effective_target(
                        agent.pid, target, agent.path[-1])
                return
        plan = self._reuse_ground_route(agent, planning_target)
        if plan is None:
            plan = self._plan_leg(agent, planning_target)
        if plan is None:
            return
        if (self.enforce_profiles and not agent.can_climb
                and plan.get('path')):
            # The scoped router certifies its polyline on the inflated grid,
            # but the swept-envelope tick guard is stricter near building
            # corners.  A final leg that fails that guard braked just short
            # of the seat; the forced replan then inserted a detour cell
            # behind the vehicle, and the brake/pivot cycle repeated forever
            # a few metres from the goal.  Re-route the last leg with the
            # same profile router the tick guard uses so the certificate and
            # the guard agree.
            router = getattr(self.nav, 'route_router', None)
            path = plan['path']
            if (router is not None and len(path) >= 2
                    and not router.profile_segment_free(
                        path[-2], path[-1], agent, agent.z, agent.z)):
                try:
                    tail = router.profile_router(agent).route(
                        (float(path[-2][0]), float(path[-2][1])),
                        (float(path[-1][0]), float(path[-1][1])))
                except Exception:
                    tail = None
                if tail is not None and len(tail.path) >= 2:
                    merged = [list(point) for point in path[:-1]]
                    merged.extend([list(point) for point in tail.path[1:]])
                    plan = dict(plan)
                    plan['path'] = merged
                    plan['length'] = sum(
                        distance(a, b)
                        for a, b in zip(merged, merged[1:]))
                    plan['straight_line_ok'] = False
                    plan['mode'] = 'profile_tail_repair'
        agent.target = target
        agent.path = plan['path']
        if (not agent.can_climb and len(agent.path) >= 2
                and distance(agent.path[-1], target) > 0.05
                and hasattr(self.behavior, 'set_effective_target')):
            # The router may end a leg at the last free cell centre when the
            # exact goal sits inside an inflated corner.  Register that real
            # endpoint so arrival checks accept the reachable seat instead of
            # waiting forever for the unreachable authored point.
            self.behavior.set_effective_target(
                agent.pid, target, agent.path[-1])
        previous = agent.follow
        agent.follow = self._follower_for(agent.pid).reset()
        if (pursuit and previous is not None
                and not previous.replan
                and hasattr(previous, "v")
                and hasattr(previous, "w")):
            agent.follow.v, agent.follow.w = previous.v, previous.w
        agent.path_meta = plan
        self.routes.append(dict(pid=agent.pid, job_id=self._job,
                                t=round(self.time, 2),
                                from_pose=[round(agent.x, 2), round(agent.y, 2),
                                           round(agent.z, 2)],
                                to=target, path=[[round(p[0], 2), round(p[1], 2)]
                                                 for p in plan['path']],
                                length=plan['length'],
                                straight=plan['straight_length'],
                                straight_line_ok=plan['straight_line_ok'],
                                min_clearance=plan['min_clearance'],
                                mode=plan.get('mode', 'ground_astar')))

    # ---- 单步 ----
    def _advance_polyline(self, agent, speed_scale=1.0):
        """按规划折线逐段移动，不能只瞄准最后一个航点。

        统一规划器可能为了绕开“对空/空地”威胁区给出多个中间航点。
        旧实现每一步都直接朝 ``path[-1]`` 移动，等于把绕行折线压回
        起终点直线，平台因此会重新穿过本应规避的威胁区。执行安全航路
        时严格沿折线走，避免前瞻跟随器用曲线切掉威胁区角的保护余量。
        """
        if not agent.path:
            return
        if self.enforce_profiles:
            from motion_contract import advance_stoppable
            if agent.follow is None:
                agent.follow = self._follower_for(agent.pid).reset()
            from traffic_contract import (
                safe_speed, recover_traffic, detour_after_wait,
                stopped_leg_clear,
            )
            desired=agent.speed*max(0.0,float(speed_scale))*self._ground_separation_scale(agent)
            peers=list(self.agents.values())+list(self.traffic_peers())
            router=self._air_router() if agent.can_climb else getattr(self.nav,'route_router',None)
            if agent.kind == 'QUAV':
                from quad_coordination import policy, speed_limit
                desired = speed_limit(agent, peers, desired, self.dt)
                agent._quad_wait_s = (getattr(agent, '_quad_wait_s', 0.0) + self.dt
                                      if desired < .01 and agent.target is not None
                                      and distance((agent.x, agent.y), agent.target) > 1 else 0.0)
                quad_rules = policy()
                wait_timeout = float(quad_rules.get('wait_timeout_s', 60.0))
                escape_after = min(
                    wait_timeout * 0.5,
                    max(5.0, float(quad_rules.get('escape_after_s') or 8.0)),
                )
                if agent._quad_wait_s >= wait_timeout:
                    from motion_contract import ConstraintViolation
                    raise ConstraintViolation('quad_separation_wait_timeout: ' + agent.pid)
                if agent._quad_wait_s >= escape_after:
                    blocker_pid = getattr(agent, '_quad_yield_for', None)
                    blocker = next(
                        (peer for peer in peers if peer.pid == blocker_pid),
                        None,
                    )
                    agent._quad_yield_escape = True
                    if recover_traffic(
                            agent, peers, router,
                            self.time + getattr(self, '_control_offset', 0.0),
                            blocker=blocker):
                        desired = agent.speed * max(
                            0.0, float(speed_scale))
                        agent._quad_wait_s = 0.0
                        self.routes.append(dict(
                            pid=agent.pid, job_id=self._job,
                            t=self.time + getattr(self, '_control_offset', 0.0),
                            to=agent.target,
                            from_pose=[agent.x, agent.y, agent.z],
                            path=[list(point) for point in agent.path],
                            length=sum(distance(a, b)
                                       for a, b in zip(agent.path,
                                                       agent.path[1:])),
                            straight=distance(
                                (agent.x, agent.y), agent.target),
                            straight_line_ok=False,
                            min_clearance=None,
                            mode='quad_yield_escape'))
                    else:
                        agent._quad_yield_escape = False
            was_recovering = bool(getattr(agent,'replan_after_stop',False))
            if was_recovering and agent.target is not None:
                if getattr(agent, '_traffic_recovery_since', None) is None:
                    agent._traffic_recovery_since = (
                        self.time + getattr(self, '_control_offset', 0.0))
                if stopped_leg_clear(agent, peers, router):
                    agent.replan_after_stop=False
                    agent._traffic_recovery=None
                    agent._traffic_recovery_since=None
                    self.routes.append(dict(
                        pid=agent.pid, job_id=self._job,
                        t=self.time+getattr(self,'_control_offset',0.0),
                        to=agent.target,
                        from_pose=[agent.x,agent.y,agent.z],
                        path=[list(p) for p in agent.path],
                        length=sum(distance(a,b) for a,b in
                                   zip(agent.path,agent.path[1:])),
                        straight=distance((agent.x,agent.y),agent.target),
                        straight_line_ok=False,min_clearance=None,
                        mode='traffic_resume'))
                elif recover_traffic(agent,peers,router,self.time+getattr(self,'_control_offset',0.0)):
                    agent.replan_after_stop=False
                    agent._traffic_recovery_since=None
                    self.routes.append(dict(pid=agent.pid,job_id=self._job,
                        t=self.time+getattr(self,'_control_offset',0.0),to=agent.target,
                        from_pose=[agent.x,agent.y,agent.z],path=[list(p) for p in agent.path],
                        length=sum(distance(a,b) for a,b in zip(agent.path,agent.path[1:])),
                        straight=distance((agent.x,agent.y),agent.target),
                        straight_line_ok=False,min_clearance=None,mode='traffic_detour'))
                elif (self.time + getattr(self, '_control_offset', 0.0)
                      - agent._traffic_recovery_since >= 6.0
                      and getattr(agent, '_traffic_global_replans', 0) < 3):
                    # A transient blocker can leave the old suffix invalid
                    # after the peer has already cleared.  Local recovery then
                    # keeps returning the same failure and the platform burns
                    # the whole task window at one pose.  Rebuild from the
                    # current pose before accepting a terminal wait.
                    agent._traffic_global_replans = (
                        getattr(agent, '_traffic_global_replans', 0) + 1)
                    agent.replan_after_stop = False
                    agent._traffic_recovery = None
                    agent._traffic_recovery_since = None
                    self._set_target(agent, agent.target, force=True)
                    desired = safe_speed(agent, peers, desired, self.dt)
                    self.events.append(dict(
                        kind='traffic_global_replan',
                        job_id=self._job, pid=agent.pid,
                        attempt=agent._traffic_global_replans,
                        t=round(self.time + getattr(
                            self, '_control_offset', 0.0), 3)))
                else:
                    desired=0.0
            elif not was_recovering:
                agent._traffic_recovery_since = None
                if agent.ground_v > 0.05:
                    agent._traffic_global_replans = 0
            if not getattr(agent,'replan_after_stop',False):
                desired=safe_speed(agent,peers,desired,self.dt)
            # A speed reduction while following a convoy is ordinary yielding.
            # Running a bounded grid detour every second turns those safe waits
            # into repeated map searches and can make progress appear frozen.
            # Actual swept-envelope conflicts still set replan_after_stop below
            # and receive a local detour on the next control tick.
            agent._traffic_wait=(getattr(agent,'_traffic_wait',0.0)+self.dt) if desired<.05 and agent.ground_v<.05 else 0.0
            if detour_after_wait(agent, peers, router,
                                 self.time+getattr(self, '_control_offset', 0.0)):
                self.routes.append(dict(pid=agent.pid, job_id=self._job,
                    t=self.time+getattr(self, '_control_offset', 0.0),
                    to=agent.target, from_pose=[agent.x, agent.y, agent.z],
                    path=[list(point) for point in agent.path],
                    length=sum(distance(a,b) for a,b in zip(agent.path,agent.path[1:])),
                    straight=distance((agent.x,agent.y),agent.target),
                    straight_line_ok=False,min_clearance=None,mode='traffic_stall_detour'))
                desired=safe_speed(agent,peers,agent.speed,self.dt)
            from continuous_motion import segment_checker
            curve_router = (self._air_router() if agent.can_climb else
                            getattr(self.nav, 'threat_router', None)
                            if getattr(self.nav, 'avoid_threats', False) else router)
            curve_peers = (() if agent.can_climb and agent.altitude > 0
                           else tuple(peers))
            if agent.kind == 'QUAV' and getattr(agent,'_traffic_escape_active',False):
                curve_peers = tuple(peer for peer in peers
                    if peer.pid != agent.pid and peer.kind == 'QUAV')
            if (agent.path_meta or {}).get('route_source') == 'formation_route':
                # Moving convoy peers are checked by safe_speed and the swept
                # traffic guard each tick; fitting the whole corridor around
                # their frozen current poses adds redundant global work.
                curve_peers = ()
            escaping = bool(getattr(agent, '_traffic_escape_active', False))
            advance_stoppable(agent,self.dt,desired,
                segment_free=segment_checker(curve_router,agent,curve_peers,
                                             allow_departure=escaping),
                context=(id(curve_router), bool(curve_peers), escaping))
            if escaping and (
                    agent.follow is None or agent.follow.done
                    or (agent.target is not None and distance(
                        (agent.x, agent.y), agent.target) <= max(
                            0.5, float(getattr(agent, 'arrive_tol', 0.0))))):
                agent._traffic_escape_active = False
                agent._quad_yield_escape = False
            if not was_recovering and getattr(agent,'replan_after_stop',False):
                agent.replan_after_stop=False
                self._set_target(agent,agent.target,force=True)
            return
        state = agent.follow
        if state is None:
            state = self._follower_for(agent.pid).reset()
            agent.follow = state
        while (state.index < len(agent.path) - 1
               and distance((agent.x, agent.y),
                            agent.path[state.index]) <= 0.35):
            state.index += 1
        target = agent.path[min(state.index, len(agent.path) - 1)]
        dx, dy = target[0] - agent.x, target[1] - agent.y
        remaining = math.hypot(dx, dy)
        if remaining <= 1e-9:
            if state.index >= len(agent.path) - 1:
                state.done = True
            else:
                state.index += 1
            return
        agent.yaw = math.atan2(dy, dx)
        speed = (agent.speed * float(speed_scale)
                 * self._ground_separation_scale(agent))
        step = min(speed * self.dt, remaining)
        agent.x += dx / remaining * step
        agent.y += dy / remaining * step
        agent.odometer += step
        if remaining <= step + 1e-9:
            agent.x, agent.y = float(target[0]), float(target[1])
            if state.index >= len(agent.path) - 1:
                state.done = True
            else:
                state.index += 1

    def _air_safe_radius(self, threat_map):
        base = float(getattr(threat_map, 'radius', 0.0) or 0.0)
        margin = max(
            0.0, float((self.behavior.params or {}).get(
                'air_goal_clearance_m', 3.0)))
        return base + margin

    def _advance_air_out_of_threat(self, agent, threat_map):
        """Leave an initial/current threat overlap under kinematic limits.

        Threat regions are soft constraints.  If a platform is already inside
        one, a strict ``segment_free`` check would reject every forward move
        and trap the aircraft permanently.  Navigate to the nearest point
        outside the threat envelope first; once clear, normal route avoidance
        resumes.
        """
        limit = limits_for(agent, agent.speed)
        current = (agent.x, agent.y)
        exit_target = agent.threat_exit_target
        if exit_target is None or distance(current, exit_target) <= 0.35:
            x0, y0, x1, y1 = threat_map.bounds
            span = max(float(x1) - float(x0), float(y1) - float(y0))
            try:
                exit_target, _ = threat_map.nearest_free(
                    current, max_radius=max(8.0, span), step=0.75,
                    radius=self._air_safe_radius(threat_map))
            except city_nav.NavError:
                return False
            agent.threat_exit_target = [
                float(exit_target[0]), float(exit_target[1])]
            self.events.append(dict(
                t=round(self.time, 2), kind='air_threat_escape',
                job_id=self._job, pid=agent.pid,
                from_pose=[round(current[0], 2), round(current[1], 2)],
                exit_target=[round(exit_target[0], 2),
                             round(exit_target[1], 2)],
                reason='initial_threat_overlap'))
        exit_target = agent.threat_exit_target
        dx, dy = exit_target[0] - agent.x, exit_target[1] - agent.y
        remaining = math.hypot(dx, dy)
        if remaining <= 1e-9:
            agent.threat_exit_target = None
            return False

        desired_yaw = math.atan2(dy, dx)
        heading_error = clamp_angle(desired_yaw - agent.yaw)
        yaw_command = max(
            -limit.max_yaw_rate,
            min(limit.max_yaw_rate, 2.2 * heading_error))
        agent.air_turn_rate = approach(
            float(getattr(agent, 'air_turn_rate', 0.0)),
            yaw_command, limit.max_yaw_accel * self.dt)
        agent.air_turn_rate = max(
            -limit.max_yaw_rate,
            min(limit.max_yaw_rate, agent.air_turn_rate))
        agent.yaw = clamp_angle(
            agent.yaw + agent.air_turn_rate * self.dt)

        max_speed = max(
            0.05,
            float(agent.speed)
            * float(self._air_speed_scale.get(agent.pid, 1.0)))
        alignment = max(0.0, math.cos(heading_error))
        desired_speed = max_speed * max(0.18, alignment)
        if abs(heading_error) > math.pi / 2:
            desired_speed = max_speed * 0.18
        agent.air_v = approach(
            float(agent.air_v), desired_speed,
            (limit.max_accel if self.strict_flight
             else max(1.5, limit.max_accel)) * self.dt
            if desired_speed >= agent.air_v
            else (limit.max_decel if self.strict_flight
                  else max(2.0, limit.max_decel)) * self.dt)
        step = agent.air_v * self.dt
        candidate = (
            agent.x + step * math.cos(agent.yaw),
            agent.y + step * math.sin(agent.yaw))
        # While inside the region any forward move that reduces the remaining
        # exit distance is valid; movement that heads deeper is held until the
        # bounded turn brings the aircraft onto the exit bearing.
        if distance(candidate, exit_target) <= remaining + 1e-9:
            agent.x, agent.y = candidate
            agent.odometer += step
        else:
            agent.air_v = max(
                0.0, agent.air_v
                - (limit.max_decel if self.strict_flight
                   else max(2.0, limit.max_decel)) * self.dt)
        if threat_map.free((agent.x, agent.y)):
            agent.threat_exit_target = None
        return True

    def _advance_air(self, agent):
        """Advance a fixed-wing aircraft with bounded speed and yaw changes.

        A route is a sequence of desired positions, not a sequence of teleports.
        The old implementation copied each segment bearing straight into
        ``agent.yaw`` and then moved in the new direction during the same
        0.1 s tick.  In replay this looked like instant pivots, backwards
        motion, and tangled sweep lines even though the stored waypoints were
        valid.  Here the aircraft keeps a forward speed, limits yaw and yaw
        acceleration, slows for sharp turns, and always moves along its actual
        heading.
        """
        if self.enforce_profiles:
            from motion_contract import advance_fixed_wing, advance_stoppable, flight_bounds
            if agent.follow is None:
                agent.follow = self._follower_for(agent.pid).reset()
            speed = agent.speed * self._air_speed_scale.get(agent.pid, 1.0)
            if agent.kind == 'PLANE':
                # The certified-curve controller starts from a stopped pose by
                # pivoting.  A fixed wing has no pivot rate, so a heading
                # mismatch at a refreshed patrol leg became a permanent hold.
                # Fly forward with bounded yaw instead; this controller is
                # also used by the return planner for the same airframe.
                advance_fixed_wing(
                    agent, self.dt, speed,
                    bounds=flight_bounds(self._air_router(), agent),
                    segment_free=lambda start, end: self._air_segment_clear(
                        agent, start, end))
            else:
                advance_stoppable(agent, self.dt, speed)
            return
        if not agent.path:
            agent.air_v = max(
                0.0, agent.air_v - limits_for(agent, agent.speed).max_decel * self.dt)
            return
        threat_map = self._air_boundary_map()
        if (threat_map is not None
                and not threat_map.free((agent.x, agent.y))
                and self._advance_air_out_of_threat(agent, threat_map)):
            return
        state = agent.follow
        if state is None:
            state = self._follower_for(agent.pid).reset()
            agent.follow = state
        effective_speed = max(
            0.05,
            float(agent.speed)
            * float(self._air_speed_scale.get(agent.pid, 1.0)))
        # Turn geometry must use the speed the aircraft is actually allowed
        # to fly.  Using the platform's raw 25--30 m/s envelope after a patrol
        # speed scale had already reduced it to 3 m/s produced a 50--60 m
        # corner-pass radius inside a 40 m task area, so the aircraft skipped
        # waypoints and wandered away from the assigned boundary.
        if self.strict_flight:
            effective_speed = max(effective_speed,
                                  limits_for(agent, agent.speed).min_continuous_speed)
        # A fixed wing cannot trade speed for a tighter turn: turn radius
        # grows with speed.  Computing the envelope from the momentary
        # (already slowed) air_v made an overshoot spiral tighter and
        # tighter, which is exactly the repeated small-circle crossing seen
        # near a station.  Keep the certified radius for the commanded
        # patrol speed even in the legacy controller.
        if self.strict_flight:
            limits = limits_for(agent, max(effective_speed, agent.air_v))
        elif agent.kind == 'PLANE':
            limits = limits_for(agent, max(
                effective_speed,
                limits_for(agent, agent.speed).min_continuous_speed))
        else:
            limits = limits_for(agent, effective_speed)

        # A route starts at the current pose; consume coincident waypoints and
        # any vertex already passed.  Fixed-wing aircraft also advance before
        # coinciding with an intermediate corner: their minimum turn radius is
        # larger than a planner vertex tolerance, so waiting for 0.5 m makes
        # them orbit the same corner forever.  The next segment is still flown
        # under the bounded-yaw and threat/footprint checks below.
        turn_radius = max(2.0, float(limits.min_turn_radius))
        planned_threat_route = (
            ((getattr(agent, 'path_meta', None) or {}).get('route_source')
             in ('planned_threat_route', 'threat_aware_route',
                 'scoped_route')))
        # A globally planned threat-avoidance polyline owns its clearance.
        # Switching to the next leg one turn-radius early can cut across the
        # protected side of a corner even though the planned centreline was
        # safe.  Patrol/direct air legs still use the larger pass radius so a
        # fixed wing does not circle a transient station forever.
        corner_pass_radius = min(30.0, 0.85 * turn_radius)
        if planned_threat_route:
            # The global route already carries the safety margin.  Consume a
            # planned corner only just before it is crossed; a full turn-radius
            # look-ahead is useful for transient patrol points but would shift
            # the arc into the protected side of the planned corner.
            corner_pass_radius = min(corner_pass_radius, 4.0)
        while state.index < len(agent.path) - 1:
            current = agent.path[state.index]
            following = agent.path[state.index + 1]
            current_distance = distance((agent.x, agent.y), current)
            following_distance = distance((agent.x, agent.y), following)
            early_corner_switch = current_distance <= corner_pass_radius
            if early_corner_switch:
                # Releasing a corner early is what keeps a fixed wing from
                # orbiting it forever.  The shortcut is only allowed when the
                # direct chord to the next waypoint is still clear.  Local
                # recovery paths have no ``planned_threat_route`` metadata,
                # so a metadata-only check let a low aircraft cut through the
                # building corner the detour was created to avoid.
                early_corner_switch = self._air_segment_clear(
                    agent, (agent.x, agent.y), following)
            if (current_distance <= 0.5
                    or early_corner_switch
                    or following_distance + 1e-9 < current_distance):
                state.index += 1
                continue
            break

        target = agent.path[min(state.index, len(agent.path) - 1)]
        dx, dy = float(target[0]) - agent.x, float(target[1]) - agent.y
        remaining = math.hypot(dx, dy)
        # Behaviour checkpoints use a 0.35 m "reached" tolerance.  Declaring
        # route completion earlier leaves scan/patrol logic waiting at outside
        # its own threshold while the fixed-wing has already stopped.
        if remaining <= 0.35:
            if state.index >= len(agent.path) - 1:
                if not self.strict_flight:
                    state.done = True
                    agent.air_v = max(
                        0.0, agent.air_v
                        - limits_for(agent, agent.speed).max_decel * self.dt)
                    return
                target = (agent.x+10*math.cos(agent.yaw), agent.y+10*math.sin(agent.yaw))
                dx, dy, remaining = target[0]-agent.x, target[1]-agent.y, 10.0
            else:
                state.index += 1
                target = agent.path[state.index]
                dx, dy = float(target[0]) - agent.x, float(target[1]) - agent.y
                remaining = math.hypot(dx, dy)
        if remaining <= 1e-9:
            state.done = state.index >= len(agent.path) - 1
            return

        max_speed = effective_speed
        desired_yaw = math.atan2(dy, dx)
        heading_error = clamp_angle(desired_yaw - agent.yaw)

        # Bound both angular rate and angular acceleration.  The first turn
        # from a parked/formation heading cannot be written directly into yaw.
        old_yaw = agent.yaw
        old_turn_rate = float(getattr(agent, 'air_turn_rate', 0.0))
        yaw_command = max(
            -limits.max_yaw_rate,
            min(limits.max_yaw_rate, 2.2 * heading_error))
        yaw_rate = old_turn_rate
        yaw_rate = approach(
            yaw_rate, yaw_command, limits.max_yaw_accel * self.dt)
        yaw_rate = max(-limits.max_yaw_rate,
                       min(limits.max_yaw_rate, yaw_rate))
        agent.air_turn_rate = yaw_rate
        agent.yaw = clamp_angle(old_yaw + yaw_rate * self.dt)

        # Slow down for large heading errors and sharp upcoming corners.
        alignment = max(0.0, math.cos(heading_error))
        if agent.kind == 'PLANE':
            # Hold a flyable speed through the turn.  Slowing a fixed wing
            # down to 18 % of cruise shrank its turn radius below the route
            # corner, so it cut inside the loop, overshot, and then chased
            # its own tail.  A modest reduction is enough to help the
            # bounded-yaw controller without leaving the certified arc.
            desired_speed = max_speed * max(0.62, alignment)
            if abs(heading_error) > math.pi / 2:
                desired_speed = max_speed * 0.45
        else:
            desired_speed = max_speed * max(0.18, alignment)
            if abs(heading_error) > math.pi / 2:
                desired_speed = max_speed * 0.18
        if state.index < len(agent.path) - 1 and remaining < max(
                3.0, 0.65 * max_speed):
            next_point = agent.path[state.index + 1]
            turn = abs(clamp_angle(
                math.atan2(next_point[1] - target[1],
                           next_point[0] - target[0])
                - desired_yaw))
            if turn > math.radians(30):
                desired_speed = max(max_speed * 0.16,
                                    desired_speed * (1.0 - turn / math.pi))
        if self.strict_flight:
            desired_speed = max(limits.min_continuous_speed, desired_speed)

        acceleration = (max(1.5, limits.max_accel)
                        if desired_speed >= agent.air_v
                        else max(2.0, limits.max_decel))
        if self.strict_flight:
            acceleration = (limits.max_accel if desired_speed >= agent.air_v
                            else limits.max_decel)
        agent.air_v = approach(
            float(agent.air_v), desired_speed, acceleration * self.dt)
        physical_max = (limits_for(agent, agent.speed).max_speed
                        if self.strict_flight else max_speed)
        agent.air_v = max(0.0, min(physical_max, agent.air_v))

        step = agent.air_v * self.dt
        # Never teleport a fixed wing onto the waypoint: the direct chord is
        # a lateral position jump and is what made two approach tracks cross
        # at the same instant.  Ground vehicles keep the legacy snap.
        candidate = (
            (float(target[0]), float(target[1]))
            if (not self.strict_flight and agent.kind != 'PLANE'
                and remaining <= step and abs(heading_error) <= math.pi / 3)
            else (agent.x + step * math.cos(agent.yaw),
                  agent.y + step * math.sin(agent.yaw)))
        old_position = (agent.x, agent.y)
        if not self._air_segment_clear(agent, old_position, candidate):
            # A bounded turn can still produce a short arc across an inflated
            # threat boundary.  Try equally bounded steering alternatives.  If
            # none is safe, hold position for this control tick while the
            # heading continues to turn; direct waypoint teleportation would
            # violate the aircraft's rate limits and caused the tangled paths.
            accel_step = limits.max_yaw_accel * self.dt
            rate_low = max(
                -limits.max_yaw_rate, old_turn_rate - accel_step)
            rate_high = min(
                limits.max_yaw_rate, old_turn_rate + accel_step)
            rate_candidates = sorted(
                {yaw_rate, old_turn_rate, rate_low, rate_high},
                key=lambda rate: abs(rate - yaw_command))
            chosen = None
            for candidate_rate in rate_candidates:
                candidate_yaw = clamp_angle(
                    old_yaw + candidate_rate * self.dt)
                for fraction in (1.0, 0.5, 0.25):
                    candidate_step = step * fraction
                    candidate_position = (
                        old_position[0]
                        + candidate_step * math.cos(candidate_yaw),
                        old_position[1]
                        + candidate_step * math.sin(candidate_yaw))
                    if self._air_segment_clear(
                            agent, old_position, candidate_position):
                        chosen = (
                            candidate_rate, candidate_yaw,
                            candidate_position, candidate_step)
                        break
                if chosen is not None:
                    break
            if chosen is None:
                agent.air_turn_rate = yaw_rate
                agent.air_v = max(
                    0.0, agent.air_v
                    - (limits.max_decel if self.strict_flight
                       else max(2.0, limits.max_decel)) * self.dt)
                # If the planned global polyline was reached at an awkward
                # heading, the rate-limited aircraft can no longer find a
                # safe forward tangent.  Rebuild the short leg from the real
                # current pose instead of waiting forever at the boundary.
                # The local route still starts at the current point, so this
                # is a planning update, never a positional teleport.
                local_goal = (
                    [float(agent.target[0]), float(agent.target[1])]
                    if agent.target is not None
                    else [float(target[0]), float(target[1])])
                local = self._plan_air_local(agent, local_goal)
                if local is None:
                    return
                agent.path = local
                agent.follow = self._follower_for(agent.pid).reset()
                key = (
                    agent.pid, round(old_position[0], 1),
                    round(old_position[1], 1), round(target[0], 1),
                    round(target[1], 1))
                if key != getattr(self, '_last_air_local_replan', None):
                    self._last_air_local_replan = key
                    self.events.append(dict(
                        t=round(self.time, 2), kind='air_local_replan',
                        job_id=self._job, pid=agent.pid,
                        from_pose=[round(old_position[0], 2),
                                   round(old_position[1], 2)],
                        target=[round(local_goal[0], 2),
                                round(local_goal[1], 2)],
                        reason='rate_limited_safe_tangent'))
                return
            agent.air_turn_rate, agent.yaw, candidate, step = chosen
        if not self.strict_flight and remaining <= step and abs(
                clamp_angle(math.atan2(dy, dx) - agent.yaw)
                ) <= math.pi / 3:
            agent.x, agent.y = candidate
            step = remaining
        else:
            agent.x, agent.y = candidate
        agent.odometer += step
        if remaining <= step + 0.35:
            if state.index >= len(agent.path) - 1:
                state.done = True
            else:
                state.index += 1

    def _advance_behavior(self, t, dt):
        poses = {pid: (a.x, a.y, a.yaw) for pid, a in self.agents.items()}
        self.behavior.current_altitudes = {pid: a.z for pid, a in self.agents.items()}
        self.behavior.current_speeds = {
            pid: (a.air_v if a.can_climb else a.ground_v)
            for pid, a in self.agents.items()}
        recovering = self.quad_slots is not None and self.quad_slots.recovery is not None
        if not recovering and self.behavior.kind in ('recon', 'patrol'):
            origin = (getattr(self.behavior, 'search_started_at', None)
                      if self.behavior.kind == 'recon' else
                      getattr(self.behavior, 'patrol_started_at', None))
            self.behavior.t = t
            self.behavior._step_external_contacts(poses, t, origin)
        out = (dict(targets={}, phase='quad_initial_recovery', done=False)
               if recovering else self.behavior.step(poses, t, dt))
        intents = {}
        if not recovering and not out.get('done'):
            intents = dict(getattr(self.behavior, '_external_observer_targets', {}))
            intents.update(getattr(self.behavior, '_attack_approach_targets', {}))
            for pid, target in intents.items():
                agent = self.agents.get(pid)
                if agent is None or getattr(agent, 'disabled', False):
                    continue
                out.setdefault('targets', {})[pid] = list(target)
                out.setdefault('speed_scale', {})[pid] = 1.0
                out.setdefault('air_speed_scale', {})[pid] = 1.0
                for key in ('planned_routes', 'loiter_radius', 'steering_targets'):
                    if isinstance(out.get(key), dict):
                        out[key].pop(pid, None)
            out['pursuit_pids'] = tuple(set(out.get('pursuit_pids') or ()) | set(intents))
        self._speed_scale = out.get('speed_scale') or {}
        self._air_speed_scale = out.get('air_speed_scale') or {}
        debug = self.behavior.debug() if hasattr(self.behavior, 'debug') else {}
        targets = out.get('targets') or {}
        for pid, leader in getattr(self.behavior, 'observer_followers', {}).items():
            if pid in intents:
                continue
            if leader in targets:
                targets[pid] = targets[leader]
                if leader in intents:
                    support = getattr(self.behavior, '_external_observer_targets', {})
                    support[pid] = list(targets[leader])
                    self.behavior._external_observer_targets = support
                    intents[pid] = list(targets[leader])
                    out['pursuit_pids'] = tuple(set(out.get('pursuit_pids') or ()) | {pid})
                    self._speed_scale[pid] = 1.0
                    self._air_speed_scale[pid] = 1.0
                    for key in ('planned_routes', 'loiter_radius', 'steering_targets'):
                        if isinstance(out.get(key), dict):
                            out[key].pop(pid, None)
                    continue
                radii = out.get('loiter_radius') or {}
                if leader in radii:
                    out.setdefault('loiter_radius', {})[pid] = radii[leader]
        logical_targets = dict(targets)
        if self.quad_slots:
            targets.update(self.quad_slots.update(targets, t))
            out['targets'] = targets
        phase = out.get('phase') or self.behavior.phase
        if phase != self._last_phase:
            self._last_phase = phase
            self.events.append(dict(t=round(t, 2), kind='phase',
                                    job_id=self._job, phase=phase))
        routes = out.get('planned_routes') if isinstance(out, dict) else None
        transport = (self.ingress_formation.update(targets, t, done=out.get('done',False))
                     if self.ingress_formation and not recovering else {})
        if self.ingress_formation and not recovering:
            transport.update(self.ingress_formation.arrival_waits(out,t))
        pursuit_pids = set(out.get('pursuit_pids') or ())
        for pid in pursuit_pids:
            transport.pop(pid, None)
        managed=self.task_motion.update(targets,out,transport,t)
        for pid, agent in self.agents.items():
            if getattr(agent, 'disabled', False):
                continue
            if pid in managed:continue
            if pid in transport:
                from task_station_motion import finish_station
                finish_station(agent)
                endpoint, route, scale = transport[pid]
                scales = self._air_speed_scale if agent.can_climb else self._speed_scale
                scales[pid] = scale
                # Transit handoff is a moving splice, so the existing curve
                # follower must not brake to rest at the temporary endpoint.
                agent.continuous_patrol = True
                agent.steering_target = None
                changed=getattr(agent,'_formation_document',None) is not route
                agent._formation_document=route
                self._set_target(agent, endpoint, planned_route=route, force=changed, now=t)
                continue
            formation_handoff=getattr(agent,'_formation_document',None) is not None
            if pid in self.task_motion.released:
                formation_handoff=True;self.task_motion.released.discard(pid)
            agent._formation_document=None
            window_fn = getattr(self.behavior, 'motion_window', None)
            if callable(window_fn):
                agent.arrive_tol = float(window_fn(pid))
            target = targets.get(pid)
            # Patrol continuously replaces a short look-ahead target. Its
            # endpoint is an extension point, not a stop line. Synchronization
            # holds and the pre-patrol approach still use normal terminal paths.
            agent.continuous_patrol = bool(
                self.continuous and self.behavior.kind == 'patrol'
                and phase == '巡逻' and target is not None
                and pid not in getattr(
                    self.behavior, 'cooperative_waiting_pids', ()))
            steering = (out.get('steering_targets') or {}).get(pid)
            agent.steering_target = (steering if steering is not None
                and self._air_segment_clear(agent, (agent.x, agent.y), steering)
                else None)
            radius = (out.get('loiter_radius') or {}).get(pid)
            if (radius is None and agent.kind=='QUAV' and pid in getattr(self.behavior,'air_pids',())
                    and self.behavior.kind=='hold' and phase in ('坚守在位','接替','增援')):
                radius=float(self.behavior.params.get('air_orbit_radius_m') or 20)
            if agent.kind=='QUAV':
                from task_station_motion import quad_station,finish_station
                radius = None
                if radius is not None and target is not None and not out.get('done'):
                    if quad_station(self,agent,target,radius):
                        loop=agent._task_station_loop
                        self._air_speed_scale[pid]=min(self._air_speed_scale.get(pid,1),loop.speed_mps/max(agent.speed,.1))
                        continue
                if finish_station(agent):formation_handoff=True
            if radius is not None and agent.altitude > 0 and target is not None:
                if (agent.loiter is None
                        or agent.loiter_target is None
                        or distance(agent.loiter_target, target) > 0.35
                        or agent.loiter_requested_radius != float(radius)):
                    self._set_air_loiter(agent, target, radius)
                continue
            # _set_target owns orbit exit when the target actually changes.
            # Clearing a stationary orbit every control tick makes the aircraft
            # alternate between an old approach segment and a fresh orbit.
            if target is None and agent.loiter is not None:
                agent.loiter = None
            self._set_target(agent, target,
                             planned_route=((routes or {}).get(pid)
                                            if (logical_targets.get(pid) is not None and target is not None
                                                and distance(logical_targets[pid][:2], target[:2]) < 1e-6)
                                            else None),
                             pursuit=pid in pursuit_pids, force=formation_handoff, now=t)
            if agent.kind == 'QUAV' and logical_targets.get(pid) is not None and target is not None:
                self.behavior.set_effective_target(pid, logical_targets[pid], target)
            if (target is not None and agent.target_moving and phase not in ('机动','进场','展开','撤离')
                    and pid not in pursuit_pids):agent.continuous_patrol=True
        if getattr(self.behavior,'done',False):
            out['done'] = True
        return out, phase, debug

    def _fail_motion_tick(self, before_states, pid, error, offset):
        from traffic_contract import restore_motion
        for platform_id, state in before_states.items():
            restore_motion(self.agents[platform_id], state)
        self.behavior.done = True
        self.behavior.result = dict(
            success=False, overall='failed', constraint_failure=True,
            termination=str(error), pid=pid)
        self.events.append(dict(
            kind='motion_constraint_failed', pid=pid,
            reason=str(error), t=self.time + offset))
        return True

    def _fixed_wing_peer_conflict(self, agent, before, after, rate):
        """Check a short forward arc before a cross-job encounter is imminent.

        The actual tick still goes through the transition guard.  This preview
        only starts steering early enough for a non-pivoting aircraft; waiting
        for the first intersecting 0.1 s sweep leaves no feasible turn.
        """
        from traffic_contract import separated
        from motion_contract import envelope
        horizon = 4.0
        speed = distance(before[:2], after[:2]) / self.dt
        for peer in self.traffic_peers():
            if peer.pid == agent.pid or peer.kind != 'PLANE':
                continue
            peer_speed = float(getattr(peer, 'air_v', 0.0) or 0.0)
            clearance = (envelope(agent)['footprint_radius_m']
                         + envelope(peer)['footprint_radius_m'])
            if distance(before[:2], (peer.x, peer.y)) > (
                    horizon * (speed + peer_speed) + clearance):
                continue
            own = before
            other = (peer.x, peer.y, peer.z, peer.yaw)
            for tick in range(int(math.ceil(horizon / self.dt))):
                if tick == 0:
                    candidate = after
                else:
                    yaw = clamp_angle(own[3] + rate * self.dt)
                    candidate = (own[0] + speed * self.dt * math.cos(yaw),
                                 own[1] + speed * self.dt * math.sin(yaw),
                                 own[2], yaw)
                next_other = (
                    other[0] + peer_speed * self.dt * math.cos(peer.yaw),
                    other[1] + peer_speed * self.dt * math.sin(peer.yaw),
                    other[2], other[3])
                if not separated(own, candidate, agent, other, next_other, peer):
                    return peer.pid
                own, other = candidate, next_other
        return None

    def _avoid_fixed_wing_traffic(self, agent, before_states, accepted, offset):
        from traffic_contract import separated
        from motion_contract import ConstraintViolation
        before = before_states[agent.pid]['pose']
        limits = limits_for(agent, max(agent.speed, agent.air_v))
        speed = max(limits.min_continuous_speed,
                    agent.air_v - limits.max_decel * self.dt)
        previous_rate = float(getattr(agent, 'air_turn_rate', 0.0))
        rates = [previous_rate]
        for direction in (1.0, -1.0):
            rate = approach(previous_rate, direction * limits.max_yaw_rate,
                            limits.max_yaw_accel * self.dt)
            if rate not in rates:
                rates.append(rate)
        for rate in rates:
            yaw = clamp_angle(agent.yaw + rate * self.dt)
            after = (agent.x + speed * self.dt * math.cos(yaw),
                     agent.y + speed * self.dt * math.sin(yaw),
                     agent.z, yaw)
            if not self._air_segment_clear(agent, before[:2], after[:2]):
                continue
            if self._fixed_wing_peer_conflict(agent, before, after, rate):
                continue
            if any(not separated(
                    before, after, agent.kind, state['pose'],
                    accepted.get(other_id, (None, state['pose'], None))[1],
                    self.agents[other_id].kind)
                   for other_id, state in before_states.items()
                   if other_id != agent.pid):
                continue
            try:
                if self.transition_guard:
                    self.transition_guard(agent.pid, offset, self.dt,
                                          before, after, commit=False)
            except ConstraintViolation:
                continue
            agent.x, agent.y, agent.z, agent.yaw = after
            agent.air_v = speed
            agent.air_turn_rate = rate
            agent.odometer += speed * self.dt
            return after
        return None

    def step(self, record_motion=None):
        out, phase, debug = self._advance_behavior(
            self.time, self.dt if self.continuous else 1.0)
        if (not self._inside and self.behavior.kind != 'assault'
                and distance((self.agents[self.behavior.pids[0]].x,
                              self.agents[self.behavior.pids[0]].y),
                             self._site) < max(4.0, getattr(
                                 self.behavior, 'params', {}).get(
                                 'ring_radius', 4.0))):
            self._inside = True
            self.events.append(dict(t=round(self.time, 2), kind='arrived_area',
                                    job_id=self._job))
        # 步内 10 拍闭环跟随
        for k in range(self.ticks_per_step):
            if k and self.continuous and not out.get('done'):
                out, phase, debug = self._advance_behavior(self.time + k * self.dt, self.dt)
            if self.continuous and out.get('done'):
                break
            before_poses = {pid:(a.x,a.y,a.z,a.yaw) for pid,a in self.agents.items()} if record_motion or self.enforce_profiles else {}
            if self.enforce_profiles:
                from traffic_contract import snapshot_motion
                before_states = {
                    pid: snapshot_motion(agent)
                    for pid, agent in self.agents.items()
                }
            self._control_offset=k*self.dt
            for agent in self.agents.values():
                if getattr(agent, 'disabled', False):
                    continue
                if getattr(agent,'_waiting_loop',None):
                    from waiting_motion import update_wait_motion
                    update_wait_motion(agent)
                if self.task_motion.advance(agent,self.dt):continue
                if self.enforce_profiles and agent.kind == 'QUAV':
                    from motion_contract import ConstraintViolation
                    try:
                        self._advance_polyline(agent,self._air_speed_scale.get(agent.pid,1.0))
                    except ConstraintViolation as exc:
                        return self._fail_motion_tick(
                            before_states, agent.pid, exc, k * self.dt)
                    limits=limits_for(agent,agent.speed)
                    agent.z = approach(agent.z,agent.altitude,
                        (limits.max_climb_rate if agent.altitude>=agent.z else limits.max_descent_rate)*self.dt)
                    continue
                if agent.can_climb and agent.altitude > 0:
                    if agent.loiter is not None:
                        pose, moved = agent.loiter.step(
                            Pose(agent.x, agent.y, agent.z, agent.yaw),
                            self.dt)
                        agent.x, agent.y = pose.x, pose.y
                        agent.yaw = pose.yaw
                        agent.odometer += moved
                        if self.strict_flight:
                            agent.air_v = float(agent.loiter.current_speed or agent.air_v)
                    else:
                        # 空中平台同样按完整规划折线飞行；普通直飞路径只有
                        # 起点和终点，效果与原有空中直飞一致。
                        self._advance_air(agent)
                        capture_radius = max(
                            0.8, min(12.0, agent.speed * 0.45))
                        if self.strict_flight:
                            # A fixed-wing cannot converge inside a 12 m point
                            # while carrying its minimum continuous speed.
                            # Waiting for that impossible radius made the
                            # aircraft repeatedly overfly a withdrawal target
                            # and never arm the terminal orbit.  Start the
                            # station capture once the target is inside the
                            # platform's kinematically reachable turn circle.
                            capture_radius = max(
                                capture_radius,
                                limits_for(
                                    agent, agent.speed
                                ).min_turn_radius + 2.0)
                        if (agent.target is not None
                                # Moving waypoints already describe a flight
                                # path; reaching one must not start another
                                # circle around that transient waypoint.
                                and not agent.target_moving
                                and not getattr(agent,'_task_motion',None)
                                # Recon/patrol routes are discrete scan or
                                # checkpoint targets; orbiting before reaching
                                # them prevents their own progress logic.
                                and not self.continuous
                                and distance((agent.x, agent.y),
                                             agent.target) <= capture_radius):
                            # Fixed-wing aircraft normally enter a station
                            # holding pattern before reaching the exact target
                            # point.  Waiting for a sub-metre point capture
                            # makes a high-speed aircraft overshoot and circle
                            # forever because its minimum turn radius is much
                            # larger than the arrival tolerance.
                            self._set_air_loiter(agent, agent.target)
                    limits=limits_for(agent,agent.speed)
                    climb = ((limits.max_climb_rate if agent.z<agent.altitude else limits.max_descent_rate)
                             if self.enforce_profiles else self._climb_rate()) * self.dt
                    if agent.z < agent.altitude:
                        agent.z = min(agent.altitude, agent.z + climb)
                    elif agent.z > agent.altitude:
                        agent.z = max(agent.altitude, agent.z - climb)
                    continue
                if (self.enforce_profiles or (getattr(agent, 'path_meta', None) or {}).get(
                        'route_source') in (
                            'planned_threat_route', 'threat_aware_route',
                            'scoped_route')):
                    # 威胁规避航路按折线逐段结算；普通道路仍由闭环跟随器
                    # 负责转向和平滑。这样计划线之外不会再出现曲线切角。
                    self._advance_polyline(
                        agent, self._speed_scale.get(agent.pid, 1.0))
                    continue
                if not agent.path or agent.follow is None:
                    continue
                # 风险规避路线由统一规划器同时检查了障碍与威胁；执行层
                # 再交给本地 NavMap 时，会把威胁区又当作硬障碍投影，
                # 在角点持续转向却不前进。
                follower_nav = (
                    None if ((getattr(agent, 'path_meta', None) or {}).get(
                        'route_source') == 'planned_threat_route')
                    else self.nav)
                v, w, state = self._follower_for(agent.pid).step(
                    agent.pose, agent.path, agent.follow, follower_nav, self.dt)
                agent.follow = state
                if state.replan:
                    state.replan = False
                    # 只转向不前进：把车头摆向可通行方向，下一拍重新判断。
                    # 若直接 continue，平台会原地卡死（既不动也不转）。
                    agent.yaw += w * self.dt
                    # 同一次卡住的连续重规划之间留 1 s 冷却，避免每拍都跑 A*。
                    last = getattr(agent, '_replan_at', -9.0)
                    if self.time - last >= 1.0:
                        agent._replan_at = self.time
                        # 威胁区是可穿越的风险区，不是撞墙。若安全投影因
                        # 风险区角点触发，而当前路径本身按规划规避威胁，
                        # 强制用本地 NavMap 重算反而会退回同一条贴角路径；
                        # 从当前位置接上原风险规避路线的剩余航点，交给
                        # 下一个航点解除卡位；若这一小段确实撞实体障碍，
                        # 再回退到本地硬障碍重规划。
                        if ((getattr(agent, 'path_meta', None) or {}).get(
                                'route_source')
                                == 'planned_threat_route'):
                            remaining = list(agent.path[state.index:])
                            if remaining and self.nav.segment_free(
                                    (agent.x, agent.y), remaining[0]):
                                agent.path = [[agent.x, agent.y]] + remaining
                                agent.follow = self._follower_for(
                                    agent.pid).reset()
                            else:
                                self._set_target(agent, agent.target,
                                                 force=True)
                        else:
                            self._set_target(agent, agent.target, force=True)
                    continue
                v *= self._ground_separation_scale(agent)
                agent.yaw += w * self.dt
                agent.x += v * math.cos(agent.yaw) * self.dt
                agent.y += v * math.sin(agent.yaw) * self.dt
                agent.odometer += abs(v) * self.dt
            # 每个内部控制拍都留位姿。回放若只保存"每秒端点"，一条先横移、
            # 再转向的绕角折线会被画成斜穿威胁区的直线，暴露统计也会误判。
            # 这里记录实际闭环位置，mock_fleet 再按步增量写入审计。
            if self.enforce_profiles:
                from motion_contract import ConstraintViolation
                from traffic_contract import (TrafficConflict, hold_for_traffic,
                                              restore_motion, separated,
                                              recover_traffic,
                                              diagnose_deadlock,
                                              traffic_wait_expired)
                accepted = {}
                for pid in sorted(self.agents):
                    agent = self.agents[pid]
                    if getattr(agent, 'disabled', False):
                        continue
                    before = before_poses[pid]
                    after = (agent.x, agent.y, agent.z, agent.yaw)
                    conflict = None
                    try:
                        # Resolve same-job crossings in a stable priority order.
                        # A lower-priority platform waits instead of turning one
                        # crowded control tick into a task-level failure.
                        for other_id, (other_before, other_after,
                                       other_kind) in accepted.items():
                            if not separated(
                                    before, after, agent,
                                    other_before, other_after, other_kind):
                                raise TrafficConflict(other_id)
                        # Do not advance through a peer whose own candidate
                        # may be rejected later in this tick.  Treating every
                        # peer's pre-tick pose as stationary keeps the safe
                        # envelope invariant even when candidates are resolved
                        # sequentially.
                        for other_id, other_before in before_poses.items():
                            if other_id == pid:
                                continue
                            other = self.agents[other_id]
                            if not separated(
                                    before, after, agent,
                                    other_before, other_before, other):
                                raise TrafficConflict(other_id)
                        router = (self._air_router() if agent.can_climb
                                  else getattr(self.nav, 'route_router', None))
                        if (router is not None
                                and not router.profile_pose_free(before,after,agent)):
                            raise ConstraintViolation(
                                'platform_envelope_blocked')
                        if self.transition_guard:
                            self.transition_guard(
                                pid, k * self.dt, self.dt,
                                before, after, commit=False)
                        if not limits_for(agent, agent.speed).can_pivot:
                            rate = clamp_angle(after[3] - before[3]) / self.dt
                            other_id = self._fixed_wing_peer_conflict(
                                agent, before, after, rate)
                            if other_id is not None:
                                proposed = snapshot_motion(agent)
                                restore_motion(agent, before_states[pid])
                                avoided = self._avoid_fixed_wing_traffic(
                                    agent, before_states, accepted, k * self.dt)
                                if avoided is None:
                                    # A constant-velocity forecast is advisory.
                                    # It must not reject a currently certified
                                    # sweep just because no preview arc clears.
                                    restore_motion(agent, proposed)
                                else:
                                    after = avoided
                                    self.events.append(dict(
                                        kind='traffic_avoidance', pid=pid,
                                        other_pid=other_id, held=False,
                                        predictive=True,
                                        t=self.time + k * self.dt))
                    except TrafficConflict as exc:
                        restore_motion(agent, before_states[pid])
                        if not limits_for(agent, agent.speed).can_pivot:
                            if exc.other_pid not in self.agents:
                                agent.replan_after_stop = True
                            avoided = self._avoid_fixed_wing_traffic(
                                agent, before_states, accepted, k * self.dt)
                            if avoided is None:
                                restore_motion(agent, before_states[pid])
                                router = (self._air_router() if agent.can_climb
                                          else getattr(self.nav, 'route_router', None))
                                peers = list(self.agents.values()) + list(
                                    self.traffic_peers())
                                blocker = self.agents.get(exc.other_pid)
                                if blocker is None:
                                    blocker = next(
                                        (peer for peer in peers
                                         if peer.pid == exc.other_pid), None)
                                if not recover_traffic(
                                        agent, peers, router,
                                        self.time + k * self.dt, blocker=blocker):
                                    return self._fail_motion_tick(
                                        before_states, pid, exc, k * self.dt)
                                self.routes.append(dict(
                                    pid=agent.pid, job_id=self._job,
                                    t=self.time + k * self.dt,
                                    to=agent.target,
                                    from_pose=[agent.x, agent.y, agent.z],
                                    path=[list(point) for point in agent.path],
                                    length=sum(
                                        distance(a, b) for a, b in
                                        zip(agent.path, agent.path[1:])),
                                    straight=distance((agent.x, agent.y),
                                                      agent.target),
                                    straight_line_ok=False,
                                    min_clearance=None,
                                    mode='traffic_yield'))
                                avoided = self._avoid_fixed_wing_traffic(
                                    agent, before_states, accepted, k * self.dt)
                                if avoided is None:
                                    return self._fail_motion_tick(
                                        before_states, pid, exc, k * self.dt)
                            accepted[pid] = (before, avoided, agent)
                            self.events.append(dict(
                                kind='traffic_avoidance', pid=pid,
                                other_pid=exc.other_pid, held=False,
                                t=self.time + k * self.dt))
                            continue
                        router = (self._air_router() if agent.can_climb
                                  else getattr(self.nav, 'route_router', None))
                        peers = list(self.agents.values()) + list(
                            self.traffic_peers())
                        blocker = self.agents.get(exc.other_pid)
                        if blocker is None:
                            blocker = next(
                                (peer for peer in peers
                                 if peer.pid == exc.other_pid), None)
                        if recover_traffic(
                                agent,peers,router,self.time+k*self.dt,blocker=blocker):
                            self.routes.append(dict(
                                pid=agent.pid, job_id=self._job,
                                t=self.time + k * self.dt
                                + getattr(self, '_control_offset', 0.0),
                                to=agent.target,
                                from_pose=[agent.x, agent.y, agent.z],
                                path=[list(point) for point in agent.path],
                                length=sum(
                                    distance(a, b) for a, b in
                                    zip(agent.path, agent.path[1:])),
                                straight=distance((agent.x, agent.y),
                                                  agent.target),
                                straight_line_ok=False,
                                min_clearance=None,
                                mode='traffic_yield'))
                        elif not hold_for_traffic(agent):
                            return self._fail_motion_tick(
                                before_states, pid, exc, k * self.dt)
                        conflict = exc
                    except ConstraintViolation as exc:
                        # Static-envelope and continuous-flight failures still
                        # describe an infeasible route.  Restore this tick and
                        # surface the task failure with its original cause.
                        return self._fail_motion_tick(
                            before_states, pid, exc, k * self.dt)
                    if conflict is not None:
                        # A held platform still contributes a stationary swept
                        # segment, including mission elapsed time.
                        if self.transition_guard:
                            self.transition_guard(
                                pid, k * self.dt, self.dt,
                                before, before, commit=True)
                        agent._traffic_last_blocker = conflict.other_pid
                        wait_mark = int(
                            getattr(agent, '_traffic_wait', 0.0) * 10)
                        last_mark = getattr(
                            agent, '_traffic_wait_event_mark', -1)
                        if wait_mark != last_mark:
                            agent._traffic_wait_event_mark = wait_mark
                            self.events.append(dict(
                                kind='traffic_yield', job_id=self._job,
                                pid=pid, other_pid=conflict.other_pid,
                                held=True, t=self.time + k * self.dt))
                        other = self.agents.get(conflict.other_pid)
                        if (other is not None
                                and getattr(agent, '_traffic_wait', 0.0) >= 5.0
                                and getattr(other, '_traffic_last_blocker', None) == pid
                                and getattr(other, '_traffic_wait', 0.0) >= 5.0):
                            deadlock = diagnose_deadlock(self.agents)
                            if deadlock is not None:
                                mark = tuple(sorted(deadlock['cycle']))
                                if getattr(self, '_deadlock_reported', None) != mark:
                                    self._deadlock_reported = mark
                                    self.events.append(dict(
                                        deadlock, job_id=self._job,
                                        t=round(self.time + k * self.dt, 3)))
                        if traffic_wait_expired(agent):
                            from motion_contract import ConstraintViolation
                            return self._fail_motion_tick(
                                before_states, pid,
                                ConstraintViolation('traffic_wait_timeout'),
                                k * self.dt)
                    else:
                        accepted[pid] = (before, after, agent)
                if self.transition_guard:
                    for pid, (before, after, _kind) in accepted.items():
                        self.transition_guard(
                            pid, k * self.dt, self.dt,
                            before, after, commit=True)
            if record_motion:
                for pid,a in self.agents.items():
                    if getattr(a, 'disabled', False):
                        continue
                    action = "loiter" if a.loiter and a.z>0 else phase
                    record_motion(pid,k*self.dt,self.dt,action,before_poses[pid],(a.x,a.y,a.z,a.yaw))
            self.samples.append(dict(
                t=round(self.time + (k+1 if self.enforce_profiles else k) * self.dt, 2), job=self._job,
                phase=phase,
                agents={pid: [round(a.x, 3), round(a.y, 3), round(a.yaw, 3),
                              round(a.z, 3)]
                        for pid, a in self.agents.items()},
                debug=debug))
            if self.ingress_formation and self.ingress_formation.states:
                self.samples[-1]['formations']={p:dict(state) for p,state in
                                                self.ingress_formation.states.items()}
        self.events.extend(self.behavior.drain())
        self.time += 1.0
        return out.get('done', False)

    def run(self, max_steps=260):
        for _ in range(max_steps):
            if self.step():
                break
        return self.result()

    def result(self):
        return dict(job_id=self._job, kind=self.behavior.kind,
                    label=self.behavior.label, site=[round(v, 2) for v in self._site],
                    phase=self.behavior.phase,
                    samples=self.samples, events=self.events,
                    routes=self.routes, metrics=self.behavior.metrics,
                    duration=round(self.time, 2))
