"""Fixed-wing return traffic yields instead of terminal failures.

Regression for the full-map multitask benchmark: two returning aircraft on
20 m recovery layers failed their mutual traffic check on the first climb
tick, and a returning aircraft crossing an active task aircraft failed the
whole task through the cross-job traffic guard.
"""
import math
import unittest
from types import SimpleNamespace as NS

from behavior_runtime import BehaviorRunner
from behaviors import Behavior
from city_nav import NavMap
from mock_fleet import MockFleet
from motion_contract import MissionBudget
from profile_return import (SAFE_RECOVERY_SEPARATION_M,
                            _allocate_recovery_altitude,
                            _request_return_yield, step_return)
from traffic_contract import Traffic, TrafficConflict, separated
from vehicle_kinematics import limits_for


class ReturnTrafficYieldTests(unittest.TestCase):
    def fleet(self, homes):
        class AirOnly:
            def profile_segment_free(self, a, b, p, z0, z1):
                return min(z0, z1) >= 100

            def route(self, a, b, *args, **kwargs):
                return NS(path=[a, b])

        fleet = MockFleet(motion='real', nav=NS(air_motion_router=AirOnly()),
                          home=homes)
        for pid, home in homes.items():
            fleet.platforms[pid] = dict(
                pos=(home[0] + 400, home[1]), yaw=math.pi, z=300,
                battery=1000, active=False, dead=False, _motion_v=60,
                _mission_budget=MissionBudget(50000, 5000000, last_end=0),
                return_profile=dict(kind='PLANE', speed=60, can_climb=True,
                                    move_cost=0, enforce_profiles=True))
        fleet.traffic = Traffic(fleet)
        return fleet

    def advance(self, fleet, now):
        fleet.motion_offsets = {}
        fleet.traffic.reset()
        for pid, st in fleet.platforms.items():
            if st.get('disabled'):
                continue
            step_return(fleet, pid, st, now, set())

    def test_recovery_layers_keep_a_full_combined_envelope_band(self):
        from motion_contract import envelope
        body = envelope('PLANE')
        required = (body['height_m'] + 2 * body['vertical_margin_m'])
        self.assertGreaterEqual(SAFE_RECOVERY_SEPARATION_M, required + 10.0)
        fleet = self.fleet({'plane-a': (0, 0), 'plane-b': (40, 0)})
        limits = limits_for('PLANE', 60)
        first = _allocate_recovery_altitude(fleet, 'plane-a', 300, limits)
        second = _allocate_recovery_altitude(fleet, 'plane-b', 300, limits)
        self.assertGreaterEqual(abs(first - second), required + 10.0)
        self.assertTrue(separated(
            (0, 0, first, 0), (1, 0, first, 0), 'PLANE',
            (0, 0, second, 0), (1, 0, second, 0), 'PLANE'))

    def test_separated_recovery_layers_survive_head_on_returns(self):
        fleet = self.fleet({'plane-a': (0, 0), 'plane-b': (1200, 0)})
        fleet.platforms['plane-a']['pos'] = (400.0, 0.0)
        fleet.platforms['plane-a']['yaw'] = 0.0
        fleet.platforms['plane-b']['pos'] = (800.0, 0.0)
        fleet.platforms['plane-b']['yaw'] = math.pi
        for now in range(1, 900):
            self.advance(fleet, now)
            states = fleet.return_state
            if len(states) == 2 and all(
                    s['status'] in ('recovered', 'failed')
                    for s in states.values()):
                break
        self.assertEqual(
            {pid: state['status'] for pid, state in fleet.return_state.items()},
            {'plane-a': 'recovered', 'plane-b': 'recovered'})
        levels = [fleet.platforms[pid]['z'] for pid in fleet.platforms]
        self.assertNotEqual(levels[0], levels[1])

    def test_blocked_fixed_wing_return_loiters_until_detour_exists(self):
        from unittest.mock import patch
        import traffic_contract
        fleet = self.fleet({'plane-b': (1200, 0)})
        fleet.platforms['plane-b']['pos'] = (800.0, 0.0)
        fleet.platforms['plane-b']['yaw'] = math.pi
        fleet.platforms['plane-b']['return_profile']['speed'] = 40.0
        fleet.platforms['plane-b']['_motion_v'] = 40.0
        self.motion_samples = []
        fleet.motion_recorder = lambda pid, t, dt, phase, before, after, _: (
            self.motion_samples.append(dict(pid=pid, t=t, dt=dt, phase=phase,
                                            before=before, after=after)))
        original_check = traffic_contract.Traffic.check
        peer = NS(pid='ghost', kind='PLANE', x=700.0, y=0.0, z=300.0,
                  yaw=math.pi, speed=60, ground_v=0.0, air_v=0.0,
                  target=(1200.0, 0.0))
        fleet.platforms['ghost'] = dict(
            pos=(700.0, 0.0), yaw=math.pi, z=300.0, battery=1000,
            active=False, dead=False, disabled=True, _motion_v=0.0,
            return_profile=dict(kind='PLANE', speed=60, can_climb=True,
                                move_cost=0, enforce_profiles=True))
        fleet.home['ghost'] = (700.0, 0.0)

        def window_check(self, pid, kind, t, dt, a, b, exclude=()):
            if pid == 'plane-b' and 3.0 < t < 6.0:
                heading = a[3]
                peer.x = a[0] - 130.0 * math.cos(heading)
                peer.y = a[1] - 130.0 * math.sin(heading)
                fleet.platforms['ghost']['pos'] = (peer.x, peer.y)
                if math.dist(a[:2], b[:2]) > 1e-9:
                    raise TrafficConflict('ghost')
            return original_check(self, pid, kind, t, dt, a, b, exclude)

        installed = []

        def recover_after_window(agent, peers, router, at_s, blocker=None):
            if at_s >= 6.0 and not installed:
                installed.append(True)
                agent.path = [[agent.x, agent.y], [1200.0, 0.0]]
                agent.follow.index = 1
                agent.follow.done = False
                return True
            return False

        with patch.object(traffic_contract.Traffic, 'check', window_check), \
                patch('profile_return.recover_traffic',
                      side_effect=recover_after_window):
            for now in range(1, 200):
                self.advance(fleet, now)
                state = fleet.return_state.get('plane-b', {})
                if state.get('status') in ('recovered', 'failed'):
                    break
        self.assertEqual(fleet.return_state['plane-b']['status'], 'recovered')
        self.assertTrue(any(
            e['kind'] == 'traffic_yield' and e.get('loiter')
            for e in fleet.behavior_events))
        resumed = [e for e in fleet.behavior_events
                   if e['kind'] == 'traffic_loiter_resumed']
        self.assertTrue(resumed)
        state = fleet.return_state['plane-b']
        agent = fleet.platforms['plane-b']['_return_agent']
        self.motion_context = dict(state=state, events=fleet.behavior_events)
        self.assertEqual(tuple(state['landing_center']), agent.loiter.center)
        self.assertEqual(state['landing_radius'], agent.loiter.radius)
        self.assertFalse(agent._return_loiter)
        self.assertGreaterEqual(state['hold_stable_s'], 5.0)
        # The injected window rejects every moving candidate; after it ends
        # the aircraft must fly continuously back to the original orbit.
        limits = limits_for(agent, 40.0)
        for sample in self.motion_samples:
            if sample['t'] < 6.0:
                continue
            a, b, dt = sample['before'], sample['after'], sample['dt']
            self.assertGreaterEqual(math.dist(a[:2], b[:2]) / dt,
                                    limits.min_continuous_speed - 1e-6)
            self.assertLessEqual(math.dist(a[:2], b[:2]) / dt,
                                 40.0 + 1e-6)

    def test_recovery_approach_enters_reserved_band_before_nearby_hold(self):
        # Frozen multitask case: the second aircraft approached at 460 m,
        # began climbing only at capture, and froze beside a recovered 480 m
        # peer while trying to reach its allocated 520 m band.
        fleet = self.fleet({'incoming': (-271.215, -193.113),
                            'holding': (-250.6, -79.7)})
        fleet.platforms['incoming'].update(
            pos=(-1175.6703746861504, 153.72063678303476),
            z=460, yaw=.8847442708106459, _motion_v=28.3333333333)
        fleet.platforms['incoming']['return_profile']['speed'] = 28.3333333333
        fleet.platforms['holding'].update(
            pos=(-552.919770554565, -84.31932278251574),
            z=480, yaw=-.9621175659776356, _motion_v=0)
        fleet.return_state['holding'] = dict(
            status='recovered', stage='safe_loiter', motion_stopped=True)
        fleet._safe_recovery_altitudes = {'holding': 480, 'incoming': 520}
        original_commit = fleet.traffic.commit
        motion = []

        def checked_commit(pid, at_s, dt, before, after):
            if pid == 'incoming':
                peer = fleet.platforms['holding']
                pose = (*peer['pos'], peer['z'], peer['yaw'])
                self.assertTrue(separated(
                    before, after, 'PLANE', pose, pose, 'PLANE'))
                motion.append((before, after, dt))
            original_commit(pid, at_s, dt, before, after)

        fleet.traffic.commit = checked_commit
        for now in range(1, 180):
            self.advance(fleet, now)
            state = fleet.return_state.get('incoming', {})
            if state.get('status') in ('recovered', 'failed'):
                break
        self.assertEqual(fleet.return_state['incoming']['status'], 'recovered')
        self.assertTrue(any(a[2] < b[2] for a, b, _ in motion))
        limits = limits_for('PLANE', 28.3333333333)
        self.assertTrue(all(math.dist(a[:2], b[:2]) / dt
                            >= limits.min_continuous_speed - 1e-6
                            for a, b, dt in motion))
        self.assertTrue(all(0 <= b[2] - a[2]
                            <= limits.max_climb_rate * dt + 1e-6
                            for a, b, dt in motion))

    def test_first_tick_envelope_rejection_retries_instead_of_failing(self):
        fleet = self.fleet({'plane-a': (0, 0)})
        router = fleet.nav.air_motion_router
        original = router.profile_segment_free
        state = {'rejections': 0}

        def reject_first_move(a, b, p, z0, z1):
            if (state['rejections'] < 12 and math.dist(a, b) > 1e-9
                    and 380.0 < a[0] <= 400.0):
                state['rejections'] += 1
                return False
            return original(a, b, p, z0, z1)

        router.profile_segment_free = reject_first_move
        for now in range(1, 200):
            self.advance(fleet, now)
            result = fleet.return_state.get('plane-a', {})
            if result.get('status') in ('recovered', 'failed'):
                break
        self.assertGreaterEqual(state['rejections'], 10)
        self.assertEqual(fleet.return_state['plane-a']['status'], 'recovered')

    def test_parking_cluster_only_probes_a_body_on_the_remaining_route(self):
        # A recovered ground peer that is merely nearby must not trigger an
        # evacuation search: dense recovery clusters put a dozen returned
        # bodies within 40 m, and routing 64 candidates for each of them every
        # retry stalled the return phase at roughly one simulated second per
        # minute.
        from unittest.mock import patch
        routes = []

        class Router:
            def route(self, start, goal, *args, **kwargs):
                routes.append((tuple(start), tuple(goal)))
                return NS(path=[start, goal])

            def profile_segment_free(self, start, end, platform, z0, z1):
                return True

        router = Router()

        def peer(pid, x, y):
            return NS(pid=pid, kind='UGV', x=x, y=y, z=0.0, yaw=0.0,
                      speed=2.0, ground_v=0.0, air_v=0.0, target=(x, y),
                      arrive_tol=0.5)

        off_route = [peer(f'off-{index}', 30.0, 10.0 + index * 2.0)
                     for index in range(8)]
        on_route = peer('z-on-route', 30.0, 0.0)
        profiles = {item.pid: dict(kind='UGV', speed=2.0, motion={},
                                   can_climb=False, move_cost=0)
                    for item in off_route + [on_route]}
        fleet = NS(return_state={item.pid: dict(status='returned')
                                 for item in off_route + [on_route]},
                   platforms={pid: dict(return_profile=profile)
                              for pid, profile in profiles.items()},
                   home={item.pid: (item.x, item.y)
                         for item in off_route + [on_route]},
                   behavior_events=[])
        agent = NS(pid='waiter', kind='UGV', x=0.0, y=0.0, z=0.0, yaw=0.0,
                   speed=2.0, ground_v=0.0, air_v=0.0, target=(100.0, 0.0),
                   path=[[0.0, 0.0], [100.0, 0.0]],
                   follow=NS(index=1))

        self.assertFalse(_request_return_yield(
            fleet, agent, off_route, router, 10.0))
        self.assertEqual(routes, [])

        with patch('traffic_contract._bounded_peer_grid', return_value=None):
            self.assertTrue(_request_return_yield(
                fleet, agent, [on_route], router, 20.0))
        self.assertGreater(len(routes), 0)
        self.assertEqual(fleet.return_state['z-on-route']['yield_for'], 'waiter')
        self.assertTrue(any(event['kind'] == 'return_yield_started'
                            and event['pid'] == 'z-on-route'
                            for event in fleet.behavior_events))

    def test_returning_holder_yields_only_to_a_lower_pid(self):
        # Two returning ground bodies can meet nose-to-nose while one is
        # already holding a bay for a third.  The lower pid claims right of
        # way; the reverse request is refused, so they cannot yield forever.
        from unittest.mock import patch

        class Router:
            def route(self, start, goal, *args, **kwargs):
                return NS(path=[start, goal])

            def profile_segment_free(self, start, end, platform, z0, z1):
                return True

        def scenario(agent_pid, blocker_pid, stage='yield_hold'):
            blocker = NS(pid=blocker_pid, kind='UGV', x=30.0, y=0.0, z=0.0,
                         yaw=0.0, speed=2.0, ground_v=0.0, air_v=0.0,
                         target=(30.0, 0.0), arrive_tol=0.5)
            fleet = NS(return_state={blocker_pid: dict(
                           status='returning', stage=stage)},
                       platforms={blocker_pid: dict(return_profile=dict(
                           kind='UGV', speed=2.0, motion={},
                           can_climb=False, move_cost=0))},
                       home={blocker_pid: (30.0, 0.0)},
                       behavior_events=[])
            agent = NS(pid=agent_pid, kind='UGV', x=0.0, y=0.0, z=0.0,
                       yaw=0.0, speed=2.0, ground_v=0.0, air_v=0.0,
                       target=(100.0, 0.0),
                       path=[[0.0, 0.0], [100.0, 0.0]],
                       follow=NS(index=1))
            return fleet, agent, blocker

        with patch('traffic_contract._bounded_peer_grid', return_value=None):
            fleet, agent, blocker = scenario('a-requester', 'b-holder')
            self.assertTrue(_request_return_yield(
                fleet, agent, [blocker], Router(), 10.0))
            self.assertEqual(fleet.return_state['b-holder']['yield_for'],
                             'a-requester')

            fleet, agent, blocker = scenario('z-requester', 'a-holder')
            self.assertFalse(_request_return_yield(
                fleet, agent, [blocker], Router(), 10.0))
            self.assertEqual(fleet.return_state['a-holder']['stage'],
                             'yield_hold')

            fleet, agent, blocker = scenario('a-requester', 'b-holder')
            fleet.return_state['b-holder']['yield_for'] = 'a-requester'
            self.assertFalse(_request_return_yield(
                fleet, agent, [blocker], Router(), 10.0))
            self.assertEqual(fleet.return_state['b-holder']['yield_for'],
                             'a-requester')

            # A higher pid has already escaped one yield leg in the frozen
            # five-task run.  It must not ask the lower pid to yield while
            # that lower pid is still approaching the bay, or the pair parks
            # nose-to-nose until max_ticks.
            fleet, agent, blocker = scenario(
                'rover_26', 'rover_23', stage='yield_approach')
            self.assertFalse(_request_return_yield(
                fleet, agent, [blocker], Router(), 20.0))
            self.assertNotIn('yield_for', fleet.return_state['rover_23'])

            # rover_23 had already returned and parked when rover_26 reached
            # the same corridor in the full rerun.  The higher pid must not
            # pull the lower returned body back onto the road.
            fleet, agent, blocker = scenario('rover_26', 'rover_23')
            fleet.return_state['rover_23'] = dict(status='returned')
            self.assertFalse(_request_return_yield(
                fleet, agent, [blocker], Router(), 20.0))
            self.assertEqual(fleet.return_state['rover_23']['status'],
                             'returned')
            self.assertNotIn('yield_for', fleet.return_state['rover_23'])

    def test_crowded_quav_returns_use_deterministic_priority_not_mutual_hold(self):
        # Frozen linkage run: these two QUAVs returned at 85 m and 105 m.
        # Vertical-layer exemption is disabled, so their converging routes
        # must keep the configured 12 m horizontal spacing.  At 1007 s both
        # eventually entered traffic_yield toward each other and timed out at
        # 1128 s.  Start from the last safe pre-conflict poses and verify the
        # lower pid keeps moving while the higher pid yields.
        from behavior_runtime import AgentState
        from quad_coordination import pair_spacing

        class Router:
            def profile_segment_free(self, start, end, platform, z0, z1):
                return True

            def route(self, start, goal, *args, **kwargs):
                return NS(path=[start, goal])

        rows = [
            dict(pid='rover_46', home=(-142.595, -201.7773),
                 pos=(-112.2606946501462, -202.56808427837146),
                 z=85.0, yaw=-3.092616092981446),
            dict(pid='rover_50', home=(-123.5393, -205.1853),
                 pos=(-118.30616907967588, -215.83718314620933),
                 z=105.0, yaw=1.934152985509688),
        ]
        homes = {row['pid']: row['home'] for row in rows}
        fleet = MockFleet(
            motion='real',
            nav=NS(air_motion_router=Router(), route_router=Router()),
            home=homes,
        )
        for row in rows:
            pid = row['pid']
            profile = dict(kind='QUAV', speed=7.0, can_climb=True,
                           move_cost=0, enforce_profiles=True)
            fleet.platforms[pid] = dict(
                pos=row['pos'], yaw=row['yaw'], z=row['z'],
                battery=100.0, active=False, dead=False, _motion_v=7.0,
                _arrive_tol=0.5,
                _mission_budget=MissionBudget(50000, 5000000, last_end=0),
                return_profile=profile,
            )
            agent = AgentState(
                pid=pid, x=row['pos'][0], y=row['pos'][1], z=row['z'],
                yaw=row['yaw'], kind='QUAV', can_climb=True,
                altitude=row['z'], speed=7.0, air_v=7.0, ground_v=0.0,
            )
            agent.follow = NS(index=1, done=False)
            agent.path = [row['pos'], row['home']]
            agent.target = row['home']
            fleet.platforms[pid]['_return_agent'] = agent
            fleet.return_state[pid] = dict(
                status='returning', home=list(row['home']), started=0,
                path=[row['pos'], row['home']], index=1, cruise=row['z'],
                stage='air_hold', landing_center=list(row['home']),
                landing_radius=60.0, recovery_mode='air_hold',
                recovery_altitude=row['z'],
            )
        fleet.traffic = Traffic(fleet)
        first_agent = fleet.platforms['rover_46']['_return_agent']
        second_agent = fleet.platforms['rover_50']['_return_agent']
        minimum = pair_spacing(first_agent, second_agent)
        held_by_time = {}

        for now in range(1, 30):
            fleet.motion_offsets = {}
            fleet.traffic.reset()
            for pid, state in fleet.platforms.items():
                step_return(fleet, pid, state, now, set())
            minimum = min(minimum, math.dist(
                (first_agent.x, first_agent.y),
                (second_agent.x, second_agent.y),
            ))
            for event in fleet.behavior_events:
                if event.get('kind') != 'traffic_yield' or not event.get('held'):
                    continue
                held = held_by_time.setdefault(event['recorded_at_sim_s'], set())
                held.add(event['pid'])
            if all(fleet.return_state[pid]['status'] in
                   ('recovered', 'returned', 'failed') for pid in homes):
                break

        self.assertEqual(
            {pid: fleet.return_state[pid]['status'] for pid in homes},
            {'rover_46': 'recovered', 'rover_50': 'recovered'},
        )
        self.assertGreaterEqual(minimum, pair_spacing(
            first_agent, second_agent,
        ) - 1e-6)
        self.assertFalse(any(len(held) > 1
                             for held in held_by_time.values()))
        self.assertTrue(any(held == {'rover_50'}
                            for held in held_by_time.values()))

    def test_crowded_quav_escape_is_lower_pid_only_and_never_worsening(self):
        from behavior_runtime import AgentState

        lower = AgentState('rover_46', -119.75, -202.95, z=85,
                           yaw=-3.095, kind='QUAV', speed=7)
        higher = AgentState('rover_50', -118.81, -214.51, z=105,
                            yaw=1.937, kind='QUAV', speed=7)
        lower_pose = (lower.x, lower.y, lower.z, lower.yaw)
        higher_pose = (higher.x, higher.y, higher.z, higher.yaw)
        lower_turn = (lower.x, lower.y, lower.z, lower.yaw - .004)
        higher_turn = (higher.x, higher.y, higher.z, higher.yaw + .004)

        # The lower pid may turn in place while the pair is already inside
        # the 12 m spacing, because that cannot reduce swept separation.
        self.assertTrue(separated(
            lower_pose, lower_turn, lower, higher_pose, higher_pose, higher))
        self.assertFalse(separated(
            higher_pose, higher_turn, higher, lower_pose, lower_pose, lower))
        # The escape is not permission to continue toward the peer.
        closer = (lower.x + .7, lower.y, lower.z, lower.yaw)
        self.assertFalse(separated(
            lower_pose, closer, lower, higher_pose, higher_pose, higher))

    def test_stale_return_recovery_retreats_then_replans_to_home(self):
        # The frozen exact case fell back from ground formation 13 at
        # (-1027.2, -307.1).  The blocking formation then moved more than
        # 200 m away, but the ordinary recovery cache remained failed and
        # the two TANKs stood still until the return progress timeout.
        from behavior_runtime import AgentState
        from unittest.mock import patch

        class Router:
            def route(self, start, goal, *args, **kwargs):
                return NS(path=[start, goal])

            def profile_segment_free(self, *args, **kwargs):
                return True

        router = Router()
        home = (100.0, 0.0)
        fleet = MockFleet(
            motion='real',
            nav=NS(air_motion_router=router, route_router=router),
            home={'tank': home},
        )
        start = (0.0, 0.0)
        fleet.platforms['tank'] = dict(
            pos=start, yaw=0.0, z=0.0, battery=100.0,
            active=False, dead=False, _motion_v=0.0, _arrive_tol=0.5,
            _mission_budget=MissionBudget(50000, 5000000, last_end=0),
            return_profile=dict(
                kind='TANK', speed=5.5555556, can_climb=False,
                move_cost=0.0, enforce_profiles=True),
        )
        agent = AgentState(
            'tank', *start, z=0.0, yaw=0.0, kind='TANK',
            speed=5.5555556, ground_v=0.0,
        )
        agent.follow = NS(index=1, done=False)
        agent.path = [start, home]
        agent.target = home
        agent.replan_after_stop = True
        agent._traffic_wait = 3.0
        fleet.platforms['tank']['_return_agent'] = agent
        fleet.return_state['tank'] = dict(
            status='returning', home=list(home), started=0,
            path=[list(start), list(home)], index=1, cruise=0.0,
            stage='approach', landing_center=list(home),
            landing_radius=10.0, recovery_mode=None,
            recovery_altitude=None,
        )
        fleet.traffic = Traffic(fleet)

        with patch('profile_return.recover_traffic', return_value=False):
            fleet.motion_offsets = {}
            fleet.traffic.reset()
            step_return(fleet, 'tank', fleet.platforms['tank'], 1, set())

        self.assertEqual(fleet.return_state['tank']['status'], 'returning')
        self.assertGreater(math.dist(start, fleet.platforms['tank']['pos']), 0.1)
        self.assertTrue(any(
            event['kind'] == 'return_escape_started'
            for event in fleet.behavior_events))

        for now in range(2, 80):
            fleet.motion_offsets = {}
            fleet.traffic.reset()
            step_return(fleet, 'tank', fleet.platforms['tank'], now, set())
            if fleet.return_state['tank']['status'] == 'returned':
                break
        self.assertEqual(fleet.return_state['tank']['status'], 'returned')
        self.assertLess(math.dist(fleet.platforms['tank']['pos'], home), 1.0)

    def _task_return_encounter(self):
        nav = NavMap((-2000, -2000, 2000, 2000), [])
        from behaviors import PatrolBehavior
        loop = [[300, 0], [900, 0], [900, 300], [300, 300]]
        behavior = PatrolBehavior(
            dict(job_id='patrol', pos=[600, 150]), nav, ['task-plane'],
            dict(waypoints=loop, cycles=1,
                 roles={'task-plane': 'patrol:2'},
                 air_patrol_speed_mps=40, enforce_platform_profiles=True,
                 allow_air_route_expand=True))
        behavior.set_platform_caps(
            {'task-plane': dict(kind='PLANE', can_climb=True, start_z=300)})
        runner = BehaviorRunner(nav, behavior, {'task-plane': (0, 0, 0)},
                                speeds={'task-plane': 40},
                                caps={'task-plane': dict(
                                    kind='PLANE', can_climb=True, start_z=300)})
        agent = runner.agents['task-plane']
        # 60 m/s needs a 787 m turn radius and cannot fit this loop even
        # with its permitted expansion.  Use the unchanged profile's legal
        # 40 m/s speed, then put the returning peer across its actual ingress.
        agent.air_v = 40
        agent.heading_initialized = True
        peer = NS(pid='return-plane', kind='PLANE', x=240.0, y=-45.0,
                  z=300.0, yaw=math.pi, speed=40, ground_v=0.0, air_v=40.0,
                  target=(0.0, 0.0))
        runner.traffic_peers = lambda: [peer]
        return runner, peer

    def test_task_fixed_wing_yields_to_returning_peer_without_task_failure(self):
        runner, peer = self._task_return_encounter()
        agent, behavior = runner.agents['task-plane'], runner.behavior
        self.motion_samples = []
        initial = (peer.x, peer.y)
        from quad_coordination import swept_distance
        from motion_contract import envelope
        minimum_spacing = envelope(agent)['footprint_radius_m'] + envelope(peer)['footprint_radius_m']

        def guard(pid, offset, duration, before, after, commit=False):
            peer_before = (peer.x, peer.y, peer.z, peer.yaw)
            end = (peer.x - duration * peer.speed, peer.y, peer.z, peer.yaw)
            if commit:
                self.assertTrue(separated(before, after, agent,
                                          peer_before, end, peer))
                self.motion_samples.append(dict(
                    pid=pid, t=runner.time + offset, dt=duration,
                    before=before, after=after, peer_before=peer_before,
                    peer_after=end,
                    spacing_m=swept_distance(before, after, peer_before, end)))
                peer.x -= duration * peer.speed
                return
            if not separated(before, after, 'PLANE',
                             peer_before, end, 'PLANE'):
                raise TrafficConflict(peer.pid)

        runner.transition_guard = guard
        for _ in range(8):
            done = runner.step()
            peer.x -= max(0.0, 1.0 - runner.dt * runner.ticks_per_step) \
                * peer.speed
            self.assertFalse(done)
        self.assertFalse(getattr(behavior, 'done', False))
        self.assertIsNone(getattr(behavior, 'result', None))
        self.assertGreater(agent.odometer, 200.0)
        self.assertTrue(any(event['kind'] == 'traffic_avoidance'
                            and event['other_pid'] == 'return-plane'
                            for event in runner.events))
        limits = limits_for(agent, 40.0)
        previous_rate = 0.0
        previous_speed = 40.0
        for sample in self.motion_samples:
            a, b, dt = sample['before'], sample['after'], sample['dt']
            speed = math.dist(a[:2], b[:2]) / dt
            rate = math.atan2(math.sin(b[3] - a[3]), math.cos(b[3] - a[3])) / dt
            self.assertGreaterEqual(sample['spacing_m'], minimum_spacing - 1e-6)
            self.assertGreaterEqual(speed, limits.min_continuous_speed - 1e-6)
            self.assertLessEqual(speed, 40.0 + 1e-6)
            self.assertLessEqual(abs(speed - previous_speed), limits.max_accel * dt + 1e-6)
            self.assertLessEqual(abs(rate), limits.max_yaw_rate + 1e-6)
            self.assertLessEqual(abs(rate - previous_rate), limits.max_yaw_accel * dt + 1e-6)
            previous_speed, previous_rate = speed, rate
        self.assertLess(peer.x, initial[0])
        self.motion_context = dict(events=runner.events,
                                   minimum_spacing_m=minimum_spacing)

    def test_predictive_conflict_alone_does_not_fail_a_clear_motion_tick(self):
        from unittest.mock import patch
        runner, peer = self._task_return_encounter()

        def guard(pid, offset, duration, before, after, commit=False):
            end = (peer.x - duration * peer.speed, peer.y, peer.z, peer.yaw)
            if commit:
                peer.x = end[0]
            elif not separated(before, after, 'PLANE',
                               (peer.x, peer.y, peer.z, peer.yaw), end, peer):
                raise TrafficConflict(peer.pid)

        runner.transition_guard = guard
        with patch.object(runner, '_avoid_fixed_wing_traffic', return_value=None) as avoid:
            self.assertFalse(runner.step())
        self.assertTrue(avoid.called)
        self.assertFalse(runner.behavior.done)
        self.assertGreater(runner.agents['task-plane'].odometer, 28.3)

    def test_infeasible_fixed_wing_patrol_still_rejects_oversized_turn(self):
        from behaviors import PatrolBehavior
        nav = NavMap((-2000, -2000, 2000, 2000), [])
        behavior = PatrolBehavior(
            dict(job_id='patrol', pos=[600, 150]), nav, ['task-plane'],
            dict(waypoints=[[300, 0], [900, 0], [900, 300], [300, 300]],
                 air_patrol_speed_mps=60, enforce_platform_profiles=True))
        runner = BehaviorRunner(
            nav, behavior, {'task-plane': (0, 0, 0)},
            speeds={'task-plane': 60}, caps={'task-plane': dict(
                kind='PLANE', can_climb=True, start_z=300)})
        behavior.set_platform_caps(
            {'task-plane': dict(kind='PLANE', can_climb=True, start_z=300)})
        self.assertTrue(runner.step())
        self.assertEqual(behavior.result['termination'], 'air_patrol_turn_infeasible')


if __name__ == '__main__':
    unittest.main()
