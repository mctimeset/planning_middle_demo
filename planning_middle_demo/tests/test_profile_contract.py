import math
import unittest
from types import SimpleNamespace
from unittest.mock import patch

from behavior_runtime import AgentState
from motion_contract import MissionBudget, ConstraintViolation, advance_stoppable
from interop.message import parse_message
from interop.routing import Router


def inputs(kind='QUAV', remaining=None):
    from interop.platform_profiles import planning_for
    ids = {'UGV': 1, 'TANK': 21, 'PLANE': 31, 'QUAV': 51}
    speeds = {'UGV': 10, 'TANK': 15, 'PLANE': 60, 'QUAV': 20}
    endurance = {'UGV': 28800, 'TANK': 23040, 'PLANE': 57600, 'QUAV': 1800}
    altitudes = {'UGV': 0, 'TANK': 0, 'PLANE': 300, 'QUAV': 60}
    unit = dict(
        unit_id='test', robot_id=ids[kind], platform_class=kind,
        position=[0, 0], speed_mps=planning_for(kind)['planning_speed_mps'],
        endurance_s=endurance[kind],
        altitude_m=altitudes[kind],
        capabilities={'PTL': 2, 'RCN': 2}, status='READY')
    if remaining is not None:
        unit['remaining_path_m'] = remaining
    formation = dict(
        formation={'units': [unit]}, constraints=[],
        meta=dict(
            enforce_platform_profiles=True,
            enforce_air_turns=True,
            motion_model='acceleration_limited',
            cell_size_m=1,
            grid_bounds_m=[-500, -500, 500, 500],
            grid_cell_m=1,
            map_scene_bounds=[-500, -500, 500, 500]))
    message = dict(
        schema_version='0.3', message_id='test',
        issued_at='2026-11-21T00:00:00Z', source='UPPER',
        tasks=[dict(
            task_id='T1', task_type='T-PTL', priority=1,
            target={'patrol_area': [[100, -31], [162, -31], [162, 31], [100, 31]]},
            window={'start_s': 0, 'end_s': 1800},
            required_capabilities={'PTL': 1}, min_units=1, max_units=1,
            params=dict(duration_s=150, cycles=1, follow_boundary=True))])
    return message, formation


class ProfileContractTests(unittest.TestCase):
    def test_quad_range_contract(self):
        from interop.platform_profiles import motion_spec_for
        spec=motion_spec_for('QUAV')
        self.assertEqual(spec['mission_path_budget_m'],50000)
        self.assertGreater(spec['mission_time_budget_s'],1e20)
        self.assertAlmostEqual(spec['max_speed_mps'],71.6/3.6)
        ledger=MissionBudget(1e30,spec['mission_path_budget_m'],last_end=0,hover_rate_mps=spec['hover_range_factor']*spec['max_speed_mps'])
        ledger.charge(60,(0,0,10,0),(0,0,10,0))
        self.assertAlmostEqual(ledger.used_path,1074)
        self.assertAlmostEqual(ledger.actual_path_m,0)

    def test_fractional_work_terminal_feedback_is_not_rounded_below_completion(self):
        from run_demo_v2 import simulate
        scenario = dict(
            protocol='middle-demo/v2',
            platforms=[dict(robot_no=1, pos=[0, 0])],
            jobs=[dict(
                job_id='fractional', pos=[0, 0], work=1 / 3,
                window=[0, 20], crew=1, need_payload=0, need_sensor=None,
                altitude=0)])
        report, _ = simulate(scenario, max_ticks=30, motion='teleport')
        self.assertTrue(report['all_succeeded'], report['jobs'])

    def test_current_fleet_identity_altitude_and_overspeed_validation(self):
        import fleet
        message, formation = inputs()
        platform = parse_message(message, formation).platforms[0]
        self.assertTrue(platform.is_air)
        self.assertEqual(fleet.kind_of(41), 'QUAV')
        self.assertEqual(fleet.kind_of(50), 'QUAV')
        self.assertEqual(fleet.kind_of(31), 'PLANE')
        with self.assertRaises(ValueError):
            fleet.kind_of(51)
        self.assertEqual(platform.motion_spec['mission_path_budget_m'], 50000)
        for key, value in [
                ('remaining_path_m', 50001), ('altitude_m', -1)]:
            message, formation = inputs()
            formation['formation']['units'][0][key] = value
            with self.assertRaises(ValueError):
                parse_message(message, formation)

    def test_budget_charges_wait_3d_path_and_does_not_reset(self):
        ledger = MissionBudget(10, 5, last_end=0)
        ledger.charge(2, (0, 0, 0, 0), (0, 0, 0, 0))
        ledger.charge(3, (0, 0, 0, 0), (0, 0, 3, 0))
        ledger.charge(4, (0, 0, 3, 0), (2, 0, 3, 0))
        self.assertEqual(ledger.used_time, 4)
        self.assertEqual(ledger.used_path, 5)
        with self.assertRaisesRegex(ConstraintViolation, 'path_budget'):
            ledger.charge(5, (2, 0, 3, 0), (2.1, 0, 3, 0))
        self.assertEqual(ledger.used_path, 5)
        with self.assertRaisesRegex(ConstraintViolation, 'time_budget'):
            ledger.charge(11, (2, 0, 3, 0), (2, 0, 3, 0))

    def test_ground_acceleration_braking_and_pivot_without_teleport(self):
        agent = AgentState(
            'g', 0, 0, kind='TANK', speed=15,
            path=[(0, 0), (100, 0), (100, 80)])
        agent.follow = SimpleNamespace(index=1, done=False)
        previous = 0.0
        from interop.platform_profiles import motion_spec_for
        tank_spec = motion_spec_for('TANK')
        for _ in range(5000):
            before = (agent.x, agent.y, agent.yaw)
            advance_stoppable(agent, .1, 15)
            self.assertLessEqual(
                agent.ground_v - previous,
                tank_spec['max_accel_mps2'] * .1 + 1e-6)
            self.assertLessEqual(
                previous - agent.ground_v,
                tank_spec['max_deceleration_mps2'] * .1 + 1e-6)
            self.assertLessEqual(abs(agent.yaw - before[2]), .060001)
            self.assertLessEqual(
                math.dist(before[:2], (agent.x, agent.y)), 1.500001)
            previous = agent.ground_v
            if agent.follow.done:
                break
        self.assertTrue(agent.follow.done)
        self.assertAlmostEqual(agent.x, 100)
        self.assertAlmostEqual(agent.y, 80)

    def test_footprint_width_vertical_margin_and_swept_segment(self):
        message, formation = inputs('UGV')

        def box(x0, x1):
            return dict(
                type='no_go', applies_to='ground',
                area={'polygon': [
                    [x0, -100], [x1, -100], [x1, 200], [x0, 200]]})

        formation['constraints'] = [box(-100, -3), box(3, 100)]
        scenario = parse_message(message, formation)
        router = Router(scenario, [])
        ground = scenario.platforms[0]
        self.assertTrue(router.profile_segment_free((0, 0), (0, 100), ground))
        self.assertFalse(
            router.profile_segment_free((2, 0), (2, 100), 'TANK'))
        message, formation = inputs()
        formation['constraints'] = [dict(
            type='no_go', applies_to='all', height_m=100,
            area={'polygon': [[-10, -10], [10, -10], [10, 10], [-10, 10]]})]
        scenario = parse_message(message, formation)
        router = Router(scenario, [])
        self.assertFalse(
            router.profile_segment_free((-20, 0), (20, 0), 'QUAV', 100.05, 100.05))
        self.assertTrue(
            router.profile_segment_free((-20, 0), (20, 0), 'QUAV', 101, 101))

    def test_grid_shortcuts_keep_physical_clearance_for_subcell_obstacles(self):
        from interop.geometry import segment_polygon_distance
        for offset in (0, .17, .53, .89):
            message, formation = inputs('UGV')
            formation['meta']['grid_bounds_m'] = [-30, -30, 40, 40]
            polygon = [
                [offset, offset], [10 + offset, offset],
                [10 + offset, 10 + offset], [offset, 10 + offset]]
            formation['constraints'] = [dict(
                type='no_go', applies_to='ground',
                area={'polygon': polygon})]
            scenario = parse_message(message, formation)
            path = Router(scenario, []).route(
                (-10, 5), (20, 5), platform=scenario.platforms[0]).path
            from interop.platform_profiles import envelope_for
            ground_radius=envelope_for('UGV')['footprint_radius_m']
            self.assertGreater(len(path), 2)
            self.assertTrue(all(
                segment_polygon_distance(a, b, polygon) >= ground_radius - 1e-8
                for a, b in zip(path, path[1:])))

    def test_planner_rejects_path_budget_including_return(self):
        from interop.scheduler import Planner
        message, formation = inputs(remaining=220)
        plan = Planner(parse_message(message, formation)).plan()
        self.assertFalse(plan.assignments)
        self.assertIn('PATH_BUDGET', str(plan))

    def test_patrol_budget_uses_loop_distance_not_duration_times_cruise(self):
        from interop.scheduler import Planner
        message, formation = inputs(remaining=6000)
        scenario = parse_message(message, formation)
        planner = Planner(scenario)
        candidate, reject = planner._evaluate_platform(
            planner.subtasks[0], scenario.platforms[0], 0)
        self.assertIsNotNone(candidate, reject)
        distance = planner._task_movement_distance(
            planner.subtasks[0], scenario.platforms[0], 150,
            scenario.cell_size_m)
        self.assertAlmostEqual(distance, 150*.9*71.6/3.6)
        self.assertNotAlmostEqual(distance, 150 * scenario.platforms[0].speed_mps)

    def test_patrol_runtime_bridge_preserves_motion_parameters(self):
        from interop.runtime import to_v2_dict
        message, formation = inputs()
        expected = {
            'air_patrol_speed_mps': 20.0,
            'air_route_inset_m': 2.0,
            'air_route_point_spacing_m': 6.0,
            'air_patrol_radius_m': 12.0,
            'air_orbit_period_s': 40.0,
            'air_orbit_entry_margin_m': 5.0,
            'air_pass_tolerance_m': 1.5,
            'air_max_yaw_rate': 0.8,
            'air_max_yaw_accel': 0.4,
            'corner_lookahead_m': 2.5,
        }
        message['tasks'][0]['params'].update(expected)
        behavior = to_v2_dict(parse_message(message, formation))['jobs'][0]['_behavior']
        for key, value in expected.items():
            self.assertEqual(behavior.get(key), value, key)

    def test_real_behavior_dispatch_includes_transit_lead_time(self):
        from interop.runtime import _interop_dispatch_timing
        items = [
            SimpleNamespace(start_s=616.2, end_s=1243.12, travel_s=151.0),
            SimpleNamespace(start_s=616.2, end_s=1243.12, travel_s=616.2)]
        self.assertEqual(
            _interop_dispatch_timing(items, 0, 'real', True),
            (0.0, 616.2, 1243.12))
        self.assertEqual(
            _interop_dispatch_timing(items, 0, 'real', False),
            (0.0, 616.2, 1243.12))
        self.assertEqual(
            _interop_dispatch_timing(items, 100, 'real', True),
            (100.0, 716.2, 1343.12))

    def test_quad_return_stops_airborne_without_landing(self):
        from mock_fleet import MockFleet
        from profile_return import step_return
        message, formation = inputs('QUAV')
        formation['meta']['grid_bounds_m'] = [-1000, -1000, 1000, 1000]
        formation['meta']['grid_cell_m'] = 2
        scenario = parse_message(message, formation)
        nav = SimpleNamespace(air_motion_router=None, route_router=None)
        fleet = MockFleet(motion='real', nav=nav)
        fleet.home = {'air': (0, 0)}
        state = dict(
            pos=(200, 0), z=60, yaw=math.pi, active=False, dead=False,
            battery=1000,
            return_profile=dict(
                kind='QUAV', speed=20, move_cost=0, can_climb=True,
                enforce_profiles=True),
            _mission_budget=MissionBudget(1000, 10000, last_end=0),
            _motion_v=20)
        fleet.platforms = {'air': state}
        rows = []
        fleet.motion_recorder = (
            lambda pid, t, dt, phase, a, b, cmd:
            rows.append((t, dt, phase, a, b)))
        for now in range(1, 80):
            fleet.motion_offsets = {}
            step_return(fleet, 'air', state, now, set())
            if fleet.return_state.get('air', {}).get('status') != 'returning':
                break
        result = fleet.return_state['air']
        self.assertEqual(result['status'], 'recovered', result)
        self.assertEqual(result['stage'], 'air_hold')
        self.assertFalse(result['landed'])
        self.assertTrue(result['motion_stopped'])
        self.assertGreater(state['z'], 0)
        self.assertEqual(state['_motion_v'], 0)
        self.assertFalse(any(row[2] == 'landing' for row in rows))
        completed = next(
            event for event in fleet.behavior_events
            if event.get('kind') == 'return_completed'
            and event.get('pid') == 'air')
        self.assertFalse(completed['landed'])
        self.assertEqual(completed['recovery'], 'air_hold')

    def test_quad_task_and_return_charge_same_actual_budget(self):
        from interop.runtime import InteropPlanner, to_v2_dict, nav_from_scenario
        from run_demo_v2 import simulate
        message, formation = inputs()
        scenario = parse_message(message, formation)
        rows = []

        def record(pid, t, dt, phase, before, after, command):
            rows.append((pid, t, dt, phase, before, after))

        report, _ = simulate(
            to_v2_dict(scenario), 'normal', 800, behavior=True, avoid=True,
            planner=InteropPlanner(scenario),
            nav=nav_from_scenario(scenario), motion='real',
            before_tick=lambda core, fleet, now:
            setattr(fleet, 'motion_recorder', record))
        self.assertTrue(report['all_succeeded'], str(report.get('jobs')))
        self.assertTrue(report['return_complete'], str(report['returns']))
        budget = report['mission_budgets']['rover_41']
        self.assertAlmostEqual(
            budget['actual_path_m'],
            sum(math.dist(a[:3], b[:3]) for _, _, _, _, a, b in rows),
            places=5)
        self.assertGreater(budget['used_path_m'], 250)
        self.assertGreater(budget['used_time_s'], 60)
        self.assertLessEqual(budget['used_path_m'], 14400)
        self.assertFalse(any(row[3] == 'landing' for row in rows))
        self.assertEqual(min(row[1] for row in rows), 0.0)
        self.assertEqual(
            report['returns']['rover_41']['recovery_mode'], 'air_hold')

    def test_progress_only_mode_also_records_motion_and_budget(self):
        from interop.runtime import InteropPlanner, to_v2_dict, nav_from_scenario
        from run_demo_v2 import simulate
        message, formation = inputs()
        scenario = parse_message(message, formation)
        rows = []
        report, _ = simulate(
            to_v2_dict(scenario), 'normal', 800, behavior=False, avoid=True,
            planner=InteropPlanner(scenario),
            nav=nav_from_scenario(scenario), motion='real',
            before_tick=lambda core, fleet, now:
            setattr(fleet, 'motion_recorder', lambda *row: rows.append(row)))
        self.assertTrue(rows)
        budget = report['mission_budgets']['rover_41']
        self.assertAlmostEqual(
            budget['actual_path_m'],
            sum(math.dist(row[4][:3], row[5][:3]) for row in rows))
        self.assertLessEqual(budget['used_path_m'], 14400)

    def test_quad_climb_and_descent_use_distinct_profile_limits(self):
        from behavior_runtime import BehaviorRunner
        from behaviors import Behavior
        from interop.runtime import nav_from_scenario

        class Hover(Behavior):
            def step(self, poses, t, dt):
                return dict(
                    targets={'air': [0, 0]}, phase='hover', done=False)

        message, formation = inputs()
        scenario = parse_message(message, formation)
        nav = nav_from_scenario(scenario)
        behavior = Hover(
            dict(job_id='H', pos=[0, 0]), nav, ['air'],
            dict(air_altitude={'air': 30}))
        runner = BehaviorRunner(
            nav, behavior, {'air': (0, 0, 0)}, speeds={'air': 20},
            caps={'air': dict(kind='QUAV', can_climb=True, start_z=10)})
        rows = []
        record = lambda pid, t, dt, phase, a, b: rows.append((dt, a, b))
        for _ in range(8):
            runner.step(record)
        runner.agents['air'].altitude = 10
        for _ in range(11):
            runner.step(record)
        self.assertAlmostEqual(runner.agents['air'].z, 10)
        self.assertLessEqual(
            max((b[2] - a[2]) / dt for dt, a, b in rows), 6.000001)
        self.assertLessEqual(
            max((a[2] - b[2]) / dt for dt, a, b in rows), 17.4/3.6+1e-6)
        self.assertTrue(all(a[:2] == b[:2] for dt, a, b in rows))

    def test_execution_budget_rejects_next_motion_before_position_changes(self):
        from behavior_runtime import BehaviorRunner
        from behaviors import Behavior
        from interop.runtime import nav_from_scenario

        class Move(Behavior):
            def step(self, poses, t, dt):
                return dict(
                    targets={'g': [100, 0]}, phase='move', done=False)

        message, formation = inputs('UGV')
        scenario = parse_message(message, formation)
        nav = nav_from_scenario(scenario)
        runner = BehaviorRunner(
            nav, Move(dict(job_id='B', pos=[100, 0]), nav, ['g']),
            {'g': (0, 0, 0)}, speeds={'g': 10},
            caps={'g': dict(kind='UGV')})
        ledger = MissionBudget(100, 1, last_end=0)
        runner.transition_guard = (
            lambda pid, t, dt, a, b, commit=True:
            ledger.charge(runner.time + t + dt, a, b, commit))
        for _ in range(10):
            if runner.step():
                break
        self.assertTrue(runner.behavior.done)
        self.assertEqual(
            runner.behavior.result['termination'],
            'mission_path_budget_exceeded')
        self.assertLessEqual(ledger.used_path, 1)
        self.assertLessEqual(runner.agents['g'].x, 1)

    def test_yielding_quad_exceeds_range_without_committing_partial_tick(self):
        from behavior_runtime import BehaviorRunner
        from behaviors import Behavior
        from interop.runtime import nav_from_scenario
        from traffic_contract import TrafficConflict

        class Move(Behavior):
            def step(self, poses, t, dt):
                return dict(targets={'a': [120, 0], 'b': [120, 120]}, phase='move')

        message, formation = inputs('QUAV')
        nav = nav_from_scenario(parse_message(message, formation))
        starts = {'a': (0, 0, 0), 'b': (0, 120, 0)}
        behavior = Move(dict(job_id='PTL', pos=[120, 0]), nav, list(starts))
        runner = BehaviorRunner(nav, behavior, starts, speeds=dict(a=8, b=8),
            caps={pid: dict(kind='QUAV', can_climb=True, start_z=60) for pid in starts})
        budget = MissionBudget(60, .01, last_end=0, hover_rate_mps=1, airborne=True)
        commits = []

        def guard(pid, offset, dt, before, after, commit):
            if commit:
                commits.append(pid)
            elif pid == 'b':
                raise TrafficConflict('peer')

        def check(pid, offset, dt, before, after):
            if pid == 'b':
                self.assertEqual(before, after)
                budget.charge(offset + dt, before, after, commit=False)

        runner.transition_guard = guard
        runner.transition_budget_check = check
        with patch('traffic_contract.recover_traffic', return_value=False):
            self.assertTrue(runner.step())
        self.assertEqual(behavior.result['termination'], 'mission_path_budget_exceeded')
        self.assertEqual(behavior.result['pid'], 'b')
        self.assertFalse(commits)
        self.assertFalse(runner.samples)
        self.assertEqual({p: (a.x, a.y) for p, a in runner.agents.items()},
                         {p: pose[:2] for p, pose in starts.items()})

    def test_cooperative_hover_budget_can_be_checked_without_charging(self):
        budget = MissionBudget(60, 2, last_end=0, hover_rate_mps=1, airborne=True)
        budget.pause_until(1, commit=False)
        self.assertEqual((budget.used_path, budget.last_end), (0, 0))
        budget.pause_until(1)
        self.assertEqual((budget.used_path, budget.last_end), (1, 1))
        with self.assertRaisesRegex(ConstraintViolation, 'path_budget'):
            budget.pause_until(3, commit=False)
        self.assertIsNone(budget.exhausted)
        self.assertEqual((budget.used_path, budget.last_end), (1, 1))

    def test_participating_tanks_follow_without_overlapping_bodies(self):
        from behavior_runtime import BehaviorRunner
        from behaviors import Behavior
        from interop.runtime import nav_from_scenario

        class Follow(Behavior):
            def step(self, poses, t, dt):
                done = (
                    math.dist(poses['a'][:2], (100, 0)) < .05
                    and math.dist(poses['b'][:2], (80, 0)) < .05)
                self.done = done
                return dict(
                    targets={'a': [100, 0], 'b': [80, 0]},
                    phase='move', done=done)

        message, formation = inputs('TANK')
        nav = nav_from_scenario(parse_message(message, formation))
        behavior = Follow(dict(job_id='follow', pos=[100, 0]), nav, ['a', 'b'])
        runner = BehaviorRunner(
            nav, behavior, {'a': (0, 0, 0), 'b': (-50, 0, 0)},
            speeds={'a': 15, 'b': 15},
            caps={pid: dict(kind='TANK') for pid in ('a', 'b')})
        smallest = 50
        for _ in range(150):
            done = runner.step()
            smallest = min(
                smallest,
                math.dist(
                    (runner.agents['a'].x, runner.agents['a'].y),
                    (runner.agents['b'].x, runner.agents['b'].y)))
            if done:
                break
        self.assertTrue(
            behavior.done,
            [(pid, agent.x, agent.y, agent.ground_v)
             for pid, agent in runner.agents.items()])
        self.assertFalse(
            (getattr(behavior, 'result', None) or {}).get(
                'constraint_failure'),
            getattr(behavior, 'result', None))
        self.assertGreaterEqual(smallest, 2*math.hypot(9.7,3.7)/2 - 1e-7)

    def test_traffic_checks_crossing_sweeps_and_vertical_separation(self):
        from traffic_contract import Traffic, separated
        fleet = SimpleNamespace(platforms={
            'a': dict(
                pos=(-20, 0), z=0, yaw=0,
                return_profile=dict(
                    kind='TANK', speed=15, enforce_profiles=True)),
            'b': dict(
                pos=(0, -20), z=0, yaw=math.pi / 2,
                return_profile=dict(
                    kind='TANK', speed=15, enforce_profiles=True))})
        traffic = Traffic(fleet)
        traffic.check(
            'a', 'TANK', 0, 4, (-20, 0, 0, 0), (20, 0, 0, 0),
            exclude=('a',))
        traffic.commit('a', 0, 4, (-20, 0, 0, 0), (20, 0, 0, 0))
        with self.assertRaisesRegex(
                ConstraintViolation, 'traffic_clearance'):
            traffic.check(
                'b', 'TANK', 0, 4, (0, -20, 0, 0), (0, 20, 0, 0),
                exclude=('b',))
        self.assertFalse(separated(
            (0, 0, 60, 0), (20, 0, 60, 0), 'QUAV',
            (20, 0, 100, 0), (0, 0, 100, 0), 'QUAV'))
        self.assertFalse(separated(
            (0, 0, 60, 0), (20, 0, 60, 0), 'QUAV',
            (20, 0, 60, 0), (0, 0, 60, 0), 'QUAV'))

    def test_local_body_detour_changes_path_without_snapping_position(self):
        from traffic_contract import local_detour
        from interop.geometry import point_segment_distance
        message, formation = inputs('TANK')
        router = Router(parse_message(message, formation), [])
        agent = AgentState(
            'b', 0, 0, kind='TANK', speed=15,
            target=(-100, 100), path=[(0, 0), (-2, -2), (-100, 100)])
        agent.follow = SimpleNamespace(index=1, done=False)
        peer = AgentState('a', -13, -5, kind='TANK', speed=15)
        self.assertTrue(local_detour(agent, [peer], router))
        self.assertEqual((agent.x, agent.y), (0, 0))
        self.assertEqual(agent.path[-1], (-100, 100))
        for start, end in zip(agent.path, agent.path[1:]):
            self.assertGreaterEqual(
                point_segment_distance((-13, -5), start, end),
                2*math.hypot(9.7,3.7)/2 - 1e-7)

    def test_completed_ground_peer_does_not_hold_crossing_priority(self):
        from traffic_contract import safe_speed
        agent = AgentState(
            'rover_02', 0.0, 0.0, kind='UGV', speed=10.0,
            target=(100.0, 0.0))
        parked = AgentState(
            'rover_01', 30.0, 0.0, kind='UGV', speed=10.0,
            target=(30.0, 0.0), ground_v=0.0)
        self.assertEqual(safe_speed(agent, [parked], 10.0), 10.0)
        moving = AgentState(
            'rover_00', 5.0, 0.0, kind='UGV', speed=10.0,
            target=(200.0, 0.0), ground_v=0.0)
        self.assertLess(safe_speed(agent, [moving], 10.0), 10.0)
        parked.x = 2.0
        parked.target = (2.0, 0.0)
        self.assertEqual(safe_speed(agent, [parked], 10.0), 0.0)

    def test_crossing_patrol_starts_wait_instead_of_failing_the_job(self):
        from behavior_runtime import BehaviorRunner
        from behaviors import Behavior
        from interop.runtime import nav_from_scenario

        class Cross(Behavior):
            def step(self, poses, t, dt):
                done = all(
                    math.dist(poses[pid][:2], target) < 0.8
                    for pid, target in self.targets.items())
                self.done = done
                return dict(targets=self.targets, phase='cross', done=done)

        message, formation = inputs('UGV')
        nav = nav_from_scenario(parse_message(message, formation))
        starts = {
            'a': (-20, -20, 0), 'b': (-20, 20, 0),
            'c': (20, -20, 0), 'd': (20, 20, 0)}
        targets = {
            'a': (20, 20), 'b': (20, -20),
            'c': (-20, 20), 'd': (-20, -20)}
        behavior = Cross(
            dict(job_id='cross', pos=[0, 0]), nav, list(starts), dict())
        behavior.targets = targets
        runner = BehaviorRunner(
            nav, behavior, starts,
            speeds={pid: 10.0 for pid in starts},
            caps={pid: dict(kind='UGV') for pid in starts})
        minimum = 1e9
        with patch('traffic_contract.safe_speed', return_value=100):
            for _ in range(500):
                done = runner.step()
                minimum = min(
                    minimum,
                    *(math.dist(
                        (runner.agents[a].x, runner.agents[a].y),
                        (runner.agents[b].x, runner.agents[b].y))
                      for a in ('a', 'b', 'c', 'd')
                      for b in ('a', 'b', 'c', 'd') if a < b))
                if done:
                    break
        self.assertTrue(behavior.done)
        self.assertNotEqual(
            (getattr(behavior, 'result', None) or {}).get('termination'),
            'platform_traffic_clearance_blocked')
        self.assertGreaterEqual(minimum, math.hypot(2.5,2.1) - 1e-6)
        self.assertTrue(any(
            event.get('kind') == 'traffic_yield'
            for event in runner.events))


if __name__ == '__main__':
    unittest.main()
