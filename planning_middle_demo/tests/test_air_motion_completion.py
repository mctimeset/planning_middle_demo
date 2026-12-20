import math
import unittest
from copy import deepcopy

from interop.air_path import round_air_path
from interop.demo_defaults import (fit_demo_area_defaults,
                                   recon_completion_inputs)
from motion import AirLoiter
from tests import test_distant_execution


class FlightPathTests(unittest.TestCase):
    def test_area_policy_resizes_both_directions_and_unifies_editor(self):
        import workbench_server as server
        from interop.demo_defaults import AREA_DEFAULT_SPANS_M
        from workbench_task_editor import editor_task_types
        bounds = [-1881, -2407, 1881, 2407]
        width = lambda poly: max(p[0] for p in poly)-min(p[0] for p in poly)
        for preset, kind, key in [('interop_recon','T-RCN','area'),
                                  ('interop_containment','T-SEC','defense_area'),
                                  ('interop_patrol','T-PTL','patrol_area')]:
            message, _ = server.interop_inputs_for(preset)
            full = fit_demo_area_defaults(message, bounds)
            small = fit_demo_area_defaults(full, [-250,-250,250,250])
            self.assertLessEqual(width(small['tasks'][0]['target'][key]), AREA_DEFAULT_SPANS_M[kind])
            self.assertEqual(full, fit_demo_area_defaults(small, bounds))
            spec = editor_task_types()[kind]
            self.assertEqual(width(spec['demo']['target'][key]), AREA_DEFAULT_SPANS_M[kind])
            self.assertEqual(width(spec['target'][key]), AREA_DEFAULT_SPANS_M[kind])

    def test_compact_patrol_keeps_all_sixteen_clear_map_assignments(self):
        import workbench_server as server
        from interop.message import parse_message
        from interop.scheduler import Planner
        m,f = server.interop_inputs_for('interop_patrol')
        m = fit_demo_area_defaults(m, [-1881,-2407,1881,2407])
        f['constraints'] = []
        f['meta'].update(grid_bounds_m=[-1500,-1500,1500,1500],grid_cell_m=4)
        plan = Planner(parse_message(m,f)).plan()
        self.assertEqual(len(plan.assignments),16,plan.unassigned)
        self.assertFalse(plan.unassigned)

    def test_circle_fillet_has_requested_radius_and_tangent_endpoints(self):
        path = round_air_path([(0, 0), (300, 0), (300, 300)], 100, lambda a,b: True)
        self.assertAlmostEqual(path[1][0], 200)
        self.assertAlmostEqual(path[1][1], 0)
        self.assertAlmostEqual(path[-2][0], 300)
        self.assertAlmostEqual(path[-2][1], 100)
        for point in path[1:-1]:
            self.assertAlmostEqual(math.dist(point, (200, 100)), 100)

    def test_tight_corner_or_obstacle_is_rejected_without_shrinking_radius(self):
        for path, clear in [([(0,0),(10,0),(10,10)], lambda a,b: True),
                            ([(0,0),(300,0),(300,300)], lambda a,b: False)]:
            with self.assertRaisesRegex(ValueError, 'air_turn_infeasible'):
                round_air_path(path, 100, clear)

    def test_loiter_rejects_subminimum_fixed_wing_speed(self):
        with self.assertRaisesRegex(ValueError, 'air_loiter_infeasible'):
            AirLoiter([0,0], 60, radius=8, min_speed=45)
        orbit = AirLoiter([0,0], 45, radius=200, min_speed=45)
        self.assertEqual(orbit.radius, 200)

    def test_new_defaults_preserve_source_and_allow_ground_travel(self):
        import workbench_server as server
        message = server.read_json(server.SCENARIO_DIR/'crossroad_recon.message.json')
        formation = server.read_json(server.SCENARIO_DIR/'crossroad_recon.formation.json')
        before = deepcopy((message, formation))
        changed, units = recon_completion_inputs(message, formation)
        self.assertEqual(before, (message, formation))
        self.assertEqual(changed['tasks'][0]['window']['end_s'], 1800)
        self.assertTrue(all(u['altitude_m'] >= 300 for u in units['formation']['units']
                            if u['platform_class'] == 'PLANE'))
        self.assertEqual(server.validate_config(dict(scenario='interop_recon'))['max_ticks'], 2400)
        self.assertEqual(server.validate_config(dict(scenario='interop_recon', max_ticks=700))['max_ticks'], 700)

    def test_new_roster_replaces_wings_without_growing_or_breaking_identity(self):
        import workbench_server as server
        from interop.message import parse_message
        from interop.demo_defaults import platform_contract_inputs
        for key in ('interop_recon','interop_patrol','interop_containment','interop_hold','interop_asl'):
            m,f=server.interop_inputs_for(key)
            scenario=parse_message(deepcopy(m),deepcopy(f))
            self.assertEqual(len(scenario.platforms),50)
            self.assertEqual(sum(p.platform_class=='QUAV' for p in scenario.platforms),10)
            self.assertFalse(any(p.platform_class=='WING' for p in scenario.platforms))
            self.assertEqual(len({p.robot_id for p in scenario.platforms}),50)
            self.assertEqual((m,f),platform_contract_inputs(m,f))
            self.assertTrue(all(p.speed_mps==20 and p.endurance_s==1800 for p in scenario.platforms if p.platform_class=='QUAV'))
            self.assertTrue(all(p.motion_spec['mission_path_budget_m']==14400 for p in scenario.platforms if p.platform_class=='QUAV'))

    def test_every_new_patrol_requires_four_of_each_platform_class(self):
        import workbench_server as server
        from interop.message import parse_message
        from interop.scheduler import Planner

        from workbench_browser import configuration
        config = configuration(server, 'interop_patrol',
                               map_id='overture_full')
        message, formation = config['message'], config['formation']
        task = message['tasks'][0]
        self.assertEqual(task['min_units'], 16)
        self.assertEqual(task['max_units'], 16)
        self.assertEqual(task['params']['platform_mix'], {
            'mode': 'quota',
            'classes': ['UGV', 'TANK', 'PLANE', 'QUAV'],
            'min_each': 4,
        })

        scenario = parse_message(message, formation)
        plan = Planner(scenario, objective='timeliness').plan()
        kinds = [
            scenario.platform_map[item.unit_id].platform_class
            for item in plan.assignments
            if item.parent_task_id == 'T1'
        ]
        self.assertEqual(len(kinds), 16)
        self.assertEqual({kind: kinds.count(kind) for kind in set(kinds)}, {
            'UGV': 4,
            'TANK': 4,
            'PLANE': 4,
            'QUAV': 4,
        })

    def test_recon_area_requires_movement_and_preserves_custom_geometry(self):
        import workbench_server as server
        from interop.demo_defaults import (
            _configured_span, default_span_m, fit_recon_area_defaults)
        m,_=server.interop_inputs_for('interop_recon')
        original=deepcopy(m)
        expanded=fit_recon_area_defaults(m,[-2000,-2500,2000,2500])
        self.assertEqual(m,original)
        task=expanded['tasks'][0];poly=task['target']['area']
        width=max(p[0] for p in poly)-min(p[0] for p in poly)
        self.assertAlmostEqual(width, default_span_m('T-RCN'))
        self.assertGreater(width,2*task['params']['sensor_radius_m']['air'])
        self.assertGreater(task['params']['tracking_target']['goal'][0],max(p[0] for p in poly))
        self.assertEqual(expanded,fit_recon_area_defaults(expanded,[-2000,-2500,2000,2500]))
        custom=deepcopy(m);custom['tasks'][0]['target']['area'][0][0]-=1
        self.assertEqual(custom,fit_recon_area_defaults(custom,[-2000,-2500,2000,2500]))
        local=fit_recon_area_defaults(m,[-250,-250,250,250])
        p=local['tasks'][0]['target']['area']
        self.assertAlmostEqual(
            max(q[0] for q in p)-min(q[0] for q in p),
            _configured_span(task, [-250, -250, 250, 250]))

    def test_area_defaults_cover_patrol_and_containment_without_rescaling_custom_edits(self):
        import workbench_server as server
        from interop.demo_defaults import AREA_DEFAULT_SPANS_M
        bounds = [-1881.077, -2407.743, 1881.077, 2407.743]
        expected = {'interop_patrol': AREA_DEFAULT_SPANS_M['T-PTL'],
                    'interop_containment': AREA_DEFAULT_SPANS_M['T-SEC']}
        keys = {'interop_patrol': 'patrol_area',
                'interop_containment': 'defense_area'}
        for preset, width in expected.items():
            message, _ = server.interop_inputs_for(preset)
            fitted = fit_demo_area_defaults(message, bounds)
            polygon = fitted['tasks'][0]['target'][keys[preset]]
            actual = max(point[0] for point in polygon) - min(
                point[0] for point in polygon)
            self.assertAlmostEqual(actual, width, delta=1.0)
            if preset == 'interop_patrol':
                self.assertEqual(fitted['tasks'][0]['params']['cycles'], 1)
                from interop.platform_profiles import motion_spec_for
                self.assertAlmostEqual(
                    fitted['tasks'][0]['params']['air_patrol_speed_mps'],
                    float(motion_spec_for('UGV')['max_speed_mps']), places=6)
                task = fitted['tasks'][0]
                patrol_polygon = task['target']['patrol_area']
                target = task['params']['observation_target']
                left = min(point[0] for point in patrol_polygon)
                right = max(point[0] for point in patrol_polygon)
                top = max(point[1] for point in patrol_polygon)
                self.assertLess(target['start'][0], left)
                self.assertGreater(target['goal'][0], right)
                self.assertEqual(target['start'][1], top)
                self.assertEqual(target['goal'][1], top)
            self.assertEqual(
                fitted, fit_demo_area_defaults(fitted, bounds))
            custom = deepcopy(message)
            custom['tasks'][0]['target'][keys[preset]][0][0] -= 1
            self.assertEqual(
                custom, fit_demo_area_defaults(custom, bounds))

        message, _ = server.interop_inputs_for('interop_patrol')
        custom = deepcopy(message)
        custom['tasks'][0]['params']['cycles'] = 3
        custom['tasks'][0]['params']['air_patrol_speed_mps'] = 5
        fitted = fit_demo_area_defaults(custom, bounds)
        self.assertEqual(fitted['tasks'][0]['params']['cycles'], 3)
        self.assertEqual(
            fitted['tasks'][0]['params']['air_patrol_speed_mps'], 5)
        custom = deepcopy(message)
        custom['tasks'][0]['params']['observation_target']['goal'][0] += 5
        fitted = fit_demo_area_defaults(custom, bounds)
        fitted_target = fitted['tasks'][0]['params']['observation_target']
        fitted_polygon = fitted['tasks'][0]['target']['patrol_area']
        self.assertNotEqual(
            fitted_target['goal'][1],
            max(point[1] for point in fitted_polygon),
        )

    def test_patrol_defaults_require_four_of_each_platform_class(self):
        from collections import Counter
        import workbench_server as server
        from interop.message import parse_message
        from interop.templates import decompose
        message, formation = server.interop_inputs_for('interop_patrol')
        slots = decompose(parse_message(message, formation))
        self.assertEqual(len(slots), 16)
        self.assertEqual(Counter(slot.pinned_class for slot in slots),
                         {'UGV': 4, 'TANK': 4, 'PLANE': 4, 'QUAV': 4})
        self.assertEqual(len({tuple(slot.target['point']) for slot in slots}), 16)
        self.assertEqual([slot.pinned_class for slot in slots[:4]],
                         ['UGV', 'TANK', 'PLANE', 'QUAV'])
        self.assertEqual(
            message['tasks'][0]['params']['platform_mix'],
            {'mode': 'quota',
             'classes': ['UGV', 'TANK', 'PLANE', 'QUAV'],
             'min_each': 4})
        self.assertEqual(message['tasks'][0]['window']['end_s'], 3600)
        self.assertEqual(server.validate_config(
            dict(scenario='interop_patrol', map_id='overture_full'))['max_ticks'],
            5400)

    def test_map_scale_patrol_motion_is_feasible_for_four_quad_seats(self):
        import workbench_server as server
        from interop.message import parse_message
        from interop.scheduler import Planner
        bounds = [-1881.077, -2407.743, 1881.077, 2407.743]
        message, formation = server.interop_inputs_for('interop_patrol')
        message = fit_demo_area_defaults(message, bounds)
        scenario = parse_message(message, formation)
        planner = Planner(scenario)
        quad_slots = [slot for slot in planner.subtasks
                      if slot.pinned_class == 'QUAV']
        self.assertEqual(len(quad_slots), 4)
        quads = [unit_id for unit_id, platform in scenario.platform_map.items()
                 if platform.platform_class == 'QUAV']
        self.assertEqual(len(quads), 10)
        for slot in quad_slots:
            candidates = []
            for unit_id in quads:
                candidate, reject = planner._evaluate_platform(
                    slot, scenario.platform_map[unit_id], 0)
                if candidate is not None:
                    candidates.append(unit_id)
            self.assertTrue(candidates, slot.subtask_id)

    def test_air_watch_roles_require_an_air_platform(self):
        import workbench_server as server
        from interop.gate import gate_platform
        from interop.message import parse_message
        from interop.templates import decompose
        for preset in ('interop_containment', 'interop_hold'):
            message, formation = server.interop_inputs_for(preset)
            scenario = parse_message(message, formation)
            slots = decompose(scenario)
            air = [slot for slot in slots if slot.role.startswith('air:')]
            self.assertTrue(air)
            self.assertTrue(all(slot.required_domain == 'air' for slot in air))
            ground = next(platform for platform in scenario.platforms
                          if not platform.is_air)
            ok, reason, _ = gate_platform(ground, air[0], scenario)
            self.assertFalse(ok)
            self.assertEqual(reason, 'PINNED')

    def test_large_recon_advances_quad_and_fixed_wing_stations_to_uncovered_corners(self):
        from behaviors import AreaReconBehavior
        from city_nav import NavMap
        nav=NavMap(bounds=(-1000,-1000,1000,1000),obstacles=[],resolution=10)
        for kind,radius in [('QUAV',0),('PLANE',200)]:
            b=AreaReconBehavior(dict(job_id='large',pos=[0,0]),nav,['air'],
                dict(area=[[-450,-450],[450,-450],[450,450],[-450,450]],
                     search_starts={'air':[-300,-300]},cell=20,
                     sensor_radius_m={'ground':7,'air':300},enforce_flight_envelope=True,
                     air_search_orbit_radius_m=200))
            b.set_platform_caps({'air':dict(kind=kind,can_climb=True)})
            self.assertEqual(b.air_search_orbit_radii['air'],radius)
            b.unknown={(430.,430.)};b.cells=list(b.unknown);b.sector={(430.,430.):'air'}
            centre,r=b._air_search_station('air',(0,0,0))
            self.assertGreater(centre[0],200)
            self.assertLessEqual(math.dist(centre,(430,430)),300+r)

    def test_large_target_route_gets_remaining_travel_time_without_fixed_90s_cap(self):
        from behaviors import AreaReconBehavior
        from city_nav import NavMap
        nav=NavMap(bounds=(-1000,-1000,1000,1000),obstacles=[],resolution=10)
        b=AreaReconBehavior(dict(job_id='long-track',pos=[0,0]),nav,['air'],
            dict(area=[[-450,-450],[450,-450],[450,450],[-450,450]],cell=20,search_limit_s=600,
                 search_starts={'air':[0,0]},sensor_radius_m={'ground':7,'air':300},
                 tracking_target=dict(target_id='target',start=[0,0],goal=[490,0],
                     speed_mps=3,move_after_s=6,track_outside_s=25)))
        b.set_platform_caps({'air':dict(kind='QUAV',can_climb=True)})
        b.detected_at=0;b.explored.update(b.unknown);b.unknown.clear()
        b.step({'air':(0,0,0)},10,.1)
        self.assertGreater(b.tracking_deadline_at,190)
        self.assertFalse(b.done)

    def test_shared_success_waits_for_late_member_without_tracking_timeout(self):
        behavior = test_distant_execution.DistantReconExecutionTests().make_behavior(hard_limit=300)
        behavior.params['wait_for_all_arrivals'] = True
        poses = dict(air=(-18,-18,0), late=(-1200,0,0))
        behavior.step(poses, 1, .1)
        behavior.explored.update(behavior.unknown)
        behavior.unknown.clear()
        self.assertFalse(behavior.step(poses, 100, .1)['done'])
        self.assertLess(behavior.progress_frac(), 1)
        poses['late'] = (18,18,0)
        self.assertTrue(behavior.step(poses, 101, .1)['done'])
        self.assertTrue(behavior.result['all_members_arrived'])

    def test_strict_input_rejects_edited_low_flight_and_polyline_has_no_snap_speedup(self):
        import workbench_server as server
        from interop.message import parse_message
        from interop.errors import WireError
        message, formation = server.interop_inputs_for('interop_recon')
        air = next(u for u in formation['formation']['units'] if u['platform_class']=='PLANE')
        air['altitude_m'] = 10
        with self.assertRaisesRegex(WireError, '巡航范围'):
            parse_message(message, formation)
        from behavior_runtime import BehaviorRunner, AgentState
        from behaviors import Behavior
        from city_nav import NavMap
        nav = NavMap((-10,-10,20,20), [])
        behavior = Behavior(dict(job_id='move',pos=[1,0]), nav, ['ground'])
        runner = BehaviorRunner(nav, behavior, {'ground':[0,0,0]}, speeds={'ground':3})
        agent = runner.agents['ground']
        agent.path = [[0,0],[.5,0],[1,0]]
        runner._advance_polyline(agent)
        self.assertLessEqual(math.dist((0,0),(agent.x,agent.y)), .3+1e-9)

    def test_expanded_orbit_is_reused_and_impossible_orbit_fails_explicitly(self):
        from behavior_runtime import BehaviorRunner
        from behaviors import Behavior
        from city_nav import NavMap
        from unittest.mock import patch
        class Hold(Behavior):
            def step(self, poses, t, dt):
                return dict(targets={'air':[0,0]}, loiter_radius={'air':3}, done=False, phase='等待')
        nav = NavMap((-1000,-1000,1000,1000), [])
        behavior = Hold(dict(job_id='air',pos=[0,0]),nav,['air'],
                        dict(enforce_flight_envelope=True))
        runner = BehaviorRunner(nav,behavior,{'air':[200,0,math.pi/2]},
            speeds={'air':60},caps={'air':dict(can_climb=True,kind='PLANE',start_z=300)})
        runner.step()
        orbit = runner.agents['air'].loiter
        self.assertGreater(orbit.radius,100)
        runner.step()
        self.assertIs(runner.agents['air'].loiter, orbit)
        with patch.object(runner, '_air_point_clear', return_value=False):
            runner._set_air_loiter(runner.agents['air'],[20,20],3)
        self.assertTrue(behavior.done)
        self.assertEqual(behavior.result['termination'],'air_orbit_infeasible')

    def test_cooperative_fixed_wing_hold_starts_tangent_to_a_clear_circle(self):
        from behavior_runtime import BehaviorRunner
        from behaviors import Behavior
        from city_nav import NavMap
        from unittest.mock import patch
        nav = NavMap((-500, -500, 500, 500), [])
        behavior = Behavior(dict(job_id='hold', pos=[300, 0]), nav, ['air'],
                            dict(enforce_flight_envelope=True))
        runner = BehaviorRunner(nav, behavior, {'air': [300, 0, math.pi/4]},
            speeds={'air': 60}, caps={'air': dict(
                can_climb=True, kind='PLANE', start_z=300)})
        agent = runner.agents['air']
        clear = lambda _, p: abs(p[0]) < 473 and abs(p[1]) < 473
        with patch.object(runner, '_air_point_clear', side_effect=clear):
            runner._set_air_loiter(agent, [300, 0], 0)
        orbit = agent.loiter
        self.assertIsNotNone(orbit)
        dx, dy = orbit.center[0]-agent.x, orbit.center[1]-agent.y
        self.assertAlmostEqual(math.hypot(dx, dy), orbit.radius)
        self.assertAlmostEqual(dx*math.cos(agent.yaw)+dy*math.sin(agent.yaw), 0)

    def test_fixed_wing_station_capture_uses_kinematic_turn_radius(self):
        from behavior_runtime import BehaviorRunner
        from behaviors import Behavior
        from city_nav import NavMap
        from vehicle_kinematics import limits_for

        class Hold(Behavior):
            def step(self, poses, t, dt):
                return dict(
                    targets={'air': [0.0, 0.0]},
                    loiter_radius={'air': 8.0},
                    done=False,
                    phase='撤离',
                )

        limits = limits_for('PLANE', 60.0)
        start_x = limits.min_turn_radius + 8.0
        nav = NavMap((-1000, -1000, 1000, 1000), [])
        behavior = Hold(
            dict(job_id='withdraw', pos=[0.0, 0.0]), nav, ['air'],
            dict(enforce_flight_envelope=True))
        runner = BehaviorRunner(
            nav, behavior, {'air': [start_x, 0.0, math.pi]},
            speeds={'air': 60.0},
            caps={'air': dict(
                can_climb=True, kind='PLANE', start_z=300.0)},
        )
        runner.step()
        self.assertIsNotNone(
            runner.agents['air'].loiter,
            'fixed-wing must arm its orbit before a 12 m point capture',
        )


if __name__ == '__main__':
    unittest.main()
