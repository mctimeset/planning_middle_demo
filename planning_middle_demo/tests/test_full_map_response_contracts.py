"""Full-map corrections keep movement and sensing certificates intact."""
import math
import unittest

from behaviors import _ContainmentTarget
from external_events import contact_position, path_length
from interop.geometry import point_in_polygon
from interop.message import parse_message
from interop.routing import Router
from interop.templates import _patrol_sensor_radius
from tests.test_profile_contract import inputs


class FullMapResponseContracts(unittest.TestCase):
    def test_external_observer_intent_precedes_native_follow_and_support_is_marked(self):
        from behavior_runtime import BehaviorRunner
        from behaviors import Behavior
        from city_nav import NavMap
        class Waiting(Behavior):
            def step(self, poses, t, dt):
                return dict(targets={'A':[0,0],'C':[0,0]}, phase='waiting', done=False,
                            steering_targets={'C':[0,0]}, loiter_radius={'C':10},
                            planned_routes={'C':{'path':[[0,20],[0,0]]}})
        behavior = Waiting(dict(job_id='T1',pos=[0,0]),
            NavMap((-100,-100,100,100), []), ['A','C'])
        behavior.observer_followers = {'C':'A'}
        behavior._attack_approach_targets = {'A':[40,0]}
        behavior._external_observer_targets = {'C':[70,0]}
        runner = BehaviorRunner(behavior.nav, behavior, {'A':[0,0],'C':[0,20]},
            speeds={'A':4,'C':4})
        output, _, _ = runner._advance_behavior(0,1)
        self.assertEqual(output['targets']['C'], [70,0])
        behavior._external_observer_targets = {}
        output, _, _ = runner._advance_behavior(1,1)
        self.assertEqual(output['targets']['C'], [40,0])
        self.assertIn('C', output['pursuit_pids'])
        self.assertEqual(behavior._external_observer_targets['C'], [40,0])
        for key in ('steering_targets', 'loiter_radius', 'planned_routes'):
            self.assertNotIn('C', output.get(key, {}))

    def test_ground_station_reserves_turning_clearance_even_when_current_heading_fits(self):
        from types import SimpleNamespace
        from behavior_runtime import BehaviorRunner
        class Child:
            def point_free(self, point): return point == (3.0, 0.0)
            def nearest_free(self, point, **kwargs): return [3.0, 0.0]
        class Router:
            def profile_segment_free(self, *args): return True
            def profile_router(self, agent): return Child()
        runner=BehaviorRunner.__new__(BehaviorRunner)
        runner.enforce_profiles=True
        runner.nav=SimpleNamespace(route_router=Router())
        runner._last_snapped_targets={}
        runner.events=[]
        runner.time=0
        runner._job='T1'
        agent=SimpleNamespace(pid='A',kind='UGV',can_climb=False)
        self.assertEqual(runner._safe_motion_target(agent,[0,0]),[3,0])
        self.assertEqual(runner.events[0]['kind'],'target_clearance_snap')
        self.assertEqual(runner._safe_motion_target(agent,[3,0]),[3,0])

    def test_external_air_station_stays_inside_known_space_outside_task_area(self):
        from behavior_runtime import BehaviorRunner
        from behaviors import Behavior
        from city_nav import NavMap
        behavior = Behavior(dict(job_id='T1',pos=[0,0]),
            NavMap((-100,-100,100,100), []), ['A'],
            dict(area=[[-10,-10],[10,-10],[10,10],[-10,10]],
                 enforce_platform_profiles=True))
        runner = BehaviorRunner(behavior.nav, behavior, {'A':[0,0]}, speeds={'A':4},
            caps={'A':dict(kind='QUAV',can_climb=True,start_z=60)})
        behavior._external_observer_targets = {'A':[-300,0]}
        station = runner.quad_slots.allocate({'A':[-300,0]})['A']
        self.assertTrue(runner.quad_slots.clear(runner.agents['A'], station))
        self.assertGreater(station[0], -100)
        self.assertLess(station[0], -10)
        agent = runner.agents['A']
        agent.x, agent.y = station
        behavior._external_observer_targets = {}
        returning = runner.quad_slots.allocate({'A':station})['A']
        self.assertTrue(runner.quad_slots.clear(agent, returning))
        agent.x, agent.y = 0, 0
        runner.quad_slots.allocate({'A':station})
        self.assertTrue(agent._external_response_active)
        runner.quad_slots.allocate({'A':[0,0]})
        self.assertFalse(agent._external_response_active)
        self.assertFalse(runner.quad_slots.clear(agent, station))

    def test_exact_turn_certificate_rejects_a_pose_that_only_fits_one_heading(self):
        message,formation=inputs('UGV')
        formation['constraints']=[dict(type='no_go',applies_to='ground',
            area={'polygon':[[-.1,1.1],[.1,1.1],[.1,1.4],[-.1,1.4]]})]
        scene=parse_message(message,formation)
        router=Router(scene,[])
        platform=scene.platforms[0]
        self.assertTrue(router.profile_segment_free((0,0),(0,0),platform))
        self.assertFalse(router.profile_turn_free((0,0),platform))
        self.assertTrue(router.profile_turn_free((20,0),platform))

    def test_station_projection_uses_real_router_and_certifies_turn(self):
        from types import SimpleNamespace
        from behavior_runtime import BehaviorRunner
        message,formation=inputs('UGV')
        formation['constraints']=[dict(type='no_go',applies_to='ground',
            area={'polygon':[[-.1,1.1],[.1,1.1],[.1,1.4],[-.1,1.4]]})]
        scene=parse_message(message,formation)
        router=Router(scene,[])
        runner=BehaviorRunner.__new__(BehaviorRunner)
        runner.enforce_profiles=True
        runner.nav=SimpleNamespace(route_router=router)
        runner._last_snapped_targets={}
        runner.events=[]
        runner.time=0
        runner._job='T1'
        agent=SimpleNamespace(pid='A',kind='UGV',can_climb=False)
        station=runner._safe_motion_target(agent,[0,0])
        self.assertNotEqual(station,[0,0])
        self.assertTrue(router.profile_turn_free(station,agent))
        self.assertEqual(runner.events[0]['kind'],'target_clearance_snap')

    def test_profile_clear_pose_connects_to_inflated_grid_without_clipping(self):
        message, formation = inputs('TANK')
        formation['meta'].update(ground_turn_clearance=True, grid_bounds_m=[-60,-60,60,60])
        formation['constraints'] = [dict(type='no_go', applies_to='ground',
            area={'polygon': [[0,0],[10,0],[10,10],[0,10]]})]
        scene = parse_message(message, formation)
        router = Router(scene, [])
        platform = scene.platforms[0]
        start, goal = (-4.9,5), (20,5)
        self.assertTrue(router.profile_segment_free(start, start, platform))
        child = router.profile_router(platform)
        raw = child.route(start, goal, platform=platform)
        self.assertFalse(all(router.profile_segment_free(a,b,platform)
                             for a,b in zip(raw.path,raw.path[1:])))
        certified = router.route(start, goal, platform=platform)
        self.assertEqual(certified.path[0], start)
        self.assertEqual(certified.path[-1], goal)
        self.assertTrue(all(router.profile_segment_free(a,b,platform)
                            for a,b in zip(certified.path,certified.path[1:])))

    def test_contacts_follow_path_distance_instead_of_cutting_the_corner(self):
        spec = dict(target_id='EXT-1', target_type='UGV', start=[0,0], goal=[10,10],
                    speed_mps=1, path=[[0,0],[10,0],[10,10]], external_generated=True)
        self.assertEqual(path_length(spec), 20)
        self.assertEqual(contact_position(spec, 5), [5,0])
        self.assertEqual(contact_position(spec, 15), [10,5])
        self.assertEqual(contact_position(spec, 25), [10,10])
        target = _ContainmentTarget(spec, [0,0])
        target.move(5)
        self.assertEqual(target.pos, [5,0])
        target.move(10)
        self.assertEqual(target.pos, [10,5])

    def test_patrol_layout_respects_effective_class_override(self):
        from types import SimpleNamespace
        task = SimpleNamespace(params=dict(sensor_radius_m={'ground':16,'air':23},
            sensor_radius_mode='override', sensor_radius_by_class_m={'UGV':120,'QUAV':260},
            platform_mix={'classes':['UGV','QUAV']}))
        self.assertEqual(_patrol_sensor_radius(task), 120)
        task.params.pop('sensor_radius_mode')
        self.assertEqual(_patrol_sensor_radius(task), 16)

    def test_external_response_is_not_held_by_patrol_spacing_speed(self):
        from behavior_runtime import BehaviorRunner
        from behaviors import Behavior
        from city_nav import NavMap
        class Waiting(Behavior):
            def step(self, poses, t, dt):
                return dict(targets={'A':[0,0]}, phase='waiting', done=False,
                            speed_scale={'A':0})
        nav = NavMap((-100,-100,100,100), [])
        behavior = Waiting(dict(job_id='T1',pos=[0,0]), nav, ['A'])
        behavior._attack_approach_targets = {'A':[40,0]}
        runner = BehaviorRunner(nav, behavior, {'A':[0,0]}, speeds={'A':4})
        output, _, _ = runner._advance_behavior(0,1)
        self.assertEqual(output['targets']['A'], [40,0])
        self.assertEqual(runner._speed_scale['A'], 1)

    def test_guided_ingress_keeps_far_start_and_ends_at_covered_goal(self):
        from behaviors import Behavior
        from city_nav import NavMap
        polygon = [[-60,-60],[60,-60],[60,60],[-60,60]]
        bounds = [-180,-180,180,180]
        cfg = dict(enabled=True, seed=3, count=1, speed_mps=4,
                   standoff_m=30, penetration_m=20, target_type='UGV')
        goal = (-20, 15)
        from external_events import ingress_path_to_goal
        path = ingress_path_to_goal(
            cfg, angle=0.7, center=[0,0], polygon=polygon,
            region_radius_m=0, bounds=bounds, goal=goal,
            path_planner=lambda start, end, kind: [[start[0], start[1]],
                                                   [10, 5],
                                                   [end[0], end[1]]])
        self.assertIsNotNone(path)
        self.assertFalse(point_in_polygon(path['start'], polygon))
        self.assertTrue(point_in_polygon(path['goal'], polygon))
        self.assertEqual(path['goal'], list(goal))
        self.assertEqual(path['path'][-1], list(goal))
        self.assertGreater(path_length(dict(start=path['start'], goal=goal,
                                            path=path['path'])), 60)

        nav = NavMap((-200,-200,200,200), [])
        behavior = Behavior(
            dict(job_id='T1', pos=[0,0]), nav, ['A'],
            dict(area=polygon, sensor_radius_mode='override',
                 sensor_radius_by_class_m={'UGV':120},
                 random_external_events=cfg,
                 external_ingress_geometry=dict(
                     center=[0,0], polygon=polygon, region_radius_m=0,
                     bounds=bounds)))
        behavior.kind = 'patrol'
        behavior.current_altitudes = {'A':0}
        behavior.platform_caps = {'A':dict(kind='UGV')}
        behavior.ground_routes = {'A':[(-50,-50),(50,-50),(50,50),(-50,50)]}
        covered_goal = behavior._patrol_ingress_goal(0)
        self.assertIsNotNone(covered_goal)
        self.assertTrue(point_in_polygon(covered_goal, polygon))
        self.assertLessEqual(min(
            math.dist(covered_goal, point)
            for point in behavior.ground_routes['A']), 90)
        path = behavior._certified_external_ingress('EXT-T1-01', covered_goal)
        self.assertIsNotNone(path)
        self.assertFalse(point_in_polygon(path['start'], polygon))
        self.assertEqual(path['goal'], list(covered_goal))

    def test_containment_ingress_keeps_original_direction_and_goal(self):
        from behaviors import Behavior, ContainmentBehavior
        from city_nav import NavMap
        from external_events import contact_position

        class StraightRouter:
            class Route:
                def __init__(self, path):
                    self.path = path

            def profile_segment_free(self, start, end, kind):
                return True

            def route(self, start, end, platform=None):
                return self.Route([[float(start[0]), float(start[1])],
                                   [float(end[0]), float(end[1])]])

        polygon = [[-100.0, -100.0], [100.0, -100.0],
                   [100.0, 100.0], [-100.0, 100.0]]
        nav = NavMap((-500, -500, 500, 500), [])
        nav.route_router = StraightRouter()
        cfg = dict(enabled=True, seed=5, count=1, speed_mps=4.0,
                   standoff_m=150.0, penetration_m=40.0, target_type='UGV')
        params = dict(
            external_ingress_geometry=dict(
                center=[0.0, 0.0], polygon=polygon, region_radius_m=0.0,
                bounds=[-500.0, -500.0, 500.0, 500.0]),
            random_external_events=cfg,
            sensor_radius_mode='override',
            sensor_radius_by_class_m={'UGV': 120.0},
)
        behavior = Behavior(dict(job_id='T1', pos=[0.0, 0.0]), nav,
                            ['A', 'B'], params)
        behavior.posts = {'A': [0.0, -86.0], 'B': [0.0, 86.0]}
        behavior.roles = {'A': 'boundary:1/2', 'B': 'boundary:2/2'}
        behavior.lost_pids = set()
        behavior.platform_caps = {'A': dict(kind='UGV'),
                                  'B': dict(kind='UGV')}
        behavior.center = [0.0, 0.0]
        behavior.polygon = polygon
        target = _ContainmentTarget(dict(
            target_id='EXT-T1-01', target_type='UGV',
            start=[0.0, -260.0], goal=[0.0, 0.0], speed_mps=4.0,
            external_generated=True), [0.0, 0.0])
        original_start = list(target.start)
        original_goal = list(target.goal)
        self.assertTrue(ContainmentBehavior._prepare_containment_external_ingress(
            behavior, target, 0, {}))
        self.assertEqual(target.start, original_start)
        self.assertEqual(target.goal, original_goal)
        self.assertEqual(target.path_spec['path'], [original_start, original_goal])
        self.assertEqual(behavior._containment_ingress_diagnostics['reason'],
                         'original_direction_preserved')


if __name__ == '__main__':
    unittest.main()
