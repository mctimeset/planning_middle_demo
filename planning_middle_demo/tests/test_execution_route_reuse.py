"""Moving goals and ordinary pivots must not rescan an unchanged map."""
import math
import unittest
from unittest.mock import patch

from behaviors import Behavior
from behavior_runtime import BehaviorRunner
from interop.message import parse_message
from interop.runtime import nav_from_scenario
from interop.routing import Router
from tests.test_strict_roads import inputs, rectangle


class ExecutionRouteReuseTests(unittest.TestCase):
    def runner(self, wall=False):
        message, formation = inputs('free')
        formation['meta'].update(grid_bounds_m=[-200,-200,200,200], map_scene_bounds=[-200,-200,200,200])
        if wall:
            formation['constraints'] = [dict(type='no_go', applies_to='all',
                area=dict(polygon=rectangle(-5,-40,5,40)))]
        scene = parse_message(message, formation)
        nav = nav_from_scenario(scene)
        behavior = Behavior(dict(job_id='move', pos=[80,0]), nav, ['ground'],
                            dict(enforce_platform_profiles=True))
        runner = BehaviorRunner(nav, behavior, {'ground':(-80,0,0)},
            speeds={'ground':3}, caps={'ground':dict(kind='UGV')})
        return runner, runner.agents['ground'], scene

    def test_moving_endpoint_reuses_validated_prefix_without_growing_path(self):
        runner, agent, _ = self.runner(wall=True)
        with patch.object(runner, '_plan_leg', wraps=runner._plan_leg) as solve:
            runner._set_target(agent, [80,0], now=0)
            initial = len(agent.path)
            for tick in range(1,101):
                runner._set_target(agent, [80,tick*.5], now=tick)
                self.assertEqual(agent.target, [80,tick*.5])
                self.assertLessEqual(len(agent.path), initial)
                self.assertEqual(agent.path[-1], agent.target)
            self.assertEqual(solve.call_count, 1)
        self.assertEqual(agent.path_meta['mode'], 'validated_route_reuse')
        for a,b in zip(agent.path, agent.path[1:]):
            self.assertTrue(runner.nav.route_router.profile_segment_free(a,b,agent))

    def test_unsafe_endpoint_and_replaced_router_require_full_validation(self):
        runner, agent, scene = self.runner(wall=True)
        runner._set_target(agent, [15,0], now=0)
        with patch.object(runner, '_plan_leg', wraps=runner._plan_leg) as solve:
            runner._set_target(agent, [-1,0], now=1)
            self.assertEqual(solve.call_count, 1)
            # The runtime first projects an impossible point out of the
            # platform envelope, then certifies the replacement route.
            self.assertTrue(any(e['kind']=='target_clearance_snap'
                                for e in runner.events))
            self.assertTrue(runner.nav.route_router.profile_segment_free(
                agent.path[0], agent.path[1], agent))
        runner._set_target(agent, [80,0], force=True, now=2)
        runner.nav.route_router = Router(scene, [])
        with patch.object(runner, '_plan_leg', wraps=runner._plan_leg) as solve:
            runner._set_target(agent, [80,1], now=3)
            self.assertEqual(solve.call_count, 1)

    def test_braking_for_corner_rejoins_route_and_reaches_goal_without_global_search(self):
        runner, agent, _ = self.runner()
        agent.x = 0
        runner._set_target(agent, [8,8], now=0)
        agent.path = [[0,0],[8,0],[8,8]]
        agent.follow.index = 1
        agent.follow.done = False
        agent.ground_v = 3
        with patch.object(runner, '_plan_leg', wraps=runner._plan_leg) as solve:
            for tick in range(400):
                runner.time = tick*.1
                runner._advance_polyline(agent)
                if agent.follow.done:
                    break
            self.assertEqual(solve.call_count, 0)
        self.assertTrue(agent.follow.done)
        self.assertLess(math.dist((agent.x,agent.y),(8,8)), 1e-6)
        self.assertGreater(runner.time, 1)

    def test_overshot_waypoint_is_not_reused_as_a_backward_splice(self):
        # A brake to a pivot can coast a fraction of a metre past the guide
        # waypoint. Reusing that passed point as the next splice target flips
        # the heading backwards and the periodic rebuild keeps re-inserting it,
        # spinning the platform in place forever (full-map multitask PTL froze
        # two ground members in transit this way). The rebuild must join the
        # first forward waypoint instead.
        runner, agent, _ = self.runner()
        runner._set_target(agent, [0,80], now=0)
        agent.path = [[0,0],[0,5],[0,10],[0,80]]
        agent.target = [0,80]
        agent.follow.index = 1
        agent.follow.done = False
        agent.x, agent.y = 0.0, 5.9
        agent.ground_v = 0.0
        plan = runner._reuse_ground_route(agent, [0,80])
        self.assertIsNotNone(plan)
        self.assertEqual(plan['path'][0], [0.0,5.9])
        self.assertEqual(plan['path'][1], [0,10])
        self.assertNotIn([0,5], plan['path'])
        self.assertEqual(plan['path'][-1], [0,80])

    def test_forward_waypoint_is_retained_when_not_yet_passed(self):
        runner, agent, _ = self.runner()
        runner._set_target(agent, [0,80], now=0)
        agent.path = [[0,0],[0,5],[0,10],[0,80]]
        agent.target = [0,80]
        agent.follow.index = 1
        agent.follow.done = False
        agent.x, agent.y = 0.0, 4.0
        agent.ground_v = 0.0
        plan = runner._reuse_ground_route(agent, [0,80])
        self.assertIsNotNone(plan)
        self.assertEqual(plan['path'][1], [0,5])

    def test_risk_corridor_and_large_target_jump_do_not_use_local_splice(self):
        runner, agent, _ = self.runner()
        runner._set_target(agent, [80,0], now=0)
        router = runner.nav.route_router
        runner.nav.avoid_threats = True
        runner.nav.threat_router = router
        with patch.object(router, '_segment_hits_threat', return_value=True):
            self.assertIsNone(runner._reuse_ground_route(agent, [80,1]))
        self.assertIsNone(runner._reuse_ground_route(agent, [150,0]))


if __name__ == '__main__':
    unittest.main()
