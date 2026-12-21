"""Recovery work is bounded across all control-tick callers."""
import unittest
from types import SimpleNamespace as NS
from unittest.mock import patch

from behavior_runtime import AgentState
from traffic_contract import (recover_traffic, detour_after_wait,
                              stopped_leg_clear)


class TrafficRecoveryTests(unittest.TestCase):
    def test_t1_detour_rejects_corner_with_blocked_pivot(self):
        import math
        from interop.message import parse_message
        from interop.routing import Router
        from motion_contract import advance_stoppable
        from tests.test_profile_contract import inputs
        from traffic_contract import local_detour

        message, formation = inputs('UGV')
        formation['constraints'] = [dict(
            type='no_go', applies_to='ground', area=dict(polygon=[
                [66.372, 135.355], [70.085, 149.135], [59.459, 151.971],
                [48.328, 154.939], [43.494, 136.994], [64.485, 131.389],
                [65.242, 131.189], [65.443, 131.898]]))]
        router = Router(parse_message(message, formation), [])
        start = (64.01485829940286, 127.75656745857214)
        blocked_corner = (66.09303178461825, 129.9201743926865)
        join = (70.42264901990347, 127.75656745857214)
        goal = tuple(start[index] + (blocked_corner[index] - start[index])
                     * 40 / 3 for index in (0, 1))
        agent = AgentState(
            'rover_04', *start, kind='UGV', speed=3,
            path=[start, join, goal], target=goal,
            follow=NS(index=1, done=False, replan=False))
        self.assertTrue(router.profile_segment_free(start, blocked_corner, agent))
        self.assertTrue(router.profile_segment_free(blocked_corner, join, agent))
        self.assertFalse(router.profile_turn_free(blocked_corner, agent))
        with patch('traffic_contract._simplify_path',
                   side_effect=lambda actor, path, peers, scoped: path):
            self.assertTrue(local_detour(agent, [], router))
        self.assertNotEqual(agent.path[1], blocked_corner)
        self.assertTrue(router.profile_turn_free(agent.path[1], agent))
        for tick in range(1500):
            before = (agent.x, agent.y, agent.z, agent.yaw)
            advance_stoppable(agent, .1, agent.speed)
            after = (agent.x, agent.y, agent.z, agent.yaw)
            self.assertTrue(router.profile_pose_free(before, after, agent), tick)
            if agent.follow.done:
                break
        self.assertTrue(agent.follow.done)
        self.assertLess(math.dist((agent.x, agent.y), goal), 1e-6)

    def test_repeated_local_recovery_failure_forces_a_global_replan(self):
        from behavior_runtime import BehaviorRunner
        from behaviors import Behavior
        from city_nav import NavMap

        class Transit(Behavior):
            def step(self, poses, t, dt):
                return dict(targets={'tank': (40.0, 0.0)},
                            phase='机动', done=False)

        nav = NavMap((-100, -100, 100, 100), [])
        nav.enforce_platform_profiles = True
        behavior = Transit(
            dict(job_id='transit', pos=[40.0, 0.0]), nav, ['tank'])
        runner = BehaviorRunner(
            nav, behavior, {'tank': (0.0, 0.0, 0.0)},
            speeds={'tank': 15.0},
            caps={'tank': dict(kind='TANK', start_z=0.0)})
        agent = runner.agents['tank']
        agent.path = [(0.0, 0.0), (40.0, 0.0)]
        agent.target = (40.0, 0.0)
        agent.follow = NS(index=1, done=False, replan=False)
        agent.replan_after_stop = True
        agent._traffic_recovery_since = runner.time - 6.0

        with patch('traffic_contract.stopped_leg_clear', return_value=False), \
                patch('traffic_contract.recover_traffic', return_value=False), \
                patch('traffic_contract.safe_speed', return_value=0.0), \
                patch.object(runner, '_set_target') as replan:
            runner._advance_polyline(agent)

        replan.assert_called_once()
        self.assertFalse(agent.replan_after_stop)
        self.assertEqual(agent._traffic_global_replans, 1)
        self.assertTrue(any(
            event['kind'] == 'traffic_global_replan'
            and event['pid'] == 'tank'
            for event in runner.events))

    def test_ground_stop_endpoint_cannot_block_a_committed_later_sweep(self):
        from traffic_contract import Traffic, TrafficConflict
        from motion_contract import envelope
        peer=dict(pos=(2,0),z=0,yaw=0,dead=False,
                  return_profile=dict(kind='TANK',speed=3,enforce_profiles=True))
        traffic=Traffic(NS(platforms={'peer':peer}))
        traffic.commit('peer',0,1,(0,0,0,0),(2,0,0,0))
        # Both the current 0.1 s sweep and the peer's final pose clear this
        # point, but the peer will cross its safety circle halfway through.
        radius = 2 * envelope('TANK')['footprint_radius_m']
        start = (1, radius + .42, 0, 0)
        end = (1, radius - .02, 0, 0)
        with self.assertRaises(TrafficConflict):
            traffic.check('own','TANK',0,.1,start,end)
        traffic.check('own','TANK',0,.1,start,start)

    def test_parked_quad_braking_margin_escape_finishes_without_path_growth(self):
        import math
        from motion_contract import advance_stoppable
        from traffic_contract import local_detour,safe_speed,separated
        start=(-231.58973836590673,-99.92651276394103)
        goal=(-179.577,-67.243)
        agent=AgentState('rover_20',*start,kind='UGV',speed=3,yaw=.5610227154251459,
                         path=[start]+[(-229.04960411881268,-98.33035550140706)]*40+[goal],target=goal)
        agent.follow=NS(index=1,done=False,replan=False)
        parked=(start[0]+2,start[1]-1)
        peer=NS(pid='rover_51',kind='QUAV',x=parked[0],y=parked[1],z=0,yaw=0,
                speed=8,ground_v=0,air_v=0,target=parked)
        router=NS(profile_segment_free=lambda *a:True)
        self.assertEqual(safe_speed(agent,[peer],3),0)
        self.assertTrue(local_detour(agent,[peer],router))
        self.assertLess(len(agent.path),10)
        for tick in range(1200):
            before=(agent.x,agent.y,agent.z,agent.yaw)
            advance_stoppable(agent,.1,safe_speed(agent,[peer],3))
            self.assertTrue(separated(before,(agent.x,agent.y,agent.z,agent.yaw),'UGV',
                (peer.x,peer.y,0,0),(peer.x,peer.y,0,0),'QUAV'))
            if agent.follow.done:break
        self.assertTrue(agent.follow.done,(tick,agent.x,agent.y,agent.path))
        self.assertLess(math.dist((agent.x,agent.y),goal),1e-6)

    def test_static_clearance_cache_is_exact_and_keeps_height_and_class_separate(self):
        from interop.message import parse_message
        from interop.routing import Router
        from tests.test_strict_roads import inputs,rectangle
        message,formation=inputs('free')
        formation['constraints']=[dict(type='no_go',applies_to='all',height_m=20,
            area=dict(polygon=rectangle(-5,-5,5,5)))]
        router=Router(parse_message(message,formation),[])
        with patch.object(router,'_profile_segment_free_uncached',
                          wraps=router._profile_segment_free_uncached) as query:
            for _ in range(100):
                self.assertFalse(router.profile_segment_free((-50,0),(50,0),'UGV'))
                self.assertTrue(router.profile_segment_free((-50,0),(50,0),'PLANE',350,350))
            self.assertEqual(query.call_count,2)
            self.assertFalse(router.profile_segment_free((-50,0),(50,0),'PLANE',0,0))
            self.assertEqual(query.call_count,3)

    def scene(self):
        agent=AgentState('z',0,0,kind='UGV',speed=3,path=[(0,0),(40,0)],target=(40,0))
        agent.follow=NS(index=1,done=False,replan=False)
        agent._traffic_wait=4
        peer=NS(pid='a',kind='UGV',x=8,y=0,z=0,yaw=0,
                speed=3,ground_v=0,air_v=0,target=(-40,0))
        return agent,peer,NS()

    def test_unchanged_failed_recovery_is_not_researched_at_every_tick(self):
        agent,peer,router=self.scene()
        with patch('traffic_contract.local_detour',return_value=False) as local, \
                patch('traffic_contract.yield_clearance',return_value=False) as escape:
            for tick in range(1000):
                self.assertFalse(recover_traffic(agent,[peer],router,tick/10,blocker=peer))
                self.assertFalse(detour_after_wait(agent,[peer],router,tick/10))
            self.assertEqual(local.call_count,1)
            self.assertEqual(escape.call_count,1)
            peer.x+=1
            recover_traffic(agent,[peer],router,101,blocker=peer)
            self.assertEqual(local.call_count,2)

    def test_changes_invalidate_failure_but_all_entries_share_cooldown(self):
        agent,peer,router=self.scene()
        with patch('traffic_contract.local_detour',return_value=False) as local, \
                patch('traffic_contract.yield_clearance',return_value=False):
            recover_traffic(agent,[peer],router,0,blocker=peer)
            peer.x+=1
            for t in [.1,1,4.9]:detour_after_wait(agent,[peer],router,t)
            self.assertEqual(local.call_count,1)
            detour_after_wait(agent,[peer],router,5)
            self.assertEqual(local.call_count,2)
            agent.target=(50,0)
            recover_traffic(agent,[peer],router,10)
            self.assertEqual(local.call_count,3)
            recover_traffic(agent,[peer],NS(),15)
            self.assertEqual(local.call_count,4)
            agent.path=[(0,0),(0,20),(50,0)]
            recover_traffic(agent,[peer],router,20)
            self.assertEqual(local.call_count,5)

    def test_standstill_detour_retries_back_off_after_repeated_failures(self):
        agent,peer,router=self.scene()
        agent._traffic_wait=5.0
        with patch('traffic_contract.local_detour',return_value=False) as local, \
                patch('traffic_contract.yield_clearance',return_value=False):
            self.assertFalse(detour_after_wait(agent,[peer],router,0))
            self.assertEqual(local.call_count,1)
            peer.x+=1
            self.assertFalse(detour_after_wait(agent,[peer],router,4))
            self.assertEqual(local.call_count,1)
            self.assertFalse(detour_after_wait(agent,[peer],router,5))
            self.assertEqual(local.call_count,2)
            peer.x+=1
            self.assertFalse(detour_after_wait(agent,[peer],router,14))
            self.assertEqual(local.call_count,2)
            self.assertFalse(detour_after_wait(agent,[peer],router,15))
            self.assertEqual(local.call_count,3)
            peer.x+=1
            self.assertFalse(detour_after_wait(agent,[peer],router,34))
            self.assertEqual(local.call_count,3)
            self.assertFalse(detour_after_wait(agent,[peer],router,35))
            self.assertEqual(local.call_count,4)
            agent._traffic_wait=0.0
            detour_after_wait(agent,[peer],router,40)
            self.assertEqual(agent._traffic_wait_recovery_failures,0)

    def test_successful_recovery_still_uses_original_collision_checked_path(self):
        agent,peer,router=self.scene()
        path=[(0,0),(0,-15),(40,0)]
        def install(*args):agent.path=path;return True
        with patch('traffic_contract.local_detour',side_effect=install) as local:
            self.assertTrue(recover_traffic(agent,[peer],router,0))
            self.assertIs(agent.path,path)
            self.assertFalse(recover_traffic(agent,[peer],router,.1))
            self.assertTrue(recover_traffic(agent,[peer],router,5))
            self.assertEqual(local.call_count,2)

    def test_moved_crossing_body_releases_the_original_stopped_leg(self):
        start = (388.769, 255.485)
        next_point = (390.42, 256.76)
        target = (1006.0064161962863, 228.95099212490945)
        agent = AgentState(
            'rover_26', *start, kind='UGV', speed=5.56, yaw=.629,
            path=[start, next_point, (404.42, 273.76)],
            target=target,
        )
        agent.follow = NS(index=1, done=False, replan=False)
        peer = NS(
            pid='rover_16', kind='UGV', x=389.5, y=257.0, z=0,
            yaw=.8, speed=5.56, ground_v=.8, air_v=0,
            target=(673.1, 601.1),
        )
        router = NS(profile_segment_free=lambda *args: True)

        self.assertFalse(stopped_leg_clear(agent, [peer], router))
        peer.x, peer.y, peer.yaw, peer.ground_v = 422.306, 296.059, .21, .2
        self.assertTrue(stopped_leg_clear(agent, [peer], router))
        self.assertEqual(agent.path, [start, next_point, (404.42, 273.76)])


if __name__=='__main__':unittest.main()
