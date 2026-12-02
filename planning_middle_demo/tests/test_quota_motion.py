"""Motion regressions exposed when the default crew grew to sixteen."""
import math
from types import SimpleNamespace as NS
import unittest
from unittest.mock import patch

from behavior_runtime import AgentState, BehaviorRunner
from behaviors import Behavior, make_behavior
from city_nav import NavMap
from interop.mesh_maps import deploy_fleet
from motion_contract import envelope
from traffic_contract import detour_after_wait, local_detour


class QuotaMotionTests(unittest.TestCase):
    def test_fixed_wing_passes_terminal_marker_with_bounded_yaw_acceleration(self):
        from motion_contract import advance_fixed_wing
        from vehicle_kinematics import limits_for
        agent = AgentState('plane', 0, 0, kind='PLANE', speed=60,
                           z=350, altitude=350, can_climb=True,
                           air_v=60, path=[(0, 0), (10, 5)])
        agent.follow = NS(index=1, done=False)
        before = (agent.x, agent.y, agent.yaw)
        advance_fixed_wing(agent, .1, 60)
        self.assertAlmostEqual(math.dist(before[:2], (agent.x, agent.y)), 6)
        self.assertTrue(agent.follow.done)
        self.assertLessEqual(abs(agent.air_turn_rate),
                             limits_for(agent, 60).max_yaw_accel * .1)
        self.assertGreaterEqual(agent.air_v, 45)

    def test_fixed_wing_conflict_fails_cleanly_without_hovering_or_partial_commit(self):
        from traffic_contract import TrafficConflict
        nav = NavMap((-1000, -1000, 1000, 1000), [])
        behavior = Behavior(dict(job_id='move', pos=[500, 0]), nav,
                            ['plane', 'ground'], dict(enforce_platform_profiles=True))
        runner = BehaviorRunner(nav, behavior,
            dict(plane=(0, 0, 0), ground=(-100, -100, 0)),
            speeds=dict(plane=60, ground=10),
            caps=dict(plane=dict(kind='PLANE', can_climb=True, start_z=350),
                      ground=dict(kind='UGV')))
        agent = runner.agents['plane']
        agent.air_v = 60
        original = (agent.x, agent.y, agent.z, agent.yaw, agent.air_v, agent.odometer)
        commits = []
        def guard(pid, offset, duration, before, after, commit=False):
            if commit:
                commits.append(pid)
            elif pid == 'plane':
                raise TrafficConflict('peer')
        runner.transition_guard = guard
        self.assertTrue(runner.step())
        self.assertFalse(behavior.result['success'])
        self.assertIn('traffic_clearance', behavior.result['termination'])
        self.assertEqual((agent.x, agent.y, agent.z, agent.yaw,
                          agent.air_v, agent.odometer), original)
        self.assertFalse(commits)

    def test_fixed_wing_conflict_uses_safe_forward_alternative(self):
        from traffic_contract import TrafficConflict
        nav = NavMap((-1000, -1000, 1000, 1000), [])
        behavior = Behavior(dict(job_id='move', pos=[500, 0]), nav,
                            ['plane'], dict(enforce_platform_profiles=True))
        runner = BehaviorRunner(nav, behavior, dict(plane=(0, 0, 0)),
            speeds=dict(plane=60),
            caps=dict(plane=dict(kind='PLANE', can_climb=True, start_z=350)))
        agent = runner.agents['plane']
        agent.air_v = 60
        def guard(pid, offset, duration, before, after, commit=False):
            if not commit and after[1] <= before[1]:
                raise TrafficConflict('peer')
        runner.transition_guard = guard
        runner.step()
        self.assertGreater(agent.odometer, 44)
        self.assertGreaterEqual(agent.air_v, 45)
        self.assertFalse(behavior.done)
        self.assertTrue(any(event['kind'] == 'traffic_avoidance'
                            for event in runner.events))

    def test_air_home_keeps_ground_landing_clearance(self):
        formation = dict(meta=dict(enforce_platform_profiles=True), constraints=[],
            formation=dict(units=[
                dict(unit_id='g', platform_class='TANK', position=dict(x=0, y=0)),
                dict(unit_id='q', platform_class='QUAV', position=dict(x=0, y=0),
                     altitude_m=60)]))
        doc = dict(bounds=[-1000, -1000, 1000, 1000],
                   nodes=[(0, 0), (5, 0), (10, 0), (20, 0)])
        deploy_fleet(formation, doc)
        a, b = [tuple(unit['position'][key] for key in ('x', 'y'))
                for unit in formation['formation']['units']]
        self.assertGreaterEqual(math.dist(a,b), envelope('TANK')['footprint_radius_m']
                                +envelope('QUAV')['footprint_radius_m']+.5)

    def test_long_mission_detour_searches_only_a_nearby_rejoin(self):
        agent = AgentState('g', 0, 0, kind='UGV', speed=3,
                           path=[(0,0), (2000,0)], target=(2000,0))
        agent.follow = NS(index=1, done=False, replan=False)
        router = NS(profile_segment_free=lambda a,b,*args: a==b)
        goals = []
        def grid(start, target, *args):
            goals.append(target)
            return [start, (0,5), target]
        with patch('traffic_contract._bounded_peer_grid', side_effect=grid):
            self.assertTrue(local_detour(agent, [], router))
        self.assertEqual(len(goals), 1)
        self.assertLessEqual(math.dist((0,0),goals[0]), 40.0)
        self.assertEqual(agent.path[-1], (2000.0,0.0))
        self.assertEqual(agent.target, (2000,0))

    def test_sustained_wait_retries_have_a_cooldown(self):
        agent = AgentState('g', 0, 0, kind='TANK', speed=10, target=(80,0))
        agent._traffic_wait = 4.0
        with patch('traffic_contract.local_detour', return_value=True) as search:
            self.assertTrue(detour_after_wait(agent, [], None, 10))
            for tenth in range(101, 150):
                self.assertFalse(detour_after_wait(agent, [], None, tenth/10))
            self.assertTrue(detour_after_wait(agent, [], None, 15))
            self.assertEqual(search.call_count, 2)

    def test_occupied_rejoin_can_first_back_away_from_a_stopped_peer(self):
        agent=AgentState('z',0,0,kind='UGV',speed=3,
                         path=[(0,0),(40,0)],target=(40,0))
        agent.follow=NS(index=1,done=False,replan=False)
        agent._traffic_wait=4.0
        peer=NS(pid='a',x=8,y=0,z=0,yaw=math.pi,kind='UGV',speed=3,
                ground_v=0,air_v=0,target=(-40,0))
        router=NS(profile_segment_free=lambda *args: True,
                  route=lambda start,end,*args,**kwargs: NS(path=[start,end]))
        with patch('traffic_contract.local_detour',return_value=False):
            self.assertTrue(detour_after_wait(agent,[peer],router,10))
        self.assertGreater(math.dist(agent.path[1],(peer.x,peer.y)),8)
        self.assertEqual(tuple(agent.path[-1]),(40,0))

    def test_lower_patrol_speed_respects_fixed_wing_deceleration(self):
        nav = NavMap((-1000,-1000,1000,1000), [])
        behavior = Behavior(dict(job_id='move',pos=[500,0]),nav,['air'],
                            dict(enforce_flight_envelope=True))
        runner = BehaviorRunner(nav,behavior,{'air':(0,0,0)},
            speeds={'air':60},caps={'air':dict(kind='PLANE',can_climb=True,start_z=300)})
        agent=runner.agents['air']; agent.path=[(0,0),(500,0)]
        agent.follow=NS(index=1,done=False);agent.air_v=60
        runner._air_speed_scale={'air':.75}
        runner._advance_air(agent)
        self.assertAlmostEqual(agent.air_v,59.9,places=5)

    def test_dense_patrol_waypoints_do_not_use_the_moving_target_throttle(self):
        nav=NavMap((-500,-500,500,500),[])
        behavior=Behavior(dict(job_id='patrol',pos=[0,0]),nav,['air'],
                          dict(enforce_flight_envelope=True))
        behavior.kind='patrol';behavior.continuous=True
        runner=BehaviorRunner(nav,behavior,{'air':(0,0,0)},speeds={'air':60},
            caps={'air':dict(kind='PLANE',can_climb=True,start_z=300)})
        agent=runner.agents['air']
        runner._set_target(agent,[50,0],now=0)
        runner._set_target(agent,[55,0],now=.1)
        self.assertEqual(agent.target,[55,0])
        self.assertFalse(agent.target_moving)

    def test_generated_recon_stations_use_reachable_road_points(self):
        from interop.random_tasks import _orient_recon_start_points,_prepare_obstacles
        task=dict(task_type='T-RCN',target={'area':[[-80,-80],[80,-80],[80,80],[-80,80]]},
            params=dict(search_points=[[0,0],[5,0]],platform_mix=dict(
                mode='quota',classes=['TANK'],min_each=4)))
        _orient_recon_start_points(task,_prepare_obstacles([]),[-100,-100,100,100],0,
                                  road_nodes=[(0,0),(20,0),(40,0)],
                                  reachable=lambda point: point[0]>=20)
        self.assertEqual(task['params']['search_points'],[[20,0],[40,0]])

    def test_fixed_wing_completes_dense_loop_after_waiting_for_ground_member(self):
        nav = NavMap((-1200,-1200,1200,1200), [])
        nav.enforce_platform_profiles = True
        caps = dict(plane=dict(kind='PLANE',can_climb=True,start_z=350),
                    ground=dict(kind='UGV',can_climb=False))
        behavior = make_behavior(dict(job_id='patrol',type='patrol',pos=[0,0]),
            nav, list(caps), dict(waypoints=[[-225,-225],[225,-225],[225,225],[-225,225]],
                roles=dict(ground='patrol:1'),cycles=1,air_patrol_speed_mps=45,
                enforce_platform_profiles=True))
        behavior.set_platform_caps(caps)
        runner = BehaviorRunner(nav,behavior,
            dict(plane=(-600,-200,0),ground=(-700,-225,0)),
            speeds=dict(plane=60,ground=3),caps=caps)
        waited = False
        for _ in range(950):
            runner.step()
            waited = waited or 'plane' in behavior.cooperative_waiting_pids
            if behavior.done:
                break
        self.assertTrue(waited)
        self.assertTrue(behavior.done)
        self.assertEqual(behavior.cycles,dict(plane=1,ground=1))
        indices = [visit['index'] for visit in behavior.visits['plane']]
        self.assertEqual(len(indices),len(behavior.air_routes['plane'])+1)
        # Entry from the distant start can cross several boundary samples
        # before the first *logged* checkpoint. Once the lap is joined, every
        # checkpoint must advance without gaps.
        joined = indices.index(0)
        indices = indices[joined:]
        self.assertTrue(all(b == (a+1)%len(behavior.air_routes['plane'])
                            for a,b in zip(indices,indices[1:])))

    def test_reachability_rejects_a_sealed_ground_component(self):
        from tests.test_profile_contract import inputs
        from interop.message import parse_message
        from interop.routing import Router
        message,formation=inputs('UGV')
        formation['meta']['grid_bounds_m']=[-50,-50,50,50]
        formation['constraints']=[dict(type='no_go',applies_to='ground',
            area=dict(polygon=[[-2,-60],[2,-60],[2,60],[-2,60]]))]
        scene=parse_message(message,formation);router=Router(scene,[])
        self.assertTrue(router.connected_points((-25,0),(-25,20),scene.platforms[0]))
        self.assertFalse(router.connected_points((-25,0),(25,0),scene.platforms[0]))

    def test_additional_observation_members_keep_their_dispatched_role(self):
        nav=NavMap((-500,-500,500,500),[])
        roles={**{'p%d'%i:'scout' for i in range(4)},
               **{'g%d'%i:'assault' for i in range(8)},
               **{'q%d'%i:'assessor' for i in range(4)}}
        pids=list(roles)
        job=dict(job_id='group',type='assault',pos=[0,0],_behavior=dict(
            roles=roles,scout_pid='p0',assessor_pid='q0',withdraw=False))
        behavior=make_behavior(job,nav,pids)
        self.assertEqual(set(behavior.assault_pids),{'g%d'%i for i in range(8)})
        self.assertEqual(len(behavior.observer_followers),6)
        starts={pid:(-100,index*10,0) for index,pid in enumerate(pids)}
        runner=BehaviorRunner(nav,behavior,starts,speeds={pid:3 for pid in pids})
        out, _, _=runner._advance_behavior(0,.1)
        self.assertEqual(set(out['targets']),set(pids))


if __name__ == '__main__':
    unittest.main()
