"""Actual execution regressions from the frozen integration acceptance."""
import math
from types import SimpleNamespace as NS
import unittest

from behavior_runtime import BehaviorRunner
from behaviors import Behavior
from city_nav import NavMap
from mock_fleet import MockFleet
from traffic_contract import Traffic
from profile_return import step_return
from interop.message import parse_message
from interop.runtime import to_v2_dict, InteropPlanner, nav_from_scenario
from run_demo_v2 import simulate


class IntegrationRepairTests(unittest.TestCase):
    def test_motion_estimate_uses_platform_instance_acceleration(self):
        from motion_contract import simulate_path
        from vehicle_kinematics import limits_for
        platform=NS(kind='UGV',motion_spec={'max_accel_mps2':.1})
        plan=simulate_path([(0,0),(30,0)],platform,0,3)
        limit=limits_for(platform,3).max_accel
        previous=0.0
        for sample in plan.samples:
            self.assertLessEqual((sample.vx-previous)/sample.duration_s,limit+1e-7)
            previous=sample.vx

    def test_final_detour_certificate_matches_route_installation_clearance(self):
        from behavior_runtime import AgentState
        from traffic_contract import _final_leg_free,_path_segment_free
        class Router:
            def profile_segment_free(self,*args):return True
        agent=AgentState('a',-243.42978,-174.75987,kind='TANK',speed=15)
        agent.target=(-139.5783,-75.8677)
        peer=AgentState('b',-162.95498,-69.80434,kind='TANK',speed=15)
        peer.target=(peer.x,peer.y)
        start=(-165.92978,-84.75987)
        self.assertEqual(_final_leg_free(agent,start,agent.target,[peer],Router()),
                         _path_segment_free(agent,start,agent.target,[peer],Router()))

    def test_converging_quad_ingress_escapes_without_spacing_or_timeout_violation(self):
        from tests.test_quad_coordination import runner, check_sweeps
        class Converge(Behavior):
            def step(self,poses,t,dt):
                return dict(targets=dict(a=[.8,-70.4],b=[.8,-64.8]),phase='ingress',done=False)
        core=runner({'a':(0,0),'b':(11.879,-1.705)},Converge)
        self.assertGreaterEqual(check_sweeps(core,90),12-1e-6)
        self.assertTrue(all(math.dist((a.x,a.y),a.target)<1 for a in core.agents.values()))
        self.assertFalse(any(e['kind']=='motion_constraint_failed' for e in core.events))

    def test_return_does_not_keep_the_old_task_patrol_occupancy_window(self):
        class Router:
            def route(self,a,b,*args,**kwargs):return NS(path=[a,b])
            def profile_segment_free(self,*args):return True
        nav=NavMap((-100,-100,100,100),[])
        nav.route_router=Router()
        fleet=MockFleet(motion='real',nav=nav,formation=False)
        for pid,start,home in (('a',(-30,0),(30,0)),('b',(0,18),(0,18))):
            fleet.home[pid]=home
            fleet.platforms[pid]=dict(pos=start,z=0,yaw=0,battery=100,
                active=False,dead=False,_arrive_tol=30,
                return_profile=dict(kind='TANK',can_climb=False,speed=8,
                                    move_cost=.01,enforce_profiles=True))
        fleet.traffic=Traffic(fleet)
        for now in range(1,150):
            fleet.traffic.reset();fleet.motion_offsets.clear()
            for pid in ('b','a'):
                step_return(fleet,pid,fleet.platforms[pid],now,set())
            if all(row['status']=='returned' for row in fleet.return_state.values()):break
        self.assertTrue(all(row['status']=='returned' for row in fleet.return_state.values()),fleet.return_state)
        self.assertLess(math.dist(fleet.platforms['a']['pos'],fleet.home['a']),.1)

    def test_ground_parking_releases_obsolete_yield_without_snapping(self):
        nav = NavMap((-100,-100,100,100), [])
        fleet = MockFleet(motion='real', nav=nav, formation=False)
        fleet.home = fleet.ground_homes = {'a':(0.,0.), 'b':(20.,0.)}
        st = fleet.platforms['a'] = dict(pos=(7.,0.), z=0., yaw=0., battery=100.,
            active=False, dead=False, return_profile=dict(kind='UGV', can_climb=False,
                speed=5., move_cost=.01, enforce_profiles=True))
        fleet.traffic = Traffic(fleet)
        fleet.return_state['a'] = dict(status='returning', stage='approach',
            yield_for='b', yield_target=(45.,0.))
        fleet.return_state['b'] = dict(status='returned')
        fleet.step_returns(1, set())
        result = fleet.return_state['a']
        self.assertEqual(result['status'], 'returned')
        self.assertEqual(result['home_offset_m'], 7.)
        self.assertEqual(st['pos'], (7.,0.))
        self.assertEqual(st['_motion_v'], 0.)
        self.assertTrue(any(e['kind']=='return_yield_finished' for e in fleet.behavior_events))
        fleet.motion_offsets.clear()
        fleet.step_returns(2, set())
        self.assertEqual(tuple(st['_motion_target']), st['pos'])
        self.assertEqual(sum(e['kind']=='return_completed' for e in fleet.behavior_events), 1)

    def test_ground_parking_requires_clearance_and_a_nearby_deployment(self):
        from profile_return import _parking_ready, _park_ground
        home = {'a':(0.,0.), 'b':(50.,0.), 'far':(500.,0.)}
        fleet = NS(ground_homes=home, home=home)
        st = dict(pos=(35.,0.))
        self.assertFalse(_parking_ready(fleet, 'a', st, 0))
        self.assertTrue(_parking_ready(fleet, 'a', st, 10))
        st['pos'] = (32.,0.)
        self.assertFalse(_parking_ready(fleet, 'a', st, 11))
        self.assertTrue(_parking_ready(fleet, 'a', st, 11, blocked=True))
        st['pos'] = (490.,0.)
        self.assertFalse(_parking_ready(fleet, 'a', st, 100, blocked=True))
        st['pos'] = (4.,0.)
        agent = NS(ground_v=0., z=0., x=4., y=0., yaw=0., kind='UGV')
        router = NS(profile_segment_free=lambda *args:False)
        self.assertFalse(_park_ground(fleet, 'a', st, agent, router, 1, 0.))
        agent.ground_v = 3.
        self.assertFalse(_park_ground(fleet, 'a', st, agent, None, 1, 0.))

    def test_cross_area_plan_survives_commands_and_moves_as_a_formation(self):
        from tests.test_wave_coordination import _task,_formation,_message
        first=[_task('A1',(10,0)),_task('A2',(20,0)),_task('A3',(30,0))]
        deps=['A1','A2','A3']
        tasks=first+[_task('B1',(10,100),slots=2,depends_on=deps,window_end=600),
                     _task('B2',(30,100),slots=2,depends_on=deps,window_end=600)]
        message,formation=_message(tasks),_formation()
        scene=parse_message(message,formation);data=to_v2_dict(scene,message,formation)
        observations=[]
        def record(core,fleet,now):
            job=fleet.jobs.get('B1') or {};r=job.get('bh_runner')
            ingress=r.ingress_formation if r else None
            if ingress and ingress.states:
                observations.append({p:(a.x,a.y) for p,a in r.agents.items()})
        report,audit=simulate(data,motion='real',behavior=True,avoid=True,
            nav=nav_from_scenario(scene),planner=InteropPlanner(scene,data=data),
            K=1,max_ticks=600,after_tick=record)
        self.assertTrue(report['all_succeeded'])
        self.assertTrue(any((row.get('event') or {}).get('kind')=='formation_started'
                            and (row.get('event') or {}).get('formation_id')=='W1-B1'
                            for row in audit))
        self.assertGreater(len(observations),5)
        pids=sorted(observations[0])
        self.assertTrue(all(math.dist(observations[0][p],observations[-1][p])>20 for p in pids))
        # Actual tracks converge into the column; a plan field alone cannot
        # satisfy this check. The last measured transit samples share a lane.
        self.assertLess(abs(observations[-1][pids[0]][0]-observations[-1][pids[1]][0]),3)


if __name__=='__main__':unittest.main()
