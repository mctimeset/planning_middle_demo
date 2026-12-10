"""Requested nominal speeds and the certified minimum-speed recovery circuit."""
import math
import unittest
from types import SimpleNamespace as NS

from behavior_runtime import AgentState
from interop.platform_profiles import motion_spec_for,planning_for
from motion_contract import MissionBudget,advance_stoppable
from profile_return import step_return


class SpeedReturnUpdateTests(unittest.TestCase):
    def test_new_five_presets_use_requested_nominal_speeds_through_runtime(self):
        import workbench_server as server
        from interop.message import parse_message
        from interop.runtime import to_v2_dict
        expected={k:planning_for(k)['planning_speed_mps'] for k in ('UGV','TANK','QUAV','PLANE')}
        maximum={k:planning_for(k)['max_speed_mps'] for k in expected}
        accelerations={k:(motion_spec_for(k)['max_accel_mps2'],
                          motion_spec_for(k)['max_deceleration_mps2'])
                       for k in expected}
        for preset in ['interop_recon','interop_patrol','interop_containment','interop_hold','interop_asl']:
            m,f=server.interop_inputs_for(preset)
            scenario=parse_message(m,f)
            for p in scenario.platforms:
                self.assertEqual(p.speed_mps,expected[p.platform_class],(preset,p.unit_id))
                self.assertEqual(p.motion_spec['max_speed_mps'],maximum[p.platform_class])
                accel,decel=accelerations[p.platform_class]
                self.assertEqual(p.motion_spec['max_accel_mps2'],accel)
                self.assertEqual(p.motion_spec['max_deceleration_mps2'],decel)
            runtime=to_v2_dict(scenario)
            for p in runtime['platforms']:
                self.assertEqual(p['_motion']['max_speed_mps'],maximum[p['_platform_class']])
                accel,decel=accelerations[p['_platform_class']]
                self.assertEqual(p['_motion']['max_accel_mps2'],accel)
                self.assertEqual(p['_motion']['max_deceleration_mps2'],decel)

    def test_three_updated_classes_accelerate_to_their_limits(self):
        for kind in ('UGV','TANK','QUAV'):
            speed=planning_for(kind)['planning_speed_mps']
            agent=AgentState(kind,0,0,kind=kind,speed=speed,path=[(0,0),(3000,0)])
            agent.follow=NS(index=1,done=False)
            peak=0
            for tick in range(500):
                before=(agent.x,agent.y);v=agent.ground_v
                advance_stoppable(agent,.1,speed)
                self.assertLessEqual(agent.ground_v-v,motion_spec_for(kind)['max_accel_mps2']*.1+1e-7)
                peak=max(peak,math.dist(before,(agent.x,agent.y))/.1)
            self.assertAlmostEqual(peak,speed,places=6)

    def test_fixed_wing_recovery_keeps_certified_orbit_and_stops_airborne(self):
        class DiscRouter:
            def profile_segment_free(self,a,b,platform,z0,z1):
                return min(z0,z1)>100 or max(math.hypot(*a),math.hypot(*b))<=64.25
            def route(self,a,b,*args,**kwargs):return NS(path=[a,b])
        router=DiscRouter()
        st=dict(pos=(300,0),yaw=math.pi,z=300,battery=1000,active=False,dead=False,
                _motion_v=28.3,_mission_budget=MissionBudget(1000,60000,last_end=0),
                return_profile=dict(kind='PLANE',speed=28.3,can_climb=True,enforce_profiles=True,move_cost=0))
        fleet=NS(home={'p':(0,0)},nav=NS(air_motion_router=router),platforms={'p':st},
                 return_state={},motion_offsets={},behavior_events=[],traffic=None,motion_recorder=None)
        for now in range(1,700):
            fleet.motion_offsets={}
            step_return(fleet,'p',st,now,set())
            if fleet.return_state.get('p',{}).get('status')!='returning':break
        result=fleet.return_state['p']
        self.assertEqual(result['status'],'recovered',result)
        self.assertFalse(result['landed'])
        self.assertTrue(result['motion_stopped'])
        self.assertGreaterEqual(result['landing_radius'],motion_spec_for('PLANE')['min_turn_radius_m'])
        self.assertGreater(st['z'],0)
        self.assertEqual(st['_motion_v'],0)
        self.assertGreaterEqual(
            st['_mission_budget'].last_end, result['finished'])
        self.assertLessEqual(
            st['_mission_budget'].last_end, result['finished'] + 1.0) # one integration tick

    def test_short_fixed_wing_return_captures_a_tangent_orbit_safely(self):
        class BoundedRouter:
            def profile_segment_free(self, start, end, platform, z0, z1):
                return all(
                    -1000.0 <= point[0] <= 1000.0
                    and -1000.0 <= point[1] <= 1000.0
                    for point in (start, end)
                )

            def route(self, start, goal, *args, **kwargs):
                return NS(path=[start, goal])

        for yaw in (0.0, math.pi / 2, math.pi, -math.pi / 2):
            with self.subTest(yaw=yaw):
                st = dict(
                    pos=(0, -80), yaw=yaw, z=300, battery=1000,
                    active=False, dead=False, _motion_v=28.3,
                    _mission_budget=MissionBudget(
                        1000, 60000, last_end=0),
                    return_profile=dict(
                        kind='PLANE', speed=28.3, can_climb=True,
                        enforce_profiles=True, move_cost=0),
                )
                fleet = NS(
                    home={'p': (0, 0)},
                    nav=NS(air_motion_router=BoundedRouter()),
                    platforms={'p': st}, return_state={},
                    motion_offsets={}, behavior_events=[], traffic=None,
                    motion_recorder=None,
                )
                for now in range(1, 900):
                    fleet.motion_offsets = {}
                    step_return(fleet, 'p', st, now, set())
                    if fleet.return_state.get('p', {}).get('status') != 'returning':
                        break
                result = fleet.return_state['p']
                self.assertEqual(result['status'], 'recovered', result)
                self.assertFalse(result['landed'])
                self.assertTrue(result['motion_stopped'])
                self.assertGreater(st['z'], 0)


if __name__=='__main__':unittest.main()
