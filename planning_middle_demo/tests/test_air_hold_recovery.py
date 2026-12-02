"""Fixed-wing airborne recovery stops simulation motion without landing."""
import math
import unittest
from types import SimpleNamespace as NS
from unittest.mock import patch

from mock_fleet import MockFleet
from motion_contract import MissionBudget
from profile_return import step_return
from traffic_contract import Traffic


class AirHoldRecoveryTests(unittest.TestCase):
    def fleet(self,count=4):
        class AirOnly:
            def profile_segment_free(self,a,b,p,z0,z1):return min(z0,z1)>=100
            def route(self,a,b,*args,**kwargs):return NS(path=[a,b])
        homes={f'plane-{i}':(500*(i%2),500*(i//2)) for i in range(count)}
        fleet=MockFleet(motion='real',nav=NS(air_motion_router=AirOnly()),home=homes)
        fleet.fixed_wing_recovery_mode='air_hold'
        for pid,home in homes.items():
            fleet.platforms[pid]=dict(pos=(home[0]+300,home[1]),yaw=math.pi,z=300,battery=1000,
                active=False,dead=False,_motion_v=60,_mission_budget=MissionBudget(5000,500000,last_end=0),
                return_profile=dict(kind='PLANE',speed=60,can_climb=True,move_cost=0,enforce_profiles=True))
        fleet.traffic=Traffic(fleet)
        return fleet

    def advance(self,fleet,now):
        fleet.motion_offsets={};fleet.traffic.reset()
        for pid,st in fleet.platforms.items():step_return(fleet,pid,st,now,set())

    def test_all_recover_airborne_then_stop_motion_and_budget(self):
        fleet=self.fleet();rows=[]
        fleet.motion_recorder=lambda pid,t,dt,phase,a,b,cmd:rows.append((pid,t,dt,phase,a,b))
        with patch('profile_return._select_landing_center',side_effect=AssertionError('must not select landing')):
            for now in range(1,400):
                self.advance(fleet,now)
                if all(s['status']=='recovered' for s in fleet.return_state.values()):break
            self.assertEqual(len(fleet.return_state),4)
            self.assertTrue(all(s['status']=='recovered' for s in fleet.return_state.values()),fleet.return_state)
            before={pid:(st['pos'],st['_mission_budget'].used_time,st['_mission_budget'].used_path)
                    for pid,st in fleet.platforms.items()}
            recorded=len(rows)
            for tick in range(now+1,now+61):self.advance(fleet,tick)
            self.assertEqual(len(rows),recorded)
        levels=[]
        for pid,st in fleet.platforms.items():
            state=fleet.return_state[pid]
            self.assertFalse(state['landed']);self.assertEqual(state['recovery_mode'],'air_hold')
            self.assertEqual(state['reason'],'requested_airborne_recovery')
            self.assertGreaterEqual(st['z'],300);levels.append(st['z'])
            self.assertEqual(st['pos'],before[pid][0])
            self.assertEqual(st['_motion_v'],0)
            self.assertTrue(state['motion_stopped'])
            self.assertEqual(st['_mission_budget'].used_time,before[pid][1])
            self.assertEqual(st['_mission_budget'].used_path,before[pid][2])
        self.assertEqual(len(set(levels)),4)
        for pid,t,dt,phase,a,b in rows:
            self.assertNotEqual(phase,'landing')
            self.assertGreaterEqual(math.dist(a[:2],b[:2])/dt,44.99)
            self.assertLessEqual(math.dist(a[:2],b[:2])/dt,60.00001)
        self.assertEqual(sum(e['kind']=='return_completed' for e in fleet.behavior_events),4)
        for pid in fleet.platforms:
            samples=[e for e in fleet.behavior_events if e['kind']=='return_sample' and e['pid']==pid]
            self.assertEqual(samples[-1]['phase'],'recovered')
            self.assertLessEqual(samples[-1]['recorded_at_sim_s'],now)

    def test_budget_stays_frozen_after_airborne_recovery(self):
        fleet=self.fleet(1)
        for now in range(1,400):
            self.advance(fleet,now)
            if fleet.return_state['plane-0']['status']=='recovered':break
        budget=fleet.platforms['plane-0']['_mission_budget'];budget.time_limit=budget.used_time+1
        for tick in range(now+1,now+4):self.advance(fleet,tick)
        self.assertEqual(fleet.return_state['plane-0']['status'],'recovered')
        self.assertIsNone(budget.exhausted)

    def test_new_inputs_and_runtime_policy(self):
        import workbench_server as server
        from interop.message import parse_message,parse_formation
        from interop.runtime import to_v2_dict
        from interop.mesh_maps import ensure_takeoff_clearance
        for preset in ['interop_recon','interop_hold','interop_containment','interop_patrol','interop_asl']:
            m,f=server.interop_inputs_for(preset);s=parse_message(m,f)
            self.assertEqual(to_v2_dict(s)['_meta']['air_recovery_mode'],'air_hold')
        before=[dict(u['position']) for u in f['formation']['units']]
        ensure_takeoff_clearance(f,[-1000,-1000,1000,1000])
        self.assertEqual(before,[u['position'] for u in f['formation']['units']])

    def test_budget_limit_still_applies_before_recovery(self):
        fleet=self.fleet(1)
        fleet.platforms['plane-0']['_mission_budget'].time_limit=.5
        self.advance(fleet,1)
        self.assertEqual(fleet.return_state['plane-0']['status'],'failed')
        self.assertEqual(fleet.return_state['plane-0']['reason'],'mission_time_budget_exceeded')

    def test_export_stops_only_explicitly_stopped_recovery(self):
        import json,tempfile
        from pathlib import Path
        from interop.motion_replay import MotionReplay
        p=NS(robot_no=31,topic='/robot_031/cmd_vel',can_climb=True)
        recorder=MotionReplay({'plane':p},{'plane':'PLANE-31'},1)
        recorder.record('plane',10,.1,'safe_loiter',(0,0,300,0),(4.5,0,300,0),None)
        for stopped in (True,False):
            report=dict(run_id='air-stop',all_succeeded=True,return_complete=True,
                returns={'plane':dict(status='recovered',landed=False,motion_stopped=stopped)})
            with tempfile.TemporaryDirectory() as tmp:
                recorder.write(Path(tmp),report,{})
                data=json.loads((Path(tmp)/'motion_commands.json').read_text(encoding='utf-8'))
            self.assertFalse(data['discontinuities'])
            tail=data['commands'][-1]
            if stopped:
                self.assertEqual(tail['phase'],'stop')
                self.assertEqual(tail['behavior_phase'],'recovered')
                self.assertEqual(tail['start_pose'],tail['end_pose'])
                self.assertEqual(tail['end_pose'][2],300)
                self.assertTrue(all(v==0 for axis in tail['twist'].values() for v in axis.values()))
            else:self.assertNotEqual(tail['phase'],'stop')

    def test_planning_return_does_not_require_clear_ground_below_airbase(self):
        from tests.test_profile_contract import inputs
        from interop.message import parse_message
        from interop.scheduler import Planner
        m,f=inputs('PLANE')
        f['meta'].update(air_recovery_mode='air_hold')
        f['constraints']=[dict(type='no_go',applies_to='all',height_m=20,
            area={'polygon':[[-50,-50],[50,-50],[50,50],[-50,50]]})]
        m['tasks'][0]['target']={'patrol_area':[[-200,-200],[200,-200],[200,200],[-200,200]]}
        plan=Planner(parse_message(m,f)).plan()
        self.assertEqual(len(plan.assignments),1,plan.unassigned)


if __name__=='__main__':unittest.main()
