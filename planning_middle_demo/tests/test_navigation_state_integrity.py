"""Synthetic navigation checks with no task planner or operational scenario."""
import json
import math
from pathlib import Path
import shutil
import subprocess
from types import SimpleNamespace as NS
import unittest
from unittest.mock import patch

from mock_fleet import MockFleet
from motion_contract import MissionBudget
from profile_return import step_return
from trajectory_v2 import build_replay_data
from traffic_contract import Traffic, TrafficConflict


class NavigationStateIntegrityTests(unittest.TestCase):
    def fleet(self):
        class Router:
            def route(self, a, b, *args, **kwargs):
                return NS(path=[a, b])

            def profile_segment_free(self, *args):
                return True

        router = Router()
        fleet = MockFleet(motion='real', nav=NS(air_motion_router=router),
                          home={'unit': (20.0, 0.0)})
        fleet.platforms['unit'] = dict(
            pos=(0.0, 0.0), z=6.0, yaw=0.0, battery=100.0,
            active=False, dead=False, _motion_v=1.0,
            return_profile=dict(kind='QUAV', can_climb=True, speed=3.0,
                                move_cost=0.0, enforce_profiles=True),
            _mission_budget=MissionBudget(100, 1000, last_end=0))
        fleet.traffic = Traffic(fleet)
        return fleet, router

    def test_rejected_ticks_restore_controller_and_emit_failed_pose(self):
        for failure in ('static', 'traffic', 'budget'):
            with self.subTest(failure=failure):
                fleet, router = self.fleet()
                st = fleet.platforms['unit']
                if failure == 'static':
                    def reject_moving_sweeps(a, b, *args):
                        return math.dist(a[:2], b[:2]) <= 1e-9
                    router.profile_segment_free = reject_moving_sweeps
                elif failure == 'traffic':
                    fleet.traffic.check = lambda *args, **kwargs: (_ for _ in ()).throw(TrafficConflict('peer'))
                else:
                    st['_mission_budget'].time_limit = 0.0
                with patch('profile_return.recover_traffic', return_value=False), \
                        patch('profile_return.hold_for_traffic', return_value=False):
                    for now in range(1, 13):
                        fleet.motion_offsets = {}
                        fleet.traffic.reset()
                        step_return(fleet, 'unit', st, now, set())
                        if fleet.return_state['unit']['status'] == 'failed':
                            break
                agent = st['_return_agent']
                self.assertEqual(st['pos'], (0.0, 0.0))
                self.assertEqual((agent.x, agent.y, agent.z, agent.yaw), (0, 0, 6, 0))
                self.assertEqual(agent.ground_v, 1.0)
                self.assertLessEqual(st['_mission_budget'].used_time, 11.0)
                self.assertFalse(any(
                    math.dist(a[:2], b[:2]) > 1e-9
                    for rows in fleet.traffic.rows.values()
                    for (_, _, a, b) in rows))
                state = fleet.return_state['unit']
                self.assertEqual(state['status'], 'failed')
                self.assertEqual(state['started'], 1)
                self.assertIn('path', state)
                self.assertFalse(any(e['kind'] == 'return_completed' for e in fleet.behavior_events))
                sample = fleet.behavior_events[-1]
                self.assertEqual(sample['status'], 'failed')
                trace = [dict(kind='behavior_event', sim_s=now, event=sample)]
                replay = build_replay_data(dict(platforms=[], jobs=[]),
                    dict(motion='real', simulated_until_s=now, platforms=[]), trace)
                final = replay['workers'][0]['samples'][-1]
                self.assertEqual(final['status'], 'failed')
                self.assertEqual(final['phase'], 'return_failed')
                self.assertEqual((final['x'], final['y'], final['z']), (0, 0, 6))

    def test_touchdown_rejected_by_static_guard_cannot_complete(self):
        fleet, router = self.fleet()
        st = fleet.platforms['unit']
        st.update(pos=(19.0, 0.0), z=0.1, _motion_v=1.0)
        def reject_moving_sweeps(a, b, *args):
            return math.dist(a[:2], b[:2]) <= 1e-9
        router.profile_segment_free = reject_moving_sweeps
        for now in range(1, 13):
            fleet.motion_offsets = {}
            fleet.traffic.reset()
            step_return(fleet, 'unit', st, now, set())
            if fleet.return_state['unit']['status'] == 'failed':
                break
        self.assertEqual(fleet.return_state['unit']['status'], 'failed')
        self.assertEqual(st['z'], 0.1)
        self.assertFalse(any(e['kind'] == 'return_completed' for e in fleet.behavior_events))


@unittest.skipUnless(shutil.which('node'), 'Node.js is required for browser replay checks')
class ReplayBoundaryTests(unittest.TestCase):
    def test_3d_task_states_follow_recorded_events_and_rewind(self):
        module=(Path(__file__).resolve().parents[1]/'workbench/scene3d/data.mjs').as_uri()
        script='''import {taskStates} from MODULE;
const run={replay:{jobs:[{job_id:'A'}]},report:{jobs:[{job_id:'A',status:'succeeded'}]},trace:[
{sim_s:1,kind:'job_dispatched',job_id:'A'},
{sim_s:2,kind:'job_requeued',job_id:'A',cause:'timeout'},
{sim_s:3,kind:'job_dispatched',job_id:'A'},
{sim_s:4,kind:'job_failed',job_id:'A'},
{sim_s:5,kind:'job_succeeded',job_id:'A'}]};
console.log(JSON.stringify([0,1,2,3,4,5,1].map(t=>taskStates(run,t).A.status)));
'''.replace('MODULE',json.dumps(module))
        result=json.loads(subprocess.check_output(
            ['node','--input-type=module','-e',script],text=True))
        self.assertEqual(result,['pending','running','reassigning','running','failed','succeeded','running'])

    def test_shared_2d_3d_interpolation_respects_task_and_failure_boundaries(self):
        path = Path(__file__).resolve().parents[1] / 'workbench' / 'replay_pose.js'
        script = r'''
const fs=require('fs'), vm=require('vm');
global.window={}; vm.runInThisContext(fs.readFileSync(process.argv[1],'utf8'));
const a={t:0,x:0,y:0,z:10,yaw:3.1,status:'progress',command:null,job:'A'};
const b={...a,t:1,x:10,z:20,yaw:-3.1};
const pair=(left,right)=>window.ReplayPose.between(left,right,.5);
const changed={...b,job:'B'};
const out={normal:pair(a,b),task:pair(a,changed),failed:pair(a,{...b,status:'failed'}),
  lost:pair(a,{...b,lost:true}),done:pair({...a,status:'succeeded'},b),
  trails:window.ReplayPose.trails([a,changed],1,{full:true}),
  failedTrails:window.ReplayPose.trails([a,{...b,status:'failed'}],1,{full:true})};
console.log(JSON.stringify(out));
'''
        result = json.loads(subprocess.check_output(
            ['node', '-e', script, str(path)], text=True))
        self.assertEqual(result['normal']['x'], 5)
        self.assertEqual(result['normal']['z'], 15)
        self.assertAlmostEqual(result['normal']['yaw'], math.pi)
        for key in ('task', 'failed', 'lost', 'done'):
            self.assertEqual(result[key]['x'], 0, key)
            self.assertEqual(result[key]['z'], 10, key)
        self.assertEqual(result['trails'], [])
        self.assertEqual(result['failedTrails'], [])


if __name__ == '__main__':
    unittest.main()
