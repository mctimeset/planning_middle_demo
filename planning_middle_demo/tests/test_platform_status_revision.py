from copy import deepcopy
import unittest
from trajectory_v2 import build_replay_data
from interop.replan_resolution import replan_resolution
from fleet import PLANNING_PARAMS


class PlatformStatusRevisionTests(unittest.TestCase):
    def test_all_initial_platforms_have_true_battery_and_status(self):
        units=[dict(robot_id=1,unit_id='U1',status='OFFLINE',altitude_m=0),
               dict(robot_id=41,unit_id='Q1',status='READY',altitude_m=65)]
        scene=dict(platforms=[dict(robot_no=1,pos=[-1.23,2.56],_battery=76),
            dict(robot_no=41,pos=[2,3],_battery=84.5,_start_z=65)],jobs=[],
            _meta={'interop':{'formation':{'formation':{'units':units}}}})
        original=deepcopy(scene)
        data=build_replay_data(scene,dict(motion='real',simulated_until_s=0),[])
        a,b=data['workers']
        self.assertEqual((a['initial_battery'],a['initial_status'],a['name']),(76,'OFFLINE','U1'))
        self.assertEqual((b['initial_battery'],b['start_z']),(84.5,65))
        self.assertEqual(scene,original)

    def test_legacy_initial_battery_uses_runtime_default_and_zero_is_kept(self):
        scene=dict(platforms=[dict(robot_no=1,pos=[0,0]),dict(robot_no=2,pos=[0,1],_battery=0)],jobs=[])
        a,b=build_replay_data(scene,{},[])['workers']
        self.assertEqual(a['initial_battery'],PLANNING_PARAMS['UGV']['battery'])
        self.assertEqual(b['initial_battery'],0)

    def test_missing_sample_battery_and_return_keep_previous_observation(self):
        scene=dict(platforms=[dict(robot_no=1,pos=[0,0],_battery=100)],jobs=[])
        trace=[dict(kind='feedback_applied',event=dict(worker_id='rover_01',sim_s=1,pos=[1,0],battery=94,job_id='A')),
            dict(kind='behavior_event',event=dict(kind='behavior_sample',pid='rover_01',t=2,pos=[2,0],job_id='A')),
            dict(kind='behavior_event',event=dict(kind='return_sample',pid='rover_01',recorded_at_sim_s=3,pos=[1,0],battery=90,phase='return'))]
        before=deepcopy(trace);samples=build_replay_data(scene,{},trace)['workers'][0]['samples']
        self.assertEqual([s['battery'] for s in samples],[94,94,90])
        self.assertIsNone(samples[-1]['job']);self.assertEqual(samples[-1]['last_job'],'A')
        self.assertEqual(trace,before)

    def test_round_definition_and_common_denominator(self):
        rows=[dict(kind='plan_emitted',sim_s=0),dict(kind='deviation',sim_s=40),
            dict(kind='plan_emitted',sim_s=65),dict(kind='deviation',sim_s=100),
            dict(kind='plan_emitted',sim_s=196),dict(kind='deviation',sim_s=200),
            dict(kind='plan_emitted',sim_s=400),dict(kind='deviation',sim_s=410)]
        metric=replan_resolution(rows,450,8)
        self.assertEqual((metric['resolved'],metric['total'],metric['insufficient']),(2,3,1))
        self.assertEqual(metric['by_round'],{'1':0,'5':1/3,'10':1/3,'20':2/3})
        self.assertEqual([s['rounds_used'] for s in metric['resolutions']],[4,12,25,None])
        early=replan_resolution(rows[:3],65,8)
        self.assertEqual(early['by_round'],{'1':0,'5':1,'10':1,'20':1})

    def test_air_height_keeps_last_observation_and_accepts_ground_zero(self):
        scene=dict(platforms=[dict(robot_no=41,pos=[0,0],_start_z=65)],jobs=[])
        trace=[dict(kind='feedback_applied',event=dict(worker_id='rover_41',sim_s=t,pos=[t,0],**extra))
            for t,extra in [(1,{}),(2,{'z':68}),(3,{}),(4,{'z':0})]]
        samples=build_replay_data(scene,dict(motion='real'),trace)['workers'][0]['samples']
        self.assertEqual([s['z'] for s in samples],[65,68,68,0])


if __name__=='__main__':unittest.main()
