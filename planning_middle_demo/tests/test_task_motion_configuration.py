from copy import deepcopy
from types import SimpleNamespace
import json
import unittest
from interop.profile_configuration import apply_configuration,resolved_profile,runtime_profile
from interop.platform_profiles import editor_profiles,motion_spec_for
from interop.message import parse_message
from interop.routing import Router
from vehicle_kinematics import limits_for
from motion_contract import envelope
from tests.test_editor_obstacle_positions import inputs
from unittest.mock import patch


class ParameterConfigurationTests(unittest.TestCase):
    def test_transient_progress_write_failure_does_not_abort_planning(self):
        from pathlib import Path
        from run_progress import RunProgress
        progress=RunProgress(Path('.'))
        with patch('run_progress.write_json',side_effect=[PermissionError('temporary reader'),None]) as write:
            with self.assertLogs(level='WARNING'):progress.update('planning')
            progress.update('execution',plan_ready=True)
        self.assertEqual(write.call_count,2);self.assertTrue(progress.data['plan_ready'])

    def test_four_class_snapshots_roundtrip_and_keep_instance_state(self):
        for kind in ('UGV','TANK','PLANE','QUAV'):
            with self.subTest(kind=kind):
                profile=resolved_profile(kind);mass=next(k for k in profile['basic_parameters'] if 'mass' in k)
                override={kind:{'basic_parameters.'+mass:2000,'envelope.width_m':3.4,'planning.max_yaw_rate_rad_s':.18}}
                frm={'formation':{'units':[dict(robot_id={'UGV':1,'TANK':21,'PLANE':31,'QUAV':41}[kind],
                    platform_class=kind,position=[0,0],speed_mps=profile['planning']['planning_speed_mps'],battery=73)]}}
                result=apply_configuration(frm,override)
                self.assertEqual(result['formation']['units'][0]['battery'],73)
                saved=json.loads(json.dumps(result));again=editor_profiles(saved['meta']['platform_parameter_overrides'])[kind]
                self.assertEqual(again['envelope']['width_m'],3.4)
                self.assertEqual(next(row['value'] for row in again['parameters'] if row['key']=='basic_parameters.'+mass),2000)
                self.assertEqual(frm['formation']['units'][0]['battery'],73)
                self.assertEqual(resolved_profile(kind)['envelope'],profile['envelope'])

    def test_new_size_reaches_static_collision_and_speed_reaches_motion(self):
        msg,frm=inputs();frm['constraints']=[dict(constraint_id='WALL',type='no_go',area={'polygon':[[0,3],[20,3],[20,6],[0,6]]})]
        scene=parse_message(msg,frm);unit=scene.platforms[0]
        self.assertTrue(Router(scene,[]).profile_segment_free((-10,0),(25,0),unit))
        changed=apply_configuration(frm,{'UGV':{'envelope.width_m':8,'planning.max_speed_mps':2,'planning.planning_speed_mps':1.5}})
        scene=parse_message(msg,changed);unit=scene.platforms[0]
        self.assertFalse(Router(scene,[]).profile_segment_free((-10,0),(25,0),unit))
        agent=SimpleNamespace(kind='UGV',speed=unit.speed_mps,motion_spec=unit.motion_spec)
        self.assertEqual(limits_for(agent).max_speed,1.5);self.assertEqual(envelope(agent)['width_m'],8)
        same=SimpleNamespace(kind='UGV',motion_spec=deepcopy(unit.motion_spec))
        self.assertIs(runtime_profile(agent),runtime_profile(same))

    def test_invalid_ranges_are_rejected_and_aliases_update_together(self):
        for changes in ({'envelope.width_m':-1},{'planning.max_speed_mps':1},
                        {'planning.min_altitude_agl_m':999999}):
            with self.assertRaises(ValueError):resolved_profile('QUAV',{'QUAV':changes})
        p=resolved_profile('UGV',{'UGV':{'basic_parameters.width':3.5}})
        self.assertEqual(p['envelope']['width_m'],3.5)
        self.assertEqual(p['basic_parameters']['width']['value'],3.5)

    def test_edited_draft_keeps_snapshot_and_class_members_without_searching(self):
        from tools.task_area_examples import inputs as example
        from workbench_browser import edited_draft
        import workbench_server as server
        msg,frm,request=example('interop_hold')
        second=deepcopy(frm['formation']['units'][0]);second.update(robot_id=2,unit_id='UGV2',battery=61,position=[-350,-150])
        frm['formation']['units'].append(second)
        overrides={kind:{'planning.planning_speed_mps':resolved_profile(kind)['planning']['planning_speed_mps'],
                         'envelope.height_m':4 if kind=='TANK' else 2}
                   for kind in ('UGV','TANK','PLANE','QUAV')}
        edit=dict(message=msg,formation=frm,tasks=msg['tasks'],units=frm['formation']['units'],platform_parameter_overrides=overrides)
        with patch.object(Router,'_astar',side_effect=AssertionError('Draft edits must not search routes')):
            queued=edited_draft(server,edit,request,prepare=False)
        restored=parse_message(**dict(data=queued['message'],formation=json.loads(json.dumps(queued['formation']))))
        self.assertEqual([p.battery for p in restored.platforms if p.platform_class=='UGV'],[100,61])
        self.assertEqual([p.motion_spec['envelope']['height_m'] for p in restored.platforms if p.platform_class=='TANK'],[4])

    def test_descriptive_live_edit_keeps_active_command_and_navigation(self):
        from pathlib import Path
        import tempfile
        from workbench_live import LiveRun
        from tests.test_dynamic_resume import seed_bundle
        from interop.runtime import InteropPlanner
        from run_demo_v2 import simulate
        seed=seed_bundle();data=seed['scenario'];bundle=data['_meta']['interop']
        parsed=parse_message(bundle['message'],bundle['formation'])
        checked=[]
        with tempfile.TemporaryDirectory() as temp:
            hook=LiveRun(Path(temp),data,config=seed['config']);hook.persist_history=False
            def after(core,fleet,t):
                if t!=2:return
                config=hook._snapshot(core,fleet,t+1)['config'];hook.paused=True;hook.paused_sim_s=t
                active=set(core.active);nav=fleet.nav;plan=core.plan
                with patch.object(Router,'_astar',side_effect=AssertionError('Descriptive edits must not search')):
                    hook._apply(dict(revision=0,sim_s=t,tasks=config['message']['tasks'],units=config['formation']['formation']['units'],
                        platform_parameter_overrides={'UGV':{'basic_parameters.'+next(k for k in resolved_profile('UGV')['basic_parameters'] if 'mass' in k):1850}}),core,fleet,t+1)
                self.assertEqual(set(core.active),active);self.assertIs(fleet.nav,nav);self.assertIs(core.plan,plan)
                self.assertFalse(any(row[0]=='config_updated' for row in core.pending));checked.append(True)
            simulate(data,planner=InteropPlanner(parsed,data=data),max_ticks=20,after_tick=after)
        self.assertEqual(checked,[True])


class CommonTaskMotionTests(unittest.TestCase):
    def test_twenty_task_and_platform_station_combinations_move_and_exit(self):
        from behavior_runtime import BehaviorRunner
        from behaviors import Behavior
        from tests.test_formation_motion import scene
        for kind in ('patrol','blockade','recon','assault','hold'):
            for platform in ('UGV','TANK','PLANE','QUAV'):
                with self.subTest(task=kind,platform=platform):
                    class Station(Behavior):
                        def step(self,poses,t,dt):
                            self.t=t;self.set_phase('任务执行' if t<35 else '撤离')
                            return dict(targets={'p':[0,0] if t<35 else [100,0]},phase=self.phase,done=False)
                    Station.kind=kind
                    nav=scene();b=Station(dict(job_id='station',pos=[0,0]),nav,['p'],dict(enforce_platform_profiles=True))
                    profile=resolved_profile(platform);speed=profile['planning']['planning_speed_mps'];air=platform in ('PLANE','QUAV')
                    caps={'p':dict(kind=platform,can_climb=air,start_z=300 if platform=='PLANE' else 60 if air else 0)}
                    b.set_platform_caps(caps)
                    runner=BehaviorRunner(nav,b,{'p':(0,0,0)},caps=caps,speeds={'p':speed})
                    for _ in range(32):runner.step()
                    agent=runner.agents['p']
                    if platform == 'QUAV':
                        self.assertLess(agent.odometer, .01)
                    else:
                        self.assertGreater(agent.odometer,.15)
                    self.assertFalse(any(e['kind']=='motion_constraint_failed' for e in runner.events))
                    for _ in range(8):runner.step()
                    self.assertIsNone(getattr(agent,'_task_motion',None))


if __name__=='__main__':unittest.main()
