from copy import deepcopy
import json
import math
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import workbench_server as server
from workbench_constraints import replace_threats
from interop.message import parse_message
from interop.runtime import to_v2_dict
from interop.scheduler import Planner
from interop.routing import Router
from tests.test_editor_obstacle_positions import inputs,map_geometry


def threat(x=-25):
    return dict(constraint_id='RISK',type='threat',intensity=.8,applies_to='ground',
        area={'polygon':[[x-3,-8],[x+3,-8],[x+3,8],[x-3,8]]})


class TaskAreaRevisionTests(unittest.TestCase):
    def test_threat_replace_is_shared_and_preserves_hard_constraints(self):
        _,frm=inputs();original=deepcopy(frm)
        changed=replace_threats(frm,[threat()])
        self.assertEqual(frm,original)
        self.assertEqual(changed['constraints'][:-1],frm['constraints'])
        self.assertEqual(replace_threats(changed,[])['constraints'],frm['constraints'])
        with self.assertRaises(ValueError):replace_threats(frm,[dict(threat(),constraint_id=frm['constraints'][0]['constraint_id'])])
        with self.assertRaises(ValueError):replace_threats(frm,[dict(threat(),type='no_go')])

    def test_edited_snapshot_is_authoritative_for_queue_and_worker(self):
        from workbench_browser import edited_draft
        msg,frm=inputs();msg['tasks'][0]['params']['duration_s']=90
        extra=deepcopy(msg['tasks'][0]);extra.update(task_id='T2',window=dict(start_s=150,end_s=390))
        extra['params']['positions'][0]['point']=[-10,20]
        msg['tasks'].append(extra)
        request=server.validate_config(dict(scenario='interop_hold',map_id='overture_local',
            planner='interop',max_ticks=400,randomize_tasks=False,reseed_on_run=False))
        edit=dict(message=msg,formation=frm,tasks=msg['tasks'],units=frm['formation']['units'],threats=[threat()])
        with patch('interop.urban_maps._map_items',return_value=map_geometry()),patch('interop.urban_maps.apply_map_to_formation',side_effect=lambda f,m:(deepcopy(f),map_geometry())),patch('workbench_browser.configuration',side_effect=AssertionError('Prepared editor snapshots must not reload templates')):
            queued=edited_draft(server,edit,request,prepare=False)
            ready=edited_draft(server,edit,request,prepare=True)
            with tempfile.TemporaryDirectory() as temp:
                out=Path(temp)
                (out/'request.json').write_text(json.dumps(queued['request']),encoding='utf8')
                (out/'desktop_input.json').write_text(json.dumps(queued),encoding='utf8')
                server.run_worker(out)
                report=server.read_json(out/'report.json')
                self.assertTrue(report['all_succeeded'])
                self.assertTrue(report['return_complete'])
                saved=server.read_json(out/'input_message.json')
                self.assertEqual([row['task_id'] for row in saved['tasks']],['T1','T2'])
        self.assertEqual(queued['message']['tasks'],ready['message']['tasks'])
        self.assertEqual(queued['formation']['constraints'],ready['formation']['constraints'])
        self.assertEqual(ready['formation']['constraints'][-1],threat())
        self.assertEqual(ready['message']['tasks'][0]['params']['duration_s'],90)

    def test_threat_edit_resets_active_return_routes_and_keeps_completed_states(self):
        from types import SimpleNamespace
        from workbench_constraints import invalidate_return_routes
        crew=dict(finished=False,plan=object(),agents={},started=2,assembled_event=True)
        completed=dict(status='returned',home=[0,0])
        fleet=SimpleNamespace(return_state={'a':dict(status='returning'),'b':completed},
            platforms={'a':dict(_return_nav=object(),_formation_recovery_path=[[1,0],[0,0]])},
            formation_returns=SimpleNamespace(crews=[crew]))
        invalidate_return_routes(fleet)
        self.assertEqual(fleet.return_state,{'b':completed})
        self.assertIsNone(crew['plan']);self.assertIsNone(crew['started'])
        self.assertFalse(fleet.platforms['a'])

    def test_blocked_goal_uses_clear_access_and_keeps_authored_point(self):
        msg,frm=inputs();msg['tasks'][0]['params']['positions'][0]['point']=[15,0]
        irrelevant=deepcopy(frm['formation']['units'][0])
        from interop.platform_profiles import planning_for
        irrelevant.update(unit_id='FW',robot_id=31,platform_class='PLANE',altitude_m=300,
            speed_mps=planning_for('PLANE')['planning_speed_mps'],capabilities={'RCN':3},position=[-40,30])
        frm['formation']['units'].append(irrelevant)
        original=deepcopy((msg,frm));scene=parse_message(msg,frm)
        plan=Planner(scene).plan();self.assertEqual(len(plan.assignments),1)
        assignment=plan.assignments[0];unit=scene.platforms[0];router=Router(scene,[])
        self.assertNotEqual(assignment.target['point'],[15,0])
        self.assertEqual(next(iter(scene.meta['task_access_points'].values()))['platform_class'],'UGV')
        self.assertTrue(all(router.profile_segment_free(a,b,unit) for a,b in zip(assignment.path,assignment.path[1:])))
        data=to_v2_dict(scene,msg,frm)
        self.assertEqual(data['jobs'][0]['_behavior']['positions'][0]['point'],assignment.target['point'])
        self.assertEqual((msg,frm),original)
        # A later edit to an already legal point clears the derived old seat.
        scene.tasks[0].params['positions'][0]['point']=[-10,0]
        Planner(scene).plan()
        self.assertFalse(scene.meta.get('task_access_points'))

    def test_fully_blocked_required_region_has_explicit_failure(self):
        msg,frm=inputs();task=msg['tasks'][0]
        task['params']['positions'][0]['point']=[15,0]
        task['target']={'defense_area':[[11,-4],[19,-4],[19,4],[11,4]]}
        scene=parse_message(msg,frm);plan=Planner(scene).plan()
        self.assertFalse(plan.assignments)
        self.assertIn('任务允许范围',plan.unassigned[0]['detail'])

    def test_multiple_blocked_posts_get_separate_access_points(self):
        msg,frm=inputs();task=msg['tasks'][0]
        task.update(min_units=2,max_units=2)
        task['params'].update(min_on_post=2,roles=dict(post=2,reserve=0,support=0,relay=0,air=0),
            positions=[dict(id='P1',point=[15,0],facing_deg=0,min_units=1),
                       dict(id='P2',point=[15,0],facing_deg=0,min_units=1)])
        other=deepcopy(frm['formation']['units'][0]);other.update(unit_id='U3',robot_id=3,position=[-40,20])
        frm['formation']['units'].append(other)
        scene=parse_message(msg,frm);plan=Planner(scene).plan()
        self.assertEqual(len(plan.assignments),2,plan.unassigned)
        seats=[row.target['point'] for row in plan.assignments]
        from interop.platform_profiles import envelope_for
        self.assertGreater(math.dist(*seats),2*envelope_for('UGV')['footprint_radius_m'])

    def test_quad_station_moves_continuously_reuses_loop_and_exits(self):
        from behaviors import Behavior
        from behavior_runtime import BehaviorRunner
        from tests.test_formation_motion import scene
        class Probe(Behavior):
            kind='hold'
            def step(self,poses,t,dt):
                self.t=t;self.set_phase('坚守在位' if t<35 else '撤离')
                return dict(targets={'q':[0,0] if t<35 else [40,0]},loiter_radius={'q':20} if t<35 else {},phase=self.phase,done=False)
        nav=scene();b=Probe(dict(job_id='observe',pos=[0,0]),nav,['q'])
        caps={'q':dict(kind='QUAV',can_climb=True,start_z=60)};b.set_platform_caps(caps)
        runner=BehaviorRunner(nav,b,{'q':(0,0,0)},caps=caps,speeds={'q':10},formation=False)
        poses=[]
        for _ in range(34):runner.step();poses.append((runner.agents['q'].x,runner.agents['q'].y,runner.agents['q'].z))
        agent=runner.agents['q'];self.assertGreater(agent.odometer,25)
        self.assertEqual(sum(e['kind']=='task_station_started' for e in runner.events),1)
        self.assertGreater(max(p[2] for p in poses)-min(p[2] for p in poses),.2)
        self.assertLess(max(math.dist(p[:2],(0,0)) for p in poses),20)
        self.assertFalse(any(e['kind']=='motion_constraint_failed' for e in runner.events))
        for _ in range(20):runner.step()
        self.assertIsNone(getattr(agent,'_task_station_loop',None));self.assertGreater(agent.x,30)

    def test_threat_edit_survives_replay_resume_and_reload(self):
        from motion import MOTION_MODEL
        from workbench_replay_editor import SEED_FILE,playback_config,prepare_branch
        msg,frm=inputs();task=msg['tasks'][0];task['params'].update(objective='exposure')
        data=to_v2_dict(parse_message(msg,frm),msg,frm)
        request=server.validate_config(dict(scenario='interop_hold',planner='interop',map_id='overture_local',
            max_ticks=180,avoid=True,behavior=True,objective='exposure',randomize_tasks=False,reseed_on_run=False))
        with tempfile.TemporaryDirectory() as temp:
            out=Path(temp)/'risk-edit';out.mkdir()
            (out/SEED_FILE).write_text(json.dumps(dict(scenario=data,config=request,history=[],motion_model=MOTION_MODEL)),encoding='utf8')
            (out/'request.json').write_text(json.dumps(request),encoding='utf8')
            server.run_worker(out)
            snapshot=playback_config(out,3)
            payload=dict(source_run=out.name,sim_s=3,snapshot_token=snapshot['snapshot_token'],
                tasks=snapshot['message']['tasks'],units=snapshot['formation']['formation']['units'],
                targets=snapshot['targets'],exclude_tasks=[],delete_tasks=[],threats=[threat()])
            revised=prepare_branch(out,payload)
            self.assertEqual(revised['history'][-1]['changes']['threats'],[threat()])
            (out/SEED_FILE).write_text(json.dumps(revised),encoding='utf8');server.run_worker(out)
            reloaded=playback_config(out,4)
            self.assertEqual(reloaded['formation']['constraints'][-1],threat())
            self.assertEqual(reloaded['formation']['constraints'][:-1],frm['constraints'])
            report=server.read_json(out/'report.json')
            events=[json.loads(line) for line in (out/'trace.jsonl').read_text(encoding='utf8').splitlines()]
            self.assertTrue(report['all_succeeded'],[e for e in events if e.get('kind') in ('job_failed','subtask_failed') or e.get('event',{}).get('kind')=='hold_result'])


if __name__=='__main__':unittest.main()
