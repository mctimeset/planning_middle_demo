"""Task references may overlap geometry; actual platform motion remains checked."""
from copy import deepcopy
from dataclasses import replace
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import desktop_workflow
import workbench_server as backend
from interop.message import parse_message
from interop.mesh_maps import validate_positions
from interop.runtime import InteropPlanner,nav_from_scenario,to_v2_dict
from interop.routing import Router,NoRouteError
from interop.scheduler import Planner
from interop.templates import decompose
from run_demo_v2 import simulate
from workbench_live import check_changed_tasks
from workbench_patrol_editor import task_geometry_error,check_task_drafts,_obstacles,check_initial_geometry
from tests.test_interop import message,formation,point_task


def inputs():
    task=point_task(task_type='T-HLD',target={'key_point':[15,0]},required_capabilities={'HLD':1},
        params=dict(duration_s=80,min_on_post=1,hold_criteria='quantity',sensor_radius_m=45,patrol_enabled=False,
            positions=[dict(id='P1',point=[-10,0],facing_deg=0,min_units=1)],
            roles=dict(post=1,reserve=0,support=0,relay=0,air=0),
            enemy_events=[dict(t_s=2,kind='probe',direction='N')],
            counter_attack=dict(authorized=True,max_range_m=80),_workbench_task=True))
    msg=message(tasks=[task]);frm=formation()
    frm['formation']['units']=frm['formation']['units'][:1]
    frm['formation']['units'][0].update(position={'x':-40,'y':0},capabilities={'HLD':3},speed_mps=3)
    frm['meta'].update(map_id='overture_local',map_scene_bounds=[-100,-100,100,100],
        enforce_platform_profiles=True,enforce_air_turns=True,motion_model='acceleration_limited')
    frm['meta']['map_geometry_snapshot']=map_geometry()
    return msg,frm


def map_geometry():
    return dict(id='overture_local',label='overlap regression map',bounds=[-100,-100,100,100],
        buildings=[],roadside_obstacles=[],roads=[],parks=[],landmarks=[],
        obstacles=[dict(id='BLOCK',polygon=[[10,-5],[20,-5],[20,5],[10,5]])])


class EditorObstaclePositionsTests(unittest.TestCase):
    def setUp(self):
        geometry=map_geometry()
        adapters=[patch('interop.urban_maps._map_items',return_value=geometry),
            patch('interop.urban_maps.apply_map_to_formation',
                  side_effect=lambda formation,map_id:(deepcopy(formation),deepcopy(geometry)))]
        for adapter in adapters:
            adapter.start();self.addCleanup(adapter.stop)
    def test_reference_overlap_does_not_mutate_or_block_validation(self):
        msg,frm=inputs();scene=parse_message(msg,frm);before=deepcopy(scene)
        validate_positions(scene)
        self.assertEqual(task_geometry_error(scene.tasks[0],scene,_obstacles(scene)),'')
        check_task_drafts(scene)
        check_changed_tasks(scene,decompose(scene),{'T1'},{},0,'timeliness')
        self.assertEqual(scene,before)
        self.assertEqual(len(Planner(scene).plan().assignments),1)

    def test_platform_overlap_and_swept_body_collision_remain_blocked(self):
        msg,frm=inputs();scene=parse_message(msg,frm);unit=scene.platforms[0]
        unit.position=(15,0)
        with self.assertRaisesRegex(ValueError,'平台.*障碍|平台.*净空'):validate_positions(scene)
        from motion_contract import envelope
        # Keep the centre just outside the wall with an overlapping footprint.
        unit.position=(10 - envelope(unit)['footprint_radius_m'] + 0.1, 0)
        with self.assertRaisesRegex(ValueError,'平台.*净空'):validate_positions(scene)
        unit.position=(-40,0);router=Router(scene,[])
        self.assertFalse(router.profile_segment_free((0,0),(30,0),unit))
        with self.assertRaises(NoRouteError):router.route((-40,0),(15,0),platform=unit)
        route=router.route((-40,0),(30,0),platform=unit)
        self.assertGreater(route.length_m,70)
        self.assertTrue(all(router.profile_segment_free(a,b,unit) for a,b in zip(route.path,route.path[1:])))

    def test_task_bounds_and_structural_checks_remain_blocking(self):
        msg,frm=inputs();msg['tasks'][0]['target']['key_point']=[101,0]
        with self.assertRaisesRegex(ValueError,'地图运行区'):validate_positions(parse_message(msg,frm))
        msg,frm=inputs();msg['tasks'][0]['params']['min_on_post']=0
        with self.assertRaisesRegex(ValueError,'最少在岗'):check_task_drafts(parse_message(msg,frm))

    def test_recommendation_can_still_require_free_space(self):
        msg,frm=inputs();s=parse_message(msg,frm)
        self.assertTrue(task_geometry_error(s.tasks[0],s,_obstacles(s),check_obstacles=True))


    def test_new_edit_save_reopen_and_replan_preserve_overlapping_reference(self):
        from workbench_browser import configuration,edited_draft
        msg,frm=inputs()
        request=backend.validate_config(dict(scenario='interop_hold',planner='interop',map_id='overture_local',
            max_ticks=180,avoid=True,behavior=True,randomize_tasks=False,reseed_on_run=False))
        original=deepcopy((msg,frm))
        draft,_=desktop_workflow.validate_draft(backend,dict(request=request,message=msg,formation=frm))
        self.assertEqual((msg,frm),original)
        with tempfile.TemporaryDirectory() as temp,patch.object(backend,'OUTPUTS',Path(temp)):
            def run(name,value):
                folder=Path(temp)/name;folder.mkdir()
                for filename,data in [('request.json',request),('desktop_input.json',value)]:
                    (folder/filename).write_text(json.dumps(data),encoding='utf8')
                backend.run_worker(folder)
                report=backend.read_json(folder/'report.json')
                self.assertTrue(report['all_succeeded'],report.get('jobs'))
                self.assertTrue(report['return_complete'])
                return folder
            first=run('new-overlap',draft)
            frozen={f.name:f.read_bytes() for f in first.iterdir() if f.is_file()}
            opened=configuration(backend,'interop_hold',first.name)
            self.assertEqual(opened['message']['tasks'],msg['tasks'])
            tasks=deepcopy(opened['message']['tasks'])
            tasks[0]['target']['key_point']=[16,1]
            tasks[0]['params']['duration_s']=90
            edit=dict(source_run=first.name,tasks=tasks,units=opened['formation']['formation']['units'])
            # Both the queue path and fully materialized path use the same rule.
            queued=edited_draft(backend,edit,request,prepare=False)
            saved=edited_draft(backend,edit,request,prepare=True)
            self.assertEqual(queued['message']['tasks'],tasks)
            second=run('saved-overlap',saved)
            reopened=configuration(backend,'interop_hold',second.name)
            self.assertEqual(reopened['message']['tasks'],tasks)
            self.assertEqual(reopened['formation']['constraints'],frm['constraints'])
            self.assertEqual(frozen,{f.name:f.read_bytes() for f in first.iterdir() if f.is_file()})

    def test_paused_playback_can_edit_overlap_and_reopen_the_applied_revision(self):
        from motion import MOTION_MODEL
        from workbench_replay_editor import SEED_FILE,playback_config,prepare_branch
        msg,frm=inputs();scene=parse_message(msg,frm);data=to_v2_dict(scene,msg,frm)
        request=backend.validate_config(dict(scenario='interop_hold',planner='interop',map_id='overture_local',
            max_ticks=180,avoid=True,behavior=True,randomize_tasks=False,reseed_on_run=False))
        with tempfile.TemporaryDirectory() as temp,patch.object(backend,'OUTPUTS',Path(temp)):
            folder=Path(temp)/'resume-overlap';folder.mkdir()
            seed=dict(scenario=data,config=request,history=[],motion_model=MOTION_MODEL)
            (folder/SEED_FILE).write_text(json.dumps(seed),encoding='utf8')
            (folder/'request.json').write_text(json.dumps(request),encoding='utf8')
            backend.run_worker(folder)
            snap=playback_config(folder,3)
            tasks=deepcopy(snap['message']['tasks']);tasks[0]['target']['key_point']=[17,1]
            payload=dict(source_run=folder.name,sim_s=snap['sim_s'],snapshot_token=snap['snapshot_token'],
                tasks=tasks,units=snap['formation']['formation']['units'],targets=snap['targets'],
                exclude_tasks=[],delete_tasks=[])
            revised=prepare_branch(folder,payload)
            (folder/SEED_FILE).write_text(json.dumps(revised),encoding='utf8')
            backend.run_worker(folder)
            report=backend.read_json(folder/'report.json')
            self.assertTrue(report['all_succeeded'],report.get('jobs'))
            again=playback_config(folder,4)
            self.assertEqual(again['message']['tasks'][0]['target'],tasks[0]['target'])
            self.assertEqual(again['formation']['constraints'],frm['constraints'])


    def test_overlapping_area_corner_uses_actual_patrol_destinations(self):
        msg,frm=inputs();frm['formation']['units'][0]['capabilities']={'PTL':3}
        msg['tasks']=[point_task(task_type='T-PTL',target={'patrol_area':[[15,0],[65,0],[65,50],[15,50]]},
            params=dict(duration_s=20,cycles=1,patrol_lane_inset_m=12,_workbench_task=True))]
        scene=parse_message(msg,frm);before=deepcopy(scene)
        validate_positions(scene)
        check_task_drafts(scene)
        check_changed_tasks(scene,decompose(scene),{'T1'},{},0,'timeliness')
        self.assertEqual(scene,before)
        self.assertEqual(len(Planner(scene).plan().assignments),1)

    def test_blocked_post_derives_a_clear_approach_without_changing_input(self):
        msg,frm=inputs();msg['tasks'][0]['params']['positions'][0]['point']=[15,0]
        scene=parse_message(msg,frm)
        validate_positions(scene) # Editable reference geometry is retained.
        original=deepcopy((msg,frm))
        plan=Planner(scene).plan()
        self.assertEqual(len(plan.assignments),1)
        self.assertNotEqual(plan.assignments[0].target['point'],[15,0])
        router=Router(scene,[]);unit=scene.platforms[0]
        self.assertTrue(all(router.profile_segment_free(a,b,unit) for a,b in zip(plan.assignments[0].path,plan.assignments[0].path[1:])))
        check_task_drafts(scene)
        self.assertEqual((msg,frm),original)


if __name__=='__main__':unittest.main()
