"""Local receiver compatibility and saved editor data for the main migration."""
from copy import deepcopy
import json,sys,tempfile,time,unittest
from pathlib import Path
from unittest.mock import patch
import workbench_server as server
from interop.message import parse_message
from interop.runtime import to_v2_dict
from interop.demo_defaults import _scale_task_geometry
from interop.random_tasks import _translate_task
from workbench_recon_starts import prepare_recon_starts, ReconStartSpace
from tests.test_recon_start_placement import inputs
from tests.test_interop import point_task

class MainFeatureIntegrationTests(unittest.TestCase):
    def test_named_generated_starts_keep_preferences_world_z_and_region(self):
        msg,frm=inputs(generated=True);task=msg['tasks'][0]
        starts={u['unit_id']:list(p)+[6.25] for u,p in zip(frm['formation']['units'],task['params'].pop('search_points'))}
        task['params'].pop('_auto_search_points');task['params'].update(search_starts=starts,_auto_search_starts=deepcopy(starts))
        original=deepcopy(msg);fixed=prepare_recon_starts(msg,frm,'source')
        after=fixed['tasks'][0];self.assertEqual(msg,original);self.assertEqual(after['target'],task['target'])
        self.assertEqual(list(after['params']['search_starts']),list(starts));self.assertNotIn('search_points',after['params'])
        self.assertTrue(all(p[2]==6.25 for p in after['params']['search_starts'].values()))
        self.assertNotEqual(after['params']['search_starts'],starts)
        data=to_v2_dict(parse_message(fixed,frm));self.assertEqual(len(data['jobs'][0]['_behavior']['search_starts']),4)
        stale=deepcopy(msg);stale['tasks'][0]['params']['_auto_search_starts']['U1']=[0,0,6.25]
        with self.assertRaises(ValueError):prepare_recon_starts(stale,frm,'source')

    def test_generated_marker_tracks_authored_geometry_operations(self):
        msg,frm=inputs(generated=True);task=msg['tasks'][0]
        _translate_task(task,3,2);self.assertEqual(task['params']['_auto_search_points'],task['params']['search_points'])
        _scale_task_geometry(task,[0,0],.8);self.assertEqual(task['params']['_auto_search_points'],task['params']['search_points'])
        task['params']['search_points'][0][0]+=1
        _translate_task(task,2,2);self.assertNotEqual(task['params']['_auto_search_points'],task['params']['search_points'])

    def test_saved_region_and_sensor_parameters_reload_and_replan(self):
        msg,frm=inputs(generated=True);added=msg['tasks'][0];added['task_id']='NEW'
        original=point_task(task_id='EXISTING',target={'point':[-30,-30]},params={'duration_s':8,'objective':'energy'},window={'start_s':0,'end_s':300})
        added['window']['end_s']=300;added['params'].update(objective='exposure',sensor_radius_by_class_m=dict(UGV=19.25,TANK=20.5,PLANE=80,QUAV=60.5))
        msg['tasks']=[original,added];before=deepcopy(original)
        frm['formation']['units'][0]['sensor']=dict(type='eo',range_m=4321.25,fov_deg=60,resolution_m=.3)
        request=dict(scenario='zkk_task',map_id='source',planner='interop',mode='normal',motion='real',avoid=True,behavior=True,max_ticks=300,randomize_tasks=False,live=False)
        with tempfile.TemporaryDirectory() as folder,patch.object(server,'OUTPUTS',Path(folder)):
            app=server.Workbench();result=app.start(request,desktop_input=dict(request=request,message=msg,formation=frm))
            try:
                app.process.wait(timeout=45);root=Path(folder)/result['id']
                self.assertEqual(app.process.returncode,0,(root/'worker.log').read_text(encoding='utf8'))
                saved=json.loads((root/'input_message.json').read_text(encoding='utf8'));forms=json.loads((root/'input_formation.json').read_text(encoding='utf8'))
                self.assertEqual(saved['tasks'][0],before)
                self.assertEqual(saved['tasks'][1]['target'],added['target'])
                self.assertEqual(saved['tasks'][1]['params']['sensor_radius_by_class_m'],added['params']['sensor_radius_by_class_m'])
                self.assertEqual(forms['formation']['units'][0]['sensor']['range_m'],4321.25)
                from desktop_workflow import get_config
                reopened=get_config(server,run_id=result['id'])['draft']
                self.assertEqual(reopened['message']['tasks'][1]['params']['sensor_radius_by_class_m'],added['params']['sensor_radius_by_class_m'])
                from interop.scheduler import Planner
                plan=Planner(parse_message(saved,forms)).plan();self.assertFalse(plan.unassigned)
                self.assertEqual(plan.objective_metrics['task_objectives'],{'EXISTING':'energy','NEW':'exposure'})
            finally:
                if app.process.poll() is None:app.process.kill();app.process.wait()

if __name__=='__main__':unittest.main()
