"""Objective/configuration contracts and compatibility with current geometry."""
import json,math,unittest
from copy import deepcopy
from types import SimpleNamespace as NS
try:
    from .test_interop import formation,message,point_task
    from .test_task_objectives import _task,_scenario,_assignment
except ImportError:
    from test_interop import formation,message,point_task
    from test_task_objectives import _task,_scenario,_assignment
from interop.cost import CostModel,TASK_WEIGHT_PRESETS
from interop.message import parse_message
from interop.scheduler import Planner
from interop.task_evidence import execution_task_metrics
import workbench_server as backend

class ObjectiveMigrationTests(unittest.TestCase):
    def test_modes_and_aliases(self):
        s=parse_message(message(tasks=[point_task()]),formation())
        for objective in ('timeliness','energy','exposure','makespan','auto','task_auto','dispersion','balanced'):
            p=Planner(deepcopy(s),objective=objective).plan()
            self.assertTrue(p.assignments)
            self.assertIn('task_metrics',p.objective_metrics)
            self.assertTrue(math.isfinite(p.objective_metrics['scenario_score']))

    def test_return_energy_and_time_fields(self):
        s=parse_message(message(tasks=[point_task()]),formation())
        p=Planner(s,objective='energy').plan();a=p.assignments[0];unit=next(v for v in s.platforms if v.unit_id==a.unit_id)
        self.assertGreater(a.return_path_length_m,0)
        self.assertAlmostEqual(a.energy,CostModel(s).energy(unit,a.path_length_m+a.return_path_length_m,a.end_s-a.start_s))
        row=a.to_dict();self.assertAlmostEqual(row['end_s'],row['departure_s']+row['travel_s']+row['work_s'],places=2)

    def test_weights_roundtrip_and_document_presets(self):
        t=point_task(params={'duration_s':20,'objective_weights':dict(zip(('time','energy','exposure','asl','rcn','sec','ptl','hld'),TASK_WEIGHT_PRESETS['T-PTL']))})
        msg=message(tasks=[t]);s=parse_message(json.loads(json.dumps(msg)),formation())
        for mode in ('timeliness','energy','exposure'):
            self.assertEqual(CostModel(s,mode).row_for('T1'),TASK_WEIGHT_PRESETS['T-PTL'])
        from workbench_task_editor import editor_task_types
        catalog=editor_task_types()
        self.assertEqual(catalog['T-PTL']['defaults']['min_units'],3)
        self.assertEqual(catalog['T-SEC']['defaults']['min_units'],6)
        self.assertEqual(catalog['T-RCN']['objective_document_weights']['rcn'],.6)

    def test_invalid_weights_rejected(self):
        for weights in ([float('nan'),0,0,0,0,0,1,0],[.8,0,0,0,0,0,.2,0],[0,0,0,.6,0,0,.4,0]):
            with self.subTest(weights=weights),self.assertRaises(ValueError):
                CostModel(_scenario([_task(params={'objective_weights':weights})]))

    def test_asl_uses_execution_speed(self):
        model=CostModel(_scenario([_task(task_type='T-ASL')]))
        value=model.task_metric('T-ASL',[_assignment(path_length_m=400,end=100)],'T1',{'achieved':True,'execution_speed_mps':8})
        self.assertEqual(value['raw'],1)

    def test_recon_coverage_clock_and_failed_evidence(self):
        s=_scenario([_task(task_type='T-RCN')]);audit=[{'kind':'job_dispatched','job_id':'T1','sim_s':20},
            {'kind':'behavior_event','sim_s':120,'event':{'job_id':'T1','kind':'report_sent','t':100,'coverage_reached_at_s':60}}]
        result=execution_task_metrics(s,audit,[dict(parent_task_id='T1',start_s=20,end_s=120)])
        self.assertEqual(result['T1']['detail']['coverage_time_s'],60)
        self.assertEqual(result['T1']['raw'],.3)
        self.assertTrue(CostModel(s).task_metric('T-RCN',[_assignment()],'T1',{'coverage_reached':False})['failed'])

    def test_document_examples_and_component_failure(self):
        s=_scenario([_task()]);model=CostModel(s)
        metrics=model.metrics([_assignment(energy=3100)])
        self.assertFalse(metrics['objective_eligible']);self.assertEqual(metrics['failed_tasks'],['T1'])

    def test_continuous_patrol_uses_actual_samples_without_checkpoint_events(self):
        points=[[0,0],[40,0],[40,40],[0,40]]
        task=_task(target={'patrol_area':points},params={'cycles':1,'follow_boundary':True,'checkpoints':points})
        audit=[dict(kind='behavior_event',sim_s=10,event=dict(kind='behavior_samples',job_id='T1',
            samples=[dict(phase='巡逻',agents={'a':[0,0,0,0]}),dict(phase='巡逻',agents={'a':[40,0,0,0]})]))]
        value=execution_task_metrics(_scenario([task]),audit,[dict(parent_task_id='T1',start_s=0,end_s=100)])['T1']
        self.assertEqual(value['raw'],.5);self.assertTrue(value['execution_evidence'])

    def test_changed_weights_are_used_by_candidate_routing(self):
        t=point_task(params={'duration_s':20,'objective_weights':dict(time=.05,energy=.05,exposure=.2,ptl=.7)})
        s=parse_message(message(tasks=[t]),formation());planner=Planner(s,objective='energy');planner.plan()
        self.assertAlmostEqual(planner.router.risk_weight,.2)

    def test_compare_current_draft_uses_selected_roster_and_custom_weights(self):
        from unittest.mock import patch
        msg=message(tasks=[point_task()]);frm=formation();frm['formation']['units']=frm['formation']['units'][:1]
        draft=dict(request={'scenario':'interop_patrol','map_id':'source'},message=msg,formation=frm)
        with patch('desktop_workflow.validate_draft',return_value=(draft,{})),patch.object(backend,'interop_inputs_for',return_value=(msg,frm)):
            r=backend.compare_objectives('interop_patrol',map_id='source',desktop_input=draft)
        self.assertEqual(r['objectives'],['timeliness','energy','exposure'])
        self.assertEqual(len(r['results']),3)
        self.assertTrue(all(x['assigned']==1 for x in r['results']))

if __name__=='__main__':unittest.main()
