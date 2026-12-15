"""Progress exposes real planning before a run and its exports finish."""
import json
from pathlib import Path
import tempfile
import threading
from http.client import HTTPConnection
from types import SimpleNamespace
import time
import unittest
from unittest.mock import patch

from interop.message import parse_message
from interop.runtime import InteropPlanner,to_v2_dict,nav_from_scenario
from interop.scheduler import Planner
from run_demo_v2 import simulate
from run_progress import RunProgress
from tests.test_strict_roads import inputs


class RunProgressTests(unittest.TestCase):
    def test_edited_start_queues_preparation_without_synchronous_planning(self):
        import workbench_server as backend
        from workbench_browser import edited_draft
        message,formation=inputs('free')
        config=backend.validate_config(dict(scenario='interop_patrol',max_ticks=10,
                                           randomize_tasks=False,reseed_on_run=False))
        edit=dict(tasks=message['tasks'],units=formation['formation']['units'])
        # Use the fixture's empty map so the city preset cannot adjust its coordinates.
        with patch.object(backend,'interop_inputs_for',return_value=(message,formation)), \
                patch('workbench_patrol_starts.selected_map_scenario',side_effect=lambda scene, map_id: scene), \
                patch('workbench_browser.configuration',side_effect=AssertionError('expensive preview')), \
                patch('workbench_patrol_editor.check_task_drafts',side_effect=AssertionError('duplicate solve')), \
                patch('workbench_patrol_editor.check_initial_geometry'):
            draft=edited_draft(backend,edit,config,prepare=False)
        self.assertEqual(draft['message']['tasks'],edit['tasks'])
        self.assertFalse(draft['request']['randomize_tasks'])
        with tempfile.TemporaryDirectory() as directory, \
                patch.object(backend,'OUTPUTS',Path(directory)), \
                patch('desktop_workflow.validate_draft',return_value=(draft,{})) as validate, \
                patch.object(backend.subprocess,'Popen',return_value=SimpleNamespace(poll=lambda:None, wait=lambda:1)):
            result=backend.Workbench().start(config,desktop_input=draft)
            self.assertEqual(result['state'],'running')
            self.assertFalse(validate.call_args.kwargs['materialize_inputs'])

    def test_http_preview_uses_current_stage_and_progress_clock_keeps_advancing(self):
        import workbench_server as backend
        with tempfile.TemporaryDirectory() as directory:
            out=Path(directory)/'test_run';out.mkdir()
            stage=Path(directory)/'staged';stage.mkdir()
            (out/'planning-preview.html').write_text('old plan',encoding='utf-8')
            (stage/'planning-preview.html').write_text('staged plan',encoding='utf-8')
            (stage/'progress.json').write_text(json.dumps(dict(stage='planning',
                elapsed_s=4,stage_elapsed_s=2,updated_at_s=time.time()-3)),encoding='utf-8')
            app=backend.Workbench();app.current=out.name
            app.process=SimpleNamespace(poll=lambda:None)
            app.pending_replan=(stage,out,b'')
            status=app.status()
            self.assertGreaterEqual(status['progress']['elapsed_s'],7)
            self.assertGreaterEqual(status['progress']['stage_elapsed_s'],5)
            server=backend.LocalServer(('127.0.0.1',0),backend.make_handler(app))
            thread=threading.Thread(target=server.serve_forever,daemon=True);thread.start()
            try:
                connection=HTTPConnection('127.0.0.1',server.server_port)
                connection.request('GET','/api/process/plan-preview?run='+out.name)
                response=connection.getresponse()
                self.assertEqual(response.status,200)
                self.assertEqual(response.read(),b'staged plan')
                self.assertEqual((out/'planning-preview.html').read_text(),'old plan')
                connection.close()
            finally:
                server.shutdown();server.server_close();thread.join()

    def test_worker_core_replay_is_readable_before_detailed_export(self):
        import workbench_server as backend
        from interop.output import write_outputs
        message,formation=inputs('free')
        config=backend.validate_config(dict(scenario='interop_patrol',max_ticks=10,
                                           randomize_tasks=False,reseed_on_run=False))
        draft=dict(request=config,message=message,formation=formation)
        with tempfile.TemporaryDirectory() as directory:
            out=Path(directory)/'progress_test';out.mkdir()
            (out/'request.json').write_text(json.dumps(config),encoding='utf-8')
            # Default startup must materialize the factory input only once.
            inspected=[]
            def export(plan,scene,directory,**kwargs):
                progress=json.loads((out/'progress.json').read_text(encoding='utf-8'))
                self.assertTrue(progress['result_ready'])
                self.assertEqual(progress['stage'],'exporting')
                # A partially written optional file must never prevent replay.
                (out/'execution_plan.json').write_text('{incomplete',encoding='utf-8')
                view=backend.load_run(out.name)
                self.assertTrue(view['report']['exports_pending'])
                self.assertEqual(len(view['replay']['workers']),1)
                self.assertNotIn('execution_plan.json',view['files'])
                inspected.append(True)
                return write_outputs(plan,scene,directory,**kwargs)
            with patch.object(backend,'OUTPUTS',Path(directory)), \
                    patch.object(backend,'interop_inputs_for',return_value=(message,formation)), \
                    patch('desktop_workflow.validate_draft',return_value=(draft,{})) as validate, \
                    patch('interop.output.write_outputs',side_effect=export):
                backend.run_worker(out)
            self.assertEqual(validate.call_count,1)
            self.assertTrue(validate.call_args.kwargs['materialize_inputs'])
            self.assertEqual(json.loads((out/'desktop_input.json').read_text(encoding='utf-8')),draft)
            self.assertTrue(inspected)
            self.assertFalse(json.loads((out/'report.json').read_text(encoding='utf-8'))['exports_pending'])
            self.assertEqual(json.loads((out/'progress.json').read_text(encoding='utf-8'))['stage'],'complete')

    def test_actual_plan_is_published_before_simulation_finishes(self):
        scene=parse_message(*inputs('free'))
        with tempfile.TemporaryDirectory() as directory:
            out=Path(directory);progress=RunProgress(out)
            progress.update('placement')
            planner=InteropPlanner(scene);planner.progress_callback=progress.plan
            observed=[]
            def after(core,fleet,tick):
                progress.tick(core,fleet,tick)
                state=json.loads((out/'progress.json').read_text(encoding='utf-8'))
                observed.append(state)
                self.assertTrue((out/'planning-preview.html').is_file())
                self.assertTrue(state['plan_ready'])
                self.assertFalse(state['result_ready'])
            simulate(to_v2_dict(scene),'normal',4,behavior=True,planner=planner,
                     nav=nav_from_scenario(scene),motion='real',after_tick=after)
            self.assertTrue(observed)
            self.assertEqual(observed[0]['assigned'],1)
            self.assertEqual(observed[0]['stage'],'execution')
            preview=(out/'planning-preview.html').read_text(encoding='utf-8')
            self.assertIn('ground',preview)
            self.assertIn('<polyline',preview)
            self.assertFalse((out/'report.json').exists())

    def test_preview_escapes_labels_and_retains_failed_allocation_count(self):
        scene=parse_message(*inputs('free'));plan=Planner(scene).plan()
        plan.assignments[0].role='<script>alert(1)</script>'
        plan.unassigned.append('missing-slot')
        with tempfile.TemporaryDirectory() as directory:
            out=Path(directory);progress=RunProgress(out)
            progress.plan('execution',plan=plan,scene=scene)
            text=(out/'planning-preview.html').read_text(encoding='utf-8')
            self.assertNotIn('<script>',text)
            self.assertIn('&lt;script&gt;',text)
            state=json.loads((out/'progress.json').read_text(encoding='utf-8'))
            self.assertEqual(state['unassigned'],1)


if __name__=='__main__':unittest.main()
