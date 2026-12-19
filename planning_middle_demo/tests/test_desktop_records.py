import hashlib
import json
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch
import desktop_workflow as workflow
import workbench_server as backend

class DesktopRecordTests(unittest.TestCase):
    def setUp(self):
        original = backend.validate_config
        patcher = patch.object(backend, 'validate_config',
            lambda payload: original(dict(payload or {}, randomize_tasks=False)))
        patcher.start()
        self.addCleanup(patcher.stop)

    def test_record_delete_restore_preserves_exact_bytes_and_excludes_catalog(self):
        with tempfile.TemporaryDirectory() as directory, patch.object(backend,'OUTPUTS',Path(directory)/'outputs'):
            root=backend.OUTPUTS;run=root/'workbench_test';run.mkdir(parents=True)
            content=b'{"original":true}';(run/'manifest.json').write_bytes(content)
            app=backend.Workbench()
            result=workflow.move_record(backend,app,{'id':run.name})
            self.assertFalse(run.exists())
            self.assertEqual(Path(result['directory']).parent, Path(directory).resolve()/'workbench_data'/'deleted_runs')
            self.assertEqual(list(root.iterdir()), [])
            self.assertEqual((Path(result['directory'])/'manifest.json').read_bytes(),content)
            self.assertNotIn(run.name,[p.parent.name for p in root.glob('*/manifest.json')])
            workflow.move_record(backend,app,{'token':result['token']},restore=True)
            self.assertEqual((run/'manifest.json').read_bytes(),content)

    def test_running_record_and_traversal_cannot_be_deleted(self):
        with tempfile.TemporaryDirectory() as directory,patch.object(backend,'OUTPUTS',Path(directory)/'outputs'):
            run=backend.OUTPUTS/'workbench_running';run.mkdir(parents=True)
            app=backend.Workbench();app.current=run.name
            class Running:
                def poll(self):return None
            app.process=Running()
            with self.assertRaises(RuntimeError):workflow.move_record(backend,app,{'id':run.name})
            self.assertTrue(run.exists())
            for operation,payload in [(False,{'id':'../escape'}),(True,{'token':'../escape'})]:
                with self.assertRaises(ValueError):workflow.move_record(backend,app,payload,restore=operation)

    def test_restore_cannot_overwrite_another_record(self):
        with tempfile.TemporaryDirectory() as directory,patch.object(backend,'OUTPUTS',Path(directory)/'outputs'):
            run=backend.OUTPUTS/'workbench_test';run.mkdir(parents=True);app=backend.Workbench()
            result=workflow.move_record(backend,app,{'id':run.name});run.mkdir()
            with self.assertRaises(ValueError):workflow.move_record(backend,app,{'token':result['token']},restore=True)
            self.assertTrue(Path(result['directory']).exists())

    def test_only_exact_old_recon_preset_is_refreshed_and_objective_survives(self):
        # Frozen shipped bytes are independent of changing current examples.
        current=workflow.get_config(backend,'interop_recon')['draft']
        old=json.loads(json.dumps(current))
        fixture=Path(__file__).parent/'fixtures/legacy_recon'
        old['message']=json.loads((fixture/'crossroad_recon.message.json').read_text(encoding='utf-8-sig'))
        old['formation']=json.loads((fixture/'crossroad_recon.formation.json').read_text(encoding='utf-8-sig'))
        old['request']['objective']='exposure'
        before=json.dumps(old,sort_keys=True)
        refreshed=workflow.refresh_legacy_preset(backend,old)
        self.assertTrue(refreshed['refreshed'])
        self.assertEqual(refreshed['draft']['message'],current['message'])
        self.assertEqual(refreshed['draft']['request']['objective'],'exposure')
        self.assertEqual(json.dumps(old,sort_keys=True),before)
        custom_payload=json.loads(json.dumps(current))
        custom_payload['message']['message_id']='USER-CUSTOM-AREA'
        custom=workflow.refresh_legacy_preset(backend,custom_payload)
        self.assertFalse(custom['refreshed'])
        self.assertEqual(custom['draft']['message'],custom_payload['message'])
