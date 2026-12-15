import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from interop.replan_resolution import replan_resolution, display_report, resolution_text
from workbench_records import run_record, platform_specs, stamp
import workbench_server as server


class DisplayRecordTests(unittest.TestCase):
    def test_conflict_states_and_replan_budget(self):
        initial=dict(kind='plan_emitted',sim_s=0,plan_id=0,triggers=['首次规划:首次规划'])
        self.assertEqual(resolution_text(replan_resolution([initial],20,8)),'无冲突')
        self.assertEqual(resolution_text(None),'指标尚未生成')
        self.assertEqual(resolution_text(replan_resolution([],0)),'指标尚未生成')
        trigger=dict(kind='member_lost',sim_s=1)
        pending=replan_resolution([initial,trigger],30,8)
        self.assertEqual((pending['total'],pending['insufficient']),(0,1))
        self.assertEqual(resolution_text(pending),'待观察')
        late=replan_resolution([initial,trigger,dict(kind='plan_emitted',sim_s=170,plan_id=1)],180,8)
        self.assertEqual((late['total'],late['resolved'],late['expired']),(1,0,1))
        periodic=replan_resolution([initial,dict(kind='plan_emitted',sim_s=8,plan_id=1,triggers=['定时规划'])],8,8)
        self.assertEqual((periodic['total'],periodic['resolved'],periodic['replans']),(1,1,1))
        resumed=replan_resolution([dict(initial,sim_s=5),dict(initial,sim_s=8,plan_id=1)],8,8)
        self.assertEqual((resumed['total'],resumed['replans']),(1,1))
        original={'timing_resolution':{'metric':'config_subtask_switch_rate_20'},'simulated_until_s':8}
        adapted=display_report(original,[initial],8)
        self.assertEqual(original['timing_resolution']['metric'],'config_subtask_switch_rate_20')
        self.assertIn('config_switch_resolution',adapted)

    def seed(self,root,name,task,kind='recon',status='succeeded'):
        out=root/name;out.mkdir()
        values={'report.json':dict(done=int(status=='succeeded'),motion='real',settled=status=='succeeded',
                    jobs=[dict(job_id=task,jtype=kind,status=status)],simulated_until_s=9),
                'scenario.json':dict(jobs=[dict(job_id=task,_task_type='T-RCN')]),
                'manifest.json':dict(generated_at='2026-12-05T12:00:00+08:00',workbench_config={'scenario':'interop_patrol'})}
        for name,data in values.items():(out/name).write_text(json.dumps(data),encoding='utf8')
        (out/'trace.jsonl').write_text(json.dumps(dict(kind='job_dispatched',sim_s=2,job_id=task))+'\n'+
            json.dumps(dict(kind='job_succeeded',sim_s=9,job_id=task)),encoding='utf8')
        return out

    def test_desktop_snapshot_is_only_read_as_fallback(self):
        with tempfile.TemporaryDirectory() as tmp:
            out = self.seed(Path(tmp), 'history', 'A')
            def message(name):
                return dict(tasks=[dict(task_id='A', name=name)])
            desktop = out / 'desktop_input.json'
            desktop.write_text(json.dumps(dict(message=message('desktop'))), encoding='utf8')
            self.assertEqual(run_record(out)['tasks'][0]['name'], 'desktop')
            scenario = dict(_meta=dict(interop=dict(message=message('current'))))
            from workbench_records import read
            with patch('workbench_records.read', wraps=read) as reader:
                self.assertEqual(run_record(out, scenario=scenario)['tasks'][0]['name'], 'current')
                self.assertNotIn(desktop, [call.args[0] for call in reader.call_args_list])

    def test_history_uses_task_identity_and_real_timestamps(self):
        with tempfile.TemporaryDirectory() as tmp:
            out=self.seed(Path(tmp),'workbench_20261205_093000_100000','REAL-TASK')
            record=run_record(out)
            self.assertEqual(record['title'],'REAL-TASK · 协同侦察')
            self.assertEqual(record['created_at_source'],'run_id')
            self.assertIsNone(record['started_at'])
            self.assertIsNone(record['finished_at'])
            self.assertEqual((record['tasks'][0]['dispatched_s'],record['tasks'][0]['finished_s']),(2,9))
            stamp(out,created_at='2026-12-05T09:30:00+08:00',started_at='2026-12-05T09:30:01+08:00',
                finished_at='2026-12-05T09:31:00+08:00',state='complete')
            self.assertEqual(run_record(out),run_record(out))
            self.assertEqual(run_record(out)['started_at'],'2026-12-05T09:30:01+08:00')
            self.assertNotEqual(run_record(out)['finished_at'],record['report_generated_at'])

    def test_undispatched_blocked_task_keeps_deadline_and_reason(self):
        with tempfile.TemporaryDirectory() as tmp:
            out=Path(tmp)/'workbench_20261214_093844_000000';out.mkdir()
            report=dict(done=0,settled=False,limit_reached=True,simulated_until_s=3599,
                jobs=[dict(job_id='PARTIAL',jtype='blockade',status='failed',progress=1152,work=1152),
                      dict(job_id='BLOCKED',jtype='hold',status='failed',progress=0,work=900)],
                waves=[dict(wave=1,task_ids=['BLOCKED'],state='blocked',
                            reason='前置任务未成功: PARTIAL')])
            scenario=dict(jobs=[dict(job_id='PARTIAL',_task_type='T-SEC'),
                                dict(job_id='BLOCKED',_task_type='T-HLD')])
            (out/'report.json').write_text(json.dumps(report),encoding='utf8')
            (out/'scenario.json').write_text(json.dumps(scenario),encoding='utf8')
            (out/'trace.jsonl').write_text('\n'.join(json.dumps(row) for row in [
                dict(kind='job_dispatched',sim_s=0,job_id='PARTIAL'),
                dict(kind='job_failed',sim_s=430,job_id='PARTIAL',
                     cause='terminal_result',note='漏控率=0.5（要求 0.0）'),
                dict(kind='job_failed',sim_s=1801,job_id='BLOCKED',
                     cause='deadline_expired')]),encoding='utf8')
            record=run_record(out)
            partial,blocked=record['tasks']
            self.assertEqual(record['state'],'limited')
            self.assertTrue(partial['dispatched'])
            self.assertEqual((partial['dispatched_s'],partial['finished_s'],partial['terminal_s']),
                             (0,430,430))
            self.assertEqual(partial['failure_note'],'漏控率=0.5（要求 0.0）')
            self.assertFalse(blocked['dispatched'])
            self.assertIsNone(blocked['finished_s'])
            self.assertEqual(blocked['terminal_s'],1801)
            self.assertEqual(blocked['failure_cause'],'deadline_expired')
            self.assertEqual((blocked['wave_state'],blocked['wave_reason']),
                             ('blocked','前置任务未成功: PARTIAL'))

    def test_catalog_deduplicates_same_ids_and_matches_loader(self):
        with tempfile.TemporaryDirectory() as tmp:
            a=Path(tmp)/'primary';b=Path(tmp)/'legacy';a.mkdir();b.mkdir()
            self.seed(a,'workbench_20261205_093000_100000','PRIMARY')
            self.seed(b,'workbench_20261205_093000_100000','LEGACY')
            self.seed(a,'workbench_20261205_100000_100000','NEWEST')
            with patch.object(server,'run_roots',return_value=[a,b]):
                catalog=server.Workbench().catalog()
                self.assertEqual(len(catalog['runs']),2)
                self.assertEqual(catalog['default_run'],'workbench_20261205_100000_100000')
                row=catalog['runs'][1]
                self.assertEqual(row['record']['tasks'][0]['task_id'],'PRIMARY')
                self.assertEqual(server.run_path(row['id']).parent,a)

    def test_malformed_history_does_not_hide_other_runs(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            broken = self.seed(root, 'broken', 'A')
            (broken / 'report.json').write_text('[1]', encoding='utf8')
            old = self.seed(root, 'old', 'B')
            stamp(old, created_at=123)
            newest = self.seed(root, 'workbench_20261205_093000_100000', 'C')
            with patch.object(server, 'run_roots', return_value=[root]), \
                    self.assertLogs(server.__name__, level='WARNING') as logs:
                catalog = server.Workbench().catalog()
            self.assertIn('broken', logs.output[0])
            self.assertEqual([r['id'] for r in catalog['runs']], [newest.name, old.name])

    def test_missing_running_and_mismatched_records(self):
        with tempfile.TemporaryDirectory() as tmp:
            out=self.seed(Path(tmp),'partial','P',status='running')
            self.assertEqual(run_record(out)['state'],'incomplete')
            self.assertEqual(run_record(out,process=dict(id='partial',state='running'))['state'],'running')
            report=json.loads((out/'report.json').read_text());report['run_id']='OTHER'
            record=run_record(out,report=report)
            self.assertFalse(record['available']);self.assertEqual(record['state'],'mismatch')

    def test_four_platform_snapshots_preserve_overrides_and_precision(self):
        scene={'platforms':[dict(robot_no=no,_platform_class=kind) for no,kind in [(1,'UGV'),(21,'TANK'),(31,'PLANE'),(41,'QUAV')]]}
        specs=platform_specs(scene)
        self.assertEqual(len(specs),4)
        for spec in specs.values():
            self.assertGreater(spec['motion']['max_speed_mps'],0)
            self.assertGreater(spec['motion']['envelope']['footprint_radius_m'],0)
            self.assertTrue(spec['model'])
        scene['platforms'][0]['_motion']={'max_speed_mps':1.23456789}
        scene['platforms'][0]['_sensor']={'range_m':123.456789}
        updated=platform_specs(scene)
        self.assertEqual(updated['1']['motion']['max_speed_mps'],1.23456789)
        self.assertEqual(updated['1']['sensor']['range_m'],123.456789)
        self.assertEqual(updated['21'],specs['21'])


if __name__=='__main__':unittest.main()
