"""A live run must release the workbench after normal or requested termination."""
import json
from http.client import HTTPConnection
from pathlib import Path
import subprocess
import sys
import tempfile
import threading
import time
import unittest
from unittest.mock import patch

import workbench_server as server
from tests.test_dynamic_resume import seed_bundle,write
from chain_trace import verify_chain
from run_demo_v2 import (_expire_stalled_returns,
                         _return_remaining_distance, simulate)


class LiveLifecycleTests(unittest.TestCase):
    def test_terminal_return_watch_marks_a_frozen_pair_as_failed(self):
        class Fleet:
            return_state = {
                'rover_23': dict(status='returning', stage='yield_hold',
                                 yield_for='rover_26'),
                'rover_26': dict(status='returning', stage='yield_hold',
                                 yield_for='rover_23'),
                'rover_12': dict(status='returned'),
            }
            platforms = {
                'rover_23': dict(pos=[-206.957854, -89.234099], z=0.0),
                'rover_26': dict(pos=[-173.346543, -83.711724], z=0.0),
                'rover_12': dict(pos=[-127.577351, -200.243433], z=0.0),
            }
            home = {
                'rover_23': (-195.8713, -93.8263),
                'rover_26': (-108.5423, -226.9533),
            }

        class Core:
            audit = []

        fleet, core = Fleet(), Core()
        self.assertGreater(_return_remaining_distance(fleet), 0)
        failed = _expire_stalled_returns(core, fleet, 2144)
        self.assertEqual(failed, ['rover_23', 'rover_26'])
        self.assertTrue(all(fleet.return_state[pid]['status'] == 'failed'
                            for pid in failed))
        self.assertEqual(fleet.return_state['rover_12']['status'], 'returned')
        self.assertEqual([row['event']['reason'] for row in core.audit],
                         ['return_no_progress_timeout'] * 2)

    def test_stalled_returns_stop_before_the_tick_limit(self):
        seed = seed_bundle()
        held = []

        def freeze_returns(core, fleet, now):
            if now:
                return
            for job in core.jobs.values():
                job.status = 'failed'
            pid = next(iter(core.platforms))
            held.append(pid)
            fleet.home = {pid: (0.0, 0.0)}
            fleet.platforms[pid] = dict(
                pos=[0.0, 0.0], z=0.0, yaw=0.0, battery=1.0,
                active=False, dead=False)
            fleet.return_state[pid] = dict(
                status='returning', stage='yield_hold')

        report, audit = simulate(
            seed['scenario'], max_ticks=1000,
            after_tick=freeze_returns)
        self.assertEqual(report['simulated_until_s'], 121)
        self.assertLess(report['simulated_until_s'], report['max_ticks'])
        self.assertEqual(report['termination_reason'], 'return_stalled')
        self.assertFalse(report['limit_reached'])
        self.assertEqual(report['returns'][held[0]]['status'], 'failed')
        self.assertTrue(any(
            row.get('kind') == 'behavior_event'
            and row.get('event', {}).get('kind') == 'return_failed'
            and row['event'].get('pid') == held[0]
            for row in audit))

    def test_oscillating_return_without_getting_closer_stops_early(self):
        seed = seed_bundle()
        held = []

        def oscillate_return(core, fleet, now):
            if not now:
                for job in core.jobs.values():
                    job.status = 'failed'
                pid = next(iter(core.platforms))
                held.append(pid)
                fleet.home = {pid: (10.0, 0.0)}
                fleet.platforms[pid] = dict(
                    pos=[0.0, 0.0], z=0.0, yaw=0.0, battery=1.0,
                    active=False, dead=False)
                fleet.return_state[pid] = dict(
                    status='returning', stage='approach',
                    home=[10.0, 0.0])
            else:
                # Repeated local movement must not look like return progress
                # when the platform never gets closer to home.
                pid = held[0]
                fleet.platforms[pid]['pos'] = [
                    2.0 if now % 2 else 0.0, 0.0]

        report, audit = simulate(
            seed['scenario'], max_ticks=1000,
            after_tick=oscillate_return)
        self.assertEqual(report['simulated_until_s'], 122)
        self.assertLess(report['simulated_until_s'], report['max_ticks'])
        self.assertEqual(report['termination_reason'], 'return_stalled')
        self.assertFalse(report['limit_reached'])
        self.assertEqual(report['returns'][held[0]]['status'], 'failed')
        self.assertTrue(any(
            row.get('kind') == 'behavior_event'
            and row.get('event', {}).get('kind') == 'return_failed'
            and row['event'].get('pid') == held[0]
            for row in audit))

    def test_live_apply_requires_the_same_paused_snapshot(self):
        from workbench_live import LiveRun

        run = LiveRun(Path('.'), {'_meta': {'interop': {'message': {'tasks': []}}}})
        run.paused = True
        run.paused_sim_s = 5
        run.revision = 2
        run._check_paused_snapshot({'revision': 2, 'sim_s': 5})
        with self.assertRaisesRegex(ValueError, '请先暂停仿真并重新读取当前配置'):
            run._check_paused_snapshot({'revision': 2, 'sim_s': 6})
        with self.assertRaisesRegex(ValueError, '请先暂停仿真并重新读取当前配置'):
            run._check_paused_snapshot({'revision': 1, 'sim_s': 5})

    def test_failed_full_progress_attempt_is_replanned_instead_of_left_pending(self):
        from tests.test_subtask_reassignment import _message,_formation,_ugv
        from interop.message import parse_message
        from interop.runtime import InteropPlanner,to_v2_dict
        msg=_message(duration=12);frm=_formation([_ugv(i) for i in range(1,5)])
        parsed=parse_message(msg,frm);data=to_v2_dict(parsed,msg,frm)
        def inject(core,fleet,now):
            if now!=5:return
            old=fleet.jobs.pop('T1')
            events=[]
            for member in old['members'].values():
                pid=member['wire']['command']['worker_id'];fleet.platforms[pid]['active']=False
                event=fleet._event(member['wire'],now,'failed',core.jobs['T1'].work,note='coverage complete, verdict failed')
                event['terminal']=True;events.append(event)
            for event in events:core.receive(event,now)
        report,audit=simulate(data,planner=InteropPlanner(parsed,data=data),max_ticks=80,before_tick=inject)
        self.assertEqual(report['jobs'][0]['attempts'],2)
        self.assertTrue(report['all_succeeded'])
        self.assertFalse(any(row['kind']=='subtask_reassigned' for row in audit))

    def test_failed_attempt_is_reassigned_inside_remaining_window(self):
        from tests.test_subtask_reassignment import _message,_formation,_ugv
        from interop.message import parse_message
        from interop.runtime import InteropPlanner,to_v2_dict
        msg=_message(duration=40,end_s=50)
        frm=_formation([_ugv(i) for i in range(1,5)])
        parsed=parse_message(msg,frm);data=to_v2_dict(parsed,msg,frm)

        def inject(core,fleet,now):
            if now!=20:
                return
            old=fleet.jobs.pop('T1')
            events=[]
            for member in old['members'].values():
                pid=member['wire']['command']['worker_id']
                fleet.platforms[pid]['active']=False
                event=fleet._event(
                    member['wire'],now,'failed',core.jobs['T1'].work,
                    note='forced failed attempt')
                event['terminal']=True
                events.append(event)
            for event in events:
                core.receive(event,now)

        report,audit=simulate(
            data,planner=InteropPlanner(parsed,data=data),
            max_ticks=80,before_tick=inject)
        job=report['jobs'][0]
        self.assertEqual(job['attempts'],2)
        self.assertEqual(job['status'],'succeeded')
        self.assertTrue(report['all_succeeded'])
        retry=[row for row in audit
               if row.get('kind')=='job_dispatched'
               and row.get('job_id')=='T1'
               and row.get('attempt')==2]
        self.assertEqual(len(retry),1)
        self.assertLessEqual(retry[0]['planned_end'],50)
        self.assertFalse(any(row.get('kind')=='job_failed'
                             and row.get('cause')=='interop_unassigned'
                             for row in audit))

    def test_manual_termination_keeps_unfinished_work_distinct_from_success(self):
        seed=seed_bundle()
        report,audit=simulate(seed['scenario'],max_ticks=100,
            after_tick=lambda core,fleet,tick:False if tick==2 else None)
        self.assertTrue(report['manual_stopped'])
        self.assertEqual(report['termination_reason'],'user_stopped')
        self.assertEqual(report['simulated_until_s'],2)
        self.assertFalse(report['all_succeeded'])
        self.assertFalse(report['limit_reached'])
        self.assertEqual(sum(row['kind']=='run_stopped' for row in audit),1)

    def test_paused_run_can_end_save_and_accept_another_run(self):
        with tempfile.TemporaryDirectory() as temp,patch.object(server,'OUTPUTS',Path(temp)):
            seed=seed_bundle(live=True);directory=Path(temp)/'first';directory.mkdir()
            write(directory/'request.json',seed['config'])
            inputs=dict(request=seed['config'],message=seed['scenario']['_meta']['interop']['message'],
                        formation=seed['scenario']['_meta']['interop']['formation'])
            write(directory/'desktop_input.json',inputs)
            app=server.Workbench()
            app.process=subprocess.Popen([sys.executable,'-X','utf8',server.__file__,'--worker',str(directory)],
                stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL)
            app.current='first';app.live=True
            try:
                for _ in range(200):
                    if (directory/'.live_state.json').is_file():break
                    if app.process.poll() is not None:self.fail('Worker exited without live state')
                    time.sleep(.03)
                paused=app.live_command('first',{'action':'pause'})
                self.assertTrue(paused['paused'])
                reply=app.live_command('first',{'action':'stop'})
                self.assertTrue(reply['stopping'])
                app.process.wait(timeout=30)
                self.assertEqual(app.status()['state'],'complete')
                self.assertFalse(app.status()['stopping'])
                report=server.read_json(directory/'report.json')
                self.assertTrue(report['manual_stopped'])
                self.assertTrue(server.read_json(directory/'archive/report.json')['manual_stopped'])
                self.assertFalse(report['all_succeeded'])
                self.assertTrue(verify_chain(directory)['passed'])
                next_run=app.start(seed['config'],desktop_input=inputs)
                self.assertNotEqual(next_run['id'],'first')
                self.assertEqual(next_run['state'],'running')
                self.assertFalse(next_run['stopping'])
                app.live_command(next_run['id'],{'action':'stop'})
                app.process.wait(timeout=30)
                self.assertEqual(app.status()['state'],'complete')
            finally:
                if app.process.poll() is None:app.process.kill();app.process.wait()

    def test_process_poll_does_not_rebuild_the_catalog(self):
        app=server.Workbench();app.process=type('Worker',(),{'poll':lambda self:None})()
        app.current='active';app.live=True
        http=server.LocalServer(('127.0.0.1',0),server.make_handler(app))
        threading.Thread(target=http.serve_forever,daemon=True).start()
        try:
            with patch.object(app,'catalog',side_effect=AssertionError('Heavy catalog should not be polled')):
                connection=HTTPConnection('127.0.0.1',http.server_port)
                connection.request('GET','/api/process');response=connection.getresponse()
                self.assertEqual(response.status,200)
                self.assertEqual(json.loads(response.read())['process']['state'],'running')
                connection.close()
        finally:http.shutdown();http.server_close()


if __name__=='__main__':unittest.main()
