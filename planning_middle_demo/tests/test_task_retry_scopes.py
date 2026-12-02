"""Whole-attempt failures and seat-local timeouts must not reinject a fault."""
import unittest

from interop.message import parse_message
from interop.runtime import InteropPlanner, to_v2_dict
from run_demo_v2 import simulate
from tests.test_subtask_reassignment import _message, _formation, _ugv


class TaskRetryScopeTests(unittest.TestCase):
    def run_case(self, mode='normal', timeline=None):
        message=_message(duration=12,end_s=120)
        formation=_formation([_ugv(i) for i in range(1,5)])
        scene=parse_message(message,formation)
        data=to_v2_dict(scene,message,formation)
        if timeline:data['timeline']=timeline
        return simulate(data,mode=mode,motion='real',max_ticks=180,
                        planner=InteropPlanner(scene,data=data))

    def test_failure_preset_restarts_whole_attempt_and_only_fails_once(self):
        report,audit=self.run_case(mode='failure')
        self.assertTrue(report['all_succeeded'])
        self.assertEqual(report['jobs'][0]['attempts'],2)
        self.assertEqual(report['retries'],1)
        self.assertEqual([r['attempt'] for r in audit if r['kind']=='job_dispatched'],[1,2])
        self.assertFalse(any(r['kind']=='subtask_reassigned' for r in audit))
        failures=[r['event'] for r in audit if r['kind']=='feedback_applied' and r['event']['status']=='failed']
        self.assertTrue(failures)
        self.assertTrue(all(e.get('attempt_complete') and e['attempt']==1 for e in failures))
        self.assertFalse(any(j['status']=='cancelling' for j in report['jobs']))

    def test_timeline_group_failure_releases_cancellation_without_waiting_forever(self):
        report,audit=self.run_case(timeline=[dict(t=3,event='job_fail',job_id='T1')])
        self.assertTrue(report['all_succeeded'])
        self.assertEqual(report['jobs'][0]['attempts'],2)
        self.assertFalse(any(r['kind']=='subtask_reassigned' for r in audit))
        self.assertTrue(any(r['kind']=='job_requeued' for r in audit))

    def test_timeout_preset_replacements_are_not_delayed_again(self):
        report,audit=self.run_case(mode='timeout')
        self.assertTrue(report['all_succeeded'])
        replaced=[r for r in audit if r['kind']=='subtask_reassigned']
        self.assertTrue(replaced)
        self.assertTrue(all(r['attempt']==1 for r in replaced))
        self.assertTrue(all(r['expected_end_sim_s']-r['start_s']>=12 for r in replaced))
        self.assertGreater(report['subtask_timeouts'],0)
        self.assertFalse(any(r['kind']=='subtask_abandoned' for r in audit))
        self.assertTrue(any(r['kind']=='feedback_applied' and r['event']['status']=='succeeded' for r in audit))

    def test_repeated_real_failures_still_obey_attempt_budget(self):
        report,audit=self.run_case(timeline=[dict(t=2,event='job_fail',job_id='T1'),
                                           dict(t=4,event='job_fail',job_id='T1')])
        self.assertFalse(report['all_succeeded'])
        self.assertEqual(report['jobs'][0]['status'],'failed')
        self.assertEqual(report['jobs'][0]['attempts'],2)
        self.assertEqual(len([r for r in audit if r['kind']=='job_dispatched']),2)


if __name__=='__main__':unittest.main()
