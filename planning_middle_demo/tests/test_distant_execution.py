import unittest

from behaviors import AreaReconBehavior
from city_nav import NavMap


class DistantReconExecutionTests(unittest.TestCase):
    def make_behavior(self, hard_limit=300):
        behavior = AreaReconBehavior(
            {'job_id': 'recon', 'pos': [0, 0]},
            NavMap((-2000, -2000, 2000, 2000), []), ['air', 'late'],
            dict(area=[[-20, -20], [20, -20], [20, 20], [-20, 20]],
                 search_starts={'air': [-16, -16], 'late': [16, 16]},
                 search_limit_s=10, task_limit_s=hard_limit, cell=4,
                 sensor_radius_m={'ground': 3, 'air': 3}))
        behavior.set_platform_caps({pid: {'can_climb': True, 'kind': 'PLANE'}
                                    for pid in behavior.pids})
        behavior.speeds = dict(air=60, late=60)
        return behavior

    def test_transit_does_not_spend_search_budget_or_apply_search_speed(self):
        behavior = self.make_behavior()
        poses = dict(air=(-1200, 0, 0), late=(-1250, 0, 0))
        out = behavior.step(poses, 120, .1)
        self.assertFalse(out['done'])
        self.assertEqual(out['phase'], '进场')
        self.assertEqual(out['air_speed_scale'], {})
        self.assertEqual(out['loiter_radius'], {})
        self.assertIsNone(behavior.search_started_at)
        poses['air'] = (-18, -18, 0)
        out = behavior.step(poses, 150, .1)
        self.assertEqual(behavior.search_started_at, 150)
        self.assertIn('air', out['air_speed_scale'])
        self.assertNotIn('late', out['air_speed_scale'])
        self.assertFalse(behavior.step(poses, 159.9, .1)['done'])
        self.assertTrue(behavior.step(poses, 160, .1)['done'])
        self.assertEqual(behavior.result['termination'], 'search_deadline')
        self.assertEqual(behavior.result['search_elapsed_s'], 10)

    def test_hard_window_still_ends_transit_with_explicit_reason(self):
        behavior = self.make_behavior(hard_limit=50)
        self.assertTrue(behavior.step(
            dict(air=(-1200, 0, 0), late=(-1250, 0, 0)), 50, .1)['done'])
        self.assertEqual(behavior.result['termination'], 'arrival_deadline')
        self.assertEqual(behavior.result['search_elapsed_s'], 0)

    def test_hard_window_caps_search_without_extending_it(self):
        behavior = self.make_behavior(hard_limit=50)
        poses = dict(air=(-18, -18, 0), late=(-1250, 0, 0))
        behavior.step(poses, 45, .1)
        self.assertTrue(behavior.step(poses, 50, .1)['done'])
        self.assertEqual(behavior.result['termination'], 'task_deadline')
        self.assertEqual(behavior.result['search_elapsed_s'], 5)

    def test_synchronized_search_budget_starts_after_last_member_arrives(self):
        behavior = self.make_behavior(hard_limit=300)
        behavior.params['wait_for_all_arrivals'] = True
        poses = dict(air=(-18, -18, 0), late=(-1250, 0, 0))

        self.assertFalse(behavior.step(poses, 120, .1)['done'])
        self.assertEqual(behavior.search_started_at, 120)
        self.assertIsNone(behavior.search_budget_started_at)

        poses['late'] = (18, 18, 0)
        self.assertFalse(behavior.step(poses, 180, .1)['done'])
        self.assertEqual(behavior.search_budget_started_at, 180)
        self.assertFalse(behavior.step(poses, 189.9, .1)['done'])
        self.assertTrue(behavior.step(poses, 190, .1)['done'])
        self.assertEqual(behavior.result['termination'], 'search_deadline')
        self.assertEqual(behavior.result['search_budget_started_at_s'], 180)
        self.assertEqual(behavior.result['search_elapsed_s'], 10)

    def test_tracking_does_not_continue_spending_coverage_budget(self):
        behavior = self.make_behavior(hard_limit=65)
        behavior.tracking_target = dict(target_id='target', start=[0, 0], goal=[60, 0],
            speed_mps=1, move_after_s=1, track_outside_s=40)
        poses = dict(air=(-18, -18, 0), late=(-1250, 0, 0))
        behavior.step(poses, 10, .1)
        behavior.explored.update(behavior.unknown)
        behavior.unknown.clear()
        behavior.step(poses, 15, .1)
        self.assertFalse(behavior.step(poses, 60, .1)['done'])
        self.assertEqual(behavior.debug()['search_elapsed_s'], 5)
        self.assertTrue(behavior.step(poses, 65, .1)['done'])
        self.assertEqual(behavior.result['termination'], 'task_deadline')

    def test_run_outcome_distinguishes_failure_success_and_tick_limit(self):
        from tests.test_subtask_reassignment import _message, _formation, _ugv, _run
        formation = _formation([_ugv(1), _ugv(2)])
        success, _, _ = _run(_message(duration=4), formation, max_ticks=80)
        self.assertEqual(success['termination_reason'], 'tasks_succeeded')
        self.assertTrue(success['all_succeeded'])
        failed, _, _ = _run(_message(duration=40, end_s=2), formation)
        self.assertEqual(failed['termination_reason'], 'tasks_failed')
        self.assertFalse(failed['all_succeeded'])
        limited, _, _ = _run(_message(duration=40), formation, max_ticks=2)
        self.assertEqual(limited['termination_reason'], 'tick_limit')
        self.assertTrue(limited['limit_reached'])


if __name__ == '__main__':
    unittest.main()
