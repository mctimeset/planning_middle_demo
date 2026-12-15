"""Return flight and replay contracts introduced with the imported runtime."""
from pathlib import Path
import sys
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from mock_fleet import MockFleet
from trajectory_v2 import build_replay_data
from workbench_server import validate_config


def returning_fleet(air=False):
    fleet = MockFleet(motion='real', home={'rover_41': (0.0, 0.0)})
    fleet.platforms['rover_41'] = dict(
        pos=(6.0, 0.0), z=6.0 if air else 0.0, yaw=0.0,
        battery=100.0, active=False, dead=False,
        return_profile=dict(can_climb=air, speed=3.0, move_cost=0.1))
    return fleet


class ReturnRuntimeTests(unittest.TestCase):
    def constrained_fleet(self, kind='UGV', home=(0.0, 0.0)):
        from motion_contract import MissionBudget
        fleet = returning_fleet(air=kind != 'UGV')
        fleet.home['rover_41'] = home
        platform = fleet.platforms['rover_41']
        platform['return_profile'].update(kind=kind, speed=3.0,
            enforce_profiles=True)
        if kind == 'PLANE':
            platform.update(z=300.0, _motion_v=60.0)
            platform['return_profile']['speed'] = 60.0
        platform['_mission_budget'] = MissionBudget(5000, 100000, last_end=0)
        return fleet

    def test_stationary_ground_and_fixed_wing_returns_fail_once(self):
        from profile_return import RETURN_STALL_TIMEOUT_S
        for kind, controller in (('UGV', 'advance_stoppable'),
                                 ('PLANE', 'advance_fixed_wing')):
            with self.subTest(kind=kind):
                fleet = self.constrained_fleet(kind, home=(5000.0, 0.0))
                initial = fleet.platforms['rover_41']['pos']
                with patch('profile_return.' + controller):
                    for now in range(1, int(RETURN_STALL_TIMEOUT_S) + 10):
                        fleet.motion_offsets = {}
                        fleet.step_returns(now, set())
                state = fleet.return_state['rover_41']
                self.assertEqual(state['status'], 'failed')
                self.assertEqual(state['reason'], 'return_no_progress_timeout')
                self.assertEqual(fleet.platforms['rover_41']['pos'], initial)
                self.assertFalse(fleet.returns_pending())
                failed = [event for event in fleet.behavior_events
                          if event['kind'] == 'return_failed']
                self.assertEqual(len(failed), 1)
                self.assertLessEqual(state['finished'], RETURN_STALL_TIMEOUT_S + 1)
                self.assertFalse(any(event['kind'] == 'return_completed'
                                     for event in fleet.behavior_events))
                trace = [dict(kind='behavior_event',
                              sim_s=event['recorded_at_sim_s'], event=event)
                         for event in fleet.behavior_events]
                replay = build_replay_data(dict(platforms=[], jobs=[]),
                    dict(motion='real', simulated_until_s=state['finished'],
                         max_ticks=2400, platforms=[]), trace)
                self.assertEqual(replay['end'], state['finished'])
                self.assertEqual(replay['workers'][0]['samples'][-1]['phase'],
                                 'return_failed')

    def test_long_return_making_progress_is_not_timed_out(self):
        from profile_return import RETURN_STALL_TIMEOUT_S
        fleet = self.constrained_fleet(home=(1000.0, 0.0))
        for now in range(1, 600):
            fleet.motion_offsets = {}
            fleet.step_returns(now, set())
            if not fleet.returns_pending():
                break
        self.assertGreater(now, RETURN_STALL_TIMEOUT_S)
        self.assertEqual(fleet.return_state['rover_41']['status'], 'returned')

    def test_completed_air_recovery_does_not_resume_hover_charges(self):
        from motion_contract import MissionBudget
        fleet = self.constrained_fleet(kind='QUAV', home=(0.0, 0.0))
        platform = fleet.platforms['rover_41']
        platform['_mission_budget'] = MissionBudget(
            5000, 1, used_path=1, last_end=0, hover_rate_mps=10,
            airborne=True)
        fleet.return_state['rover_41'] = dict(
            status='recovered', stage='air_hold', home=[0.0, 0.0],
            motion_stopped=True, finished=1)

        for now in range(2, 5):
            fleet.motion_offsets = {}
            fleet.step_returns(now, set())

        state = fleet.return_state['rover_41']
        self.assertEqual(state['status'], 'recovered')
        self.assertEqual(platform['_mission_budget'].used_path, 1)
        self.assertEqual(platform['_mission_budget'].last_end, 4)
        self.assertIsNone(platform['_mission_budget'].exhausted)
        self.assertFalse(fleet.returns_pending())
        failed = [event for event in fleet.behavior_events
                  if event['kind'] == 'return_failed']
        self.assertEqual(len(failed), 0)

    def test_active_air_return_budget_exhaustion_still_fails_once(self):
        from motion_contract import MissionBudget
        fleet = self.constrained_fleet(kind='QUAV', home=(100.0, 0.0))
        platform = fleet.platforms['rover_41']
        platform['_mission_budget'] = MissionBudget(
            5000, 1, used_path=1, last_end=0, hover_rate_mps=10,
            airborne=True)
        for now in range(1, 5):
            fleet.motion_offsets = {}
            fleet.step_returns(now, set())
        state = fleet.return_state['rover_41']
        self.assertEqual(state['status'], 'failed')
        self.assertEqual(state['reason'], 'mission_path_budget_exceeded')
        self.assertFalse(fleet.returns_pending())
        self.assertEqual(sum(e['kind']=='return_failed' for e in fleet.behavior_events), 1)
        self.assertFalse(any(e['kind']=='return_completed' for e in fleet.behavior_events))

    def test_real_air_recovery_stays_complete_and_can_resume_accounting(self):
        from motion_contract import MissionBudget
        fleet = self.constrained_fleet(kind='QUAV')
        platform = fleet.platforms['rover_41']
        budget = MissionBudget(5000, 1000, last_end=0,
                               hover_rate_mps=18, airborne=True)
        platform['_mission_budget'] = budget
        for now in range(1, 100):
            fleet.motion_offsets = {}
            fleet.step_returns(now, set())
            if not fleet.returns_pending():
                break
        self.assertEqual(fleet.return_state['rover_41']['status'], 'recovered')
        completed = dict(fleet.return_state['rover_41'])
        used = budget.snapshot()
        pose = fleet._pose(platform)
        event_count = len(fleet.behavior_events)
        for now in range(now+1, 601):
            fleet.motion_offsets = {}
            fleet.step_returns(now, set())
        self.assertEqual(fleet.return_state['rover_41'], completed)
        self.assertEqual(budget.snapshot(), used)
        self.assertEqual(budget.last_end, 600)
        self.assertEqual(fleet._pose(platform), pose)
        self.assertEqual(len(fleet.behavior_events), event_count)
        # A later assignment resumes at its own tick, retaining prior usage.
        budget.charge(601, pose, (pose[0]+1, *pose[1:]))
        self.assertAlmostEqual(budget.used_path, used['used_path_m']+1)
        self.assertAlmostEqual(budget.used_time, used['used_time_s']+1)

    def test_reserved_wait_does_not_consume_stall_timeout(self):
        from profile_return import RETURN_STALL_TIMEOUT_S
        fleet = self.constrained_fleet(home=(1000.0, 0.0))
        fleet.step_returns(1, set())
        for now in range(2, int(RETURN_STALL_TIMEOUT_S) + 30):
            fleet.motion_offsets = {}
            fleet.step_returns(now, {'rover_41'})
        fleet.motion_offsets = {}
        fleet.step_returns(now + 1, set())
        self.assertEqual(fleet.return_state['rover_41']['status'], 'returning')

    def test_repeated_rerouting_without_moving_does_not_reset_stall_clock(self):
        from types import SimpleNamespace
        from motion_contract import ConstraintViolation
        from profile_return import _check_return_progress, RETURN_STALL_TIMEOUT_S
        agent = SimpleNamespace(x=0, y=0, z=0,
            path=[(0, 0), (1000, 0)], follow=SimpleNamespace(index=1))
        state = dict(stage='approach')
        platform = {}
        _check_return_progress(platform, state, agent, 0)
        for now in range(1, int(RETURN_STALL_TIMEOUT_S)):
            agent.path = [(0, 0), (1000, now), (1000, 0)]
            _check_return_progress(platform, state, agent, now)
        with self.assertRaisesRegex(ConstraintViolation, 'return_no_progress_timeout'):
            _check_return_progress(platform, state, agent, RETURN_STALL_TIMEOUT_S)

    def test_full_last_task_tick_keeps_return_pending_until_next_control_tick(self):
        from motion_contract import MissionBudget
        fleet=returning_fleet(air=True)
        st=fleet.platforms['rover_41']
        st['return_profile'].update(kind='QUAV',speed=8,enforce_profiles=True)
        st['_mission_budget']=MissionBudget(900,7200,last_end=0)
        fleet.motion_offsets={'rover_41':1.0}
        fleet.step_returns(1,set())
        self.assertEqual(fleet.return_state,{})
        self.assertTrue(fleet.returns_pending())
        for tick in range(2,80):
            fleet.motion_offsets={}
            fleet.step_returns(tick,set())
            if not fleet.returns_pending():break
        state = fleet.return_state['rover_41']
        self.assertEqual(state['status'],'recovered')
        self.assertFalse(state['landed'])
        self.assertTrue(state['motion_stopped'])
        self.assertGreater(st['z'],0)
        self.assertGreater(st['_mission_budget'].used_time,1)

    def test_member_reserved_for_pending_work_does_not_return(self):
        fleet = returning_fleet()
        fleet.step_returns(1, {'rover_41'})
        self.assertFalse(fleet.return_state)
        self.assertEqual(fleet.platforms['rover_41']['pos'], (6.0, 0.0))
        fleet.step_returns(2, set())
        self.assertEqual(fleet.return_state['rover_41']['status'], 'returning')

    def test_air_return_is_complete_only_after_landing(self):
        fleet = returning_fleet(air=True)
        for now in range(1, 4):
            fleet.step_returns(now, set())
        state = fleet.platforms['rover_41']
        self.assertGreater(state['z'], 0)
        self.assertEqual(state['pos'], (0.0, 0.0))
        self.assertTrue(fleet.returns_pending())
        for now in range(4, 100):
            fleet.step_returns(now, set())
        self.assertEqual(state['z'], 0)
        self.assertFalse(fleet.returns_pending())
        completed = [e for e in fleet.drain_behavior_events() if e['kind'] == 'return_completed']
        self.assertEqual(len(completed), 1)
        self.assertTrue(completed[0]['landed'])

    def test_active_or_lost_member_does_not_start_return(self):
        for field in ('active', 'dead'):
            with self.subTest(field=field):
                fleet = returning_fleet()
                fleet.platforms['rover_41'][field] = True
                fleet.step_returns(1, set())
                self.assertFalse(fleet.return_state)

    def test_return_samples_extend_replay_past_task_completion(self):
        scenario = dict(platforms=[dict(robot_no=41, pos=[0, 0])], jobs=[])
        report = dict(motion='real', simulated_until_s=5,
                      platforms=[dict(pid='rover_41', kind='PLANE', pos=[0, 0], battery=1)])
        trace = [dict(kind='behavior_event', sim_s=t,
                      event=dict(kind='return_sample', pid='rover_41', pos=pos, z=z,
                                 phase=phase, battery=1, yaw=0))
                 for t, pos, z, phase in [(2, [3, 4], 6, 'return'),
                                           (5, [0, 0], 0, 'returned')]]
        replay = build_replay_data(scenario, report, trace)
        worker = replay['workers'][0]
        self.assertEqual(worker['distance'], 10)
        self.assertEqual(worker['samples'][-1]['phase'], 'returned')
        self.assertEqual(replay['end'], 5)

    def test_new_workbench_scenarios_enable_execution(self):
        for name, limit in [('interop_patrol', 5400), ('interop_recon', 2400)]:
            with self.subTest(scenario=name):
                config = validate_config(dict(scenario=name, planner='interop'))
                self.assertEqual(config['motion'], 'real')
                self.assertTrue(config['avoid'] and config['behavior'])
                self.assertEqual(config['max_ticks'], limit)


if __name__ == '__main__':
    unittest.main()
