"""Live roster edits and a retiring vehicle meeting outbound traffic."""
from copy import deepcopy
import math
from pathlib import Path
import tempfile
from types import SimpleNamespace as NS
import unittest

from interop.message import parse_message
from interop.runtime import InteropPlanner, to_v2_dict
from mock_fleet import MockFleet
from motion_contract import MissionBudget
from profile_return import step_member, step_return
from run_demo_v2 import simulate
from tests.test_subtask_reassignment import _formation, _message, _ugv
from traffic_contract import Traffic, separated
from workbench_live import LiveRun


class BayRouter:
    """Centre-space narrow lane with a passing bay east of x=0."""
    has_bay = True

    def profile_segment_free(self, start, end, *args):
        count = max(2, int(math.dist(start, end) * 4))
        return all(
            abs(y) <= 1 or (self.has_bay and 0 <= x <= 60 and -1 <= y <= 30)
            for x, y in ((start[0] + (end[0]-start[0])*i/count,
                          start[1] + (end[1]-start[1])*i/count)
                         for i in range(count+1)))

    def route(self, start, end, *args, **kwargs):
        if not self.profile_segment_free(start, end):
            if start[0] >= 0 and end[0] < 0:
                return NS(path=[start, (max(1, start[0]), 0), end])
            if end[0] >= 0 and start[0] < 0:
                return NS(path=[start, (max(1, end[0]), 0), end])
        return NS(path=[start, end])


class DynamicFleetReplanningTests(unittest.TestCase):
    def test_quota_roles_rematch_when_a_specialist_is_disabled_or_enabled(self):
        from interop.scheduler import Planner
        message = _message()
        message['tasks'][0].update(task_type='T-ASL', target={'point': [60, 0]},
            min_units=3, max_units=3, required_capabilities={}, params=dict(
                duration_s=5, scout=dict(count=1, capabilities={'RCN': 2}),
                assessor=dict(count=1, capabilities={'PTL': 2}), payload_required=.1,
                platform_mix=dict(mode='quota', classes=['UGV', 'QUAV'],
                                  counts={'UGV': 2, 'QUAV': 1})))
        first, second = _ugv(1), _ugv(2, y=15)
        first['capabilities']['RCN'] = second['capabilities']['RCN'] = 1
        specialist = _ugv(3, y=30)
        quad = dict(_ugv(51, y=45), platform_class='QUAV',
                    platform_type='uav', altitude_m=60)
        formation = _formation([first, second, specialist, quad])
        for status in ('READY', 'OFFLINE', 'READY', 'OFFLINE'):
            with self.subTest(status=status):
                specialist['status'] = status
                scene = parse_message(message, formation)
                plan = Planner(scene).plan()
                self.assertFalse(plan.unassigned, plan.unassigned)
                self.assertEqual(len({a.unit_id for a in plan.assignments}), 3)
                self.assertTrue(all(scene.platform_map[a.unit_id].status == 'READY'
                                    for a in plan.assignments))
                scout = next(a for a in plan.assignments if a.role == 'scout')
                self.assertEqual(scout.unit_id, 'U51' if status == 'OFFLINE' else 'U3')

        quad['status'] = 'OFFLINE'
        scene = parse_message(message, formation)
        plan = Planner(scene).plan()
        self.assertTrue(plan.unassigned)
        self.assertFalse(any(a.role == 'scout' for a in plan.assignments))

    def test_only_task_counts_change_with_a_fixed_offline_roster(self):
        from interop.scheduler import Planner
        message = _message(end_s=500)
        task = message['tasks'][0]
        task.update(task_type='T-ASL', target={'point': [60, 0]},
                    required_capabilities={}, params=dict(duration_s=5,
                    scout=dict(count=1, capabilities={'RCN': 2}),
                    assessor=dict(count=1, capabilities={'PTL': 2}),
                    payload_required=.1))
        first, second = _ugv(1), _ugv(2, y=15)
        first['capabilities']['RCN'] = second['capabilities']['RCN'] = 1
        units = [first, second, dict(_ugv(3, y=30), status='OFFLINE')]
        units += [dict(_ugv(no, y=45+20*i), platform_class='TANK',
                       platform_type='tank')
                  for i, no in enumerate((21, 22, 23))]
        formation = _formation(units)
        frozen_formation = deepcopy(formation)
        for ground_count in (0, 1, 2, 1, 0, 2):
            with self.subTest(ground_count=ground_count):
                counts = dict(TANK=3)
                if ground_count:
                    counts = dict(UGV=ground_count, **counts)
                task.update(min_units=3+ground_count, max_units=3+ground_count)
                task['params']['platform_mix'] = dict(
                    mode='quota', classes=list(counts), counts=counts)
                scene = parse_message(message, formation)
                plan = Planner(scene).plan()
                self.assertFalse(plan.unassigned, plan.unassigned)
                self.assertEqual(len({a.unit_id for a in plan.assignments}),
                                 3+ground_count)
                self.assertTrue(all(scene.platform_map[a.unit_id].status == 'READY'
                                    for a in plan.assignments))
                self.assertEqual(formation, frozen_formation)

    def test_offline_retirement_still_returns_and_remains_in_traffic(self):
        message = _message(duration=25, end_s=400)
        message['tasks'][0].update(min_units=1, max_units=1,
                                  target={'target_list': [[90, 0]]})
        formation = _formation([_ugv(1, x=-40), _ugv(2, x=-40, y=20)])
        formation['meta'].update(enforce_platform_profiles=True,
            scene_bounds=[-200, -100, 200, 100], grid_bounds_m=[-200, -100, 200, 100])
        parsed = parse_message(message, formation)
        data = to_v2_dict(parsed, message, formation)
        retired = []
        with tempfile.TemporaryDirectory() as directory:
            live = LiveRun(Path(directory), data)

            def edit(core, fleet, now):
                if now != 8:
                    return
                pid = next(iter(core.active.values())).worker_id
                retired.append(pid)
                snapshot = live._snapshot(core, fleet, now+1)['config']
                units = deepcopy(snapshot['formation']['formation']['units'])
                no = core.platforms[pid].robot_no
                next(unit for unit in units if unit['robot_id'] == no)['status'] = 'OFFLINE'
                live.paused, live.paused_sim_s = True, now
                live._apply(dict(revision=live.revision, sim_s=now,
                                 units=units, tasks=snapshot['message']['tasks']),
                            core, fleet, now+1)
                peers = fleet.traffic.subjects(now)
                self.assertIn(pid, [peer.pid for peer in peers])

            report, audit = simulate(data, planner=InteropPlanner(parsed, data=data),
                motion='real', avoid=True, behavior=False, max_ticks=400,
                after_tick=edit)
        self.assertTrue(report['all_succeeded'])
        self.assertEqual(report['returns'][retired[0]]['status'], 'returned')
        self.assertTrue(report['return_complete'])
        starts = [row for row in audit if row['kind'] == 'job_dispatched']
        self.assertEqual(len(starts), 2)
        self.assertNotEqual(starts[0]['pids'], starts[1]['pids'])

    def test_repeated_roster_and_count_edits_use_ready_replacements(self):
        message = _message(duration=100, end_s=500)
        message['tasks'][0].update(min_units=1, max_units=1,
                                  target={'target_list': [[90, 0]]})
        formation = _formation([_ugv(1, x=-40),
            dict(_ugv(2, x=-40, y=20), status='OFFLINE')])
        formation['meta'].update(enforce_platform_profiles=True,
            scene_bounds=[-200, -100, 200, 100], grid_bounds_m=[-200, -100, 200, 100])
        parsed = parse_message(message, formation)
        data = to_v2_dict(parsed, message, formation)
        with tempfile.TemporaryDirectory() as directory:
            live = LiveRun(Path(directory), data)

            def edit(core, fleet, now):
                if now not in (4, 8, 12, 16):
                    return
                snapshot = live._snapshot(core, fleet, now+1)['config']
                units = deepcopy(snapshot['formation']['formation']['units'])
                tasks = deepcopy(snapshot['message']['tasks'])
                count = 2 if now in (4, 12) else 1
                units[1]['status'] = 'READY' if count == 2 else 'OFFLINE'
                tasks[0].update(min_units=count, max_units=count,
                    target={'target_list': [[90, i*20] for i in range(count)]})
                live.paused, live.paused_sim_s = True, now
                live._apply(dict(revision=live.revision, sim_s=now,
                    units=units, tasks=tasks), core, fleet, now+1)
                self.assertEqual(core.custom_planner.scenario.platforms[1].status,
                                 units[1]['status'])
                self.assertEqual(bool(fleet.platforms['rover_02'].get('disabled')),
                                 count == 1)

            report, audit = simulate(data, planner=InteropPlanner(parsed, data=data),
                motion='real', avoid=True, behavior=False, max_ticks=400,
                after_tick=edit)
        self.assertTrue(report['all_succeeded'])
        starts = [row for row in audit if row['kind'] == 'job_dispatched']
        self.assertEqual([len(row['pids']) for row in starts], [1, 2, 1, 2, 1])

    def test_offline_other_classes_cannot_hide_the_locked_member_failure(self):
        from interop.scheduler import Planner
        from interop.templates import decompose, slot_keys
        from interop.gate import gate_platform
        message = _message()
        message['tasks'][0].update(min_units=1, max_units=1,
                                  target={'target_list': [[20, 0]]})
        formation = _formation([dict(_ugv(1), status='OFFLINE'), _ugv(2)])
        scene = parse_message(message, formation)
        slot = decompose(scene)[0]
        scene.tasks[0].params['_slot_units'] = {slot_keys([slot])[0]: 'U2'}
        scene.platforms[1].status = 'DAMAGED'
        slot = decompose(scene)[0]
        self.assertEqual(gate_platform(scene.platforms[0], slot, scene)[1], 'PINNED')
        plan = Planner(scene).plan()
        self.assertEqual(plan.unassigned[0]['detail'], 'U2: 平台状态为 DAMAGED')
        # Enabling the actual locked member must immediately restore feasibility.
        scene.platforms[1].status = 'READY'
        plan = Planner(scene).plan()
        self.assertFalse(plan.unassigned)
        self.assertEqual({row.unit_id for row in plan.assignments}, {'U2'})

    def test_retiring_ground_vehicle_uses_bay_then_resumes_home(self):
        for kind in ('UGV', 'TANK'):
            for return_pid, active_pid in (('a', 'z'), ('z', 'a')):
                with self.subTest(kind=kind, return_pid=return_pid):
                    self.check_bay(kind, return_pid, active_pid)

    def test_lane_without_a_bay_fails_safely_without_claiming_arrival(self):
        self.check_bay('UGV', 'a', 'z', has_bay=False)

    def check_bay(self, kind, return_pid, active_pid, has_bay=True):
        router = BayRouter()
        router.has_bay = has_bay
        fleet = MockFleet(motion='real', nav=NS(route_router=router),
                          home={return_pid: (-100, 0), active_pid: (-60, 0)})
        for pid, point, yaw in ((return_pid, (20, 0), math.pi),
                                (active_pid, (-60, 0), 0)):
            fleet.platforms[pid] = dict(pos=point, yaw=yaw, z=0, battery=1000,
                active=pid == active_pid, dead=False,
                _mission_budget=MissionBudget(1000, 10000, last_end=0),
                return_profile=dict(kind=kind, speed=3, can_climb=False,
                                    move_cost=0, enforce_profiles=True))
        fleet.traffic = Traffic(fleet)
        member = dict(goal=dict(x=100, y=0, z=0),
                      wire=dict(command=dict(worker_id=active_pid)), charged=False)
        for now in range(1, 240):
            fleet.motion_offsets = {}
            fleet.traffic.reset()
            step_member(fleet, member, fleet.platforms[active_pid],
                        fleet.platforms[active_pid]['return_profile'], now)
            step_return(fleet, return_pid, fleet.platforms[return_pid], now, set())
            for pid, rows in fleet.traffic.rows.items():
                for at, dt, before, after in rows:
                    self.assertTrue(router.profile_segment_free(before[:2], after[:2]))
                    for other in fleet.traffic.subjects(at, exclude=(pid,)):
                        end = next(peer for peer in fleet.traffic.subjects(at+dt)
                                   if peer.pid == other.pid)
                        self.assertTrue(separated(before, after, kind,
                            (other.x, other.y, other.z, other.yaw),
                            (end.x, end.y, end.z, end.yaw), kind))
            if fleet.return_state[return_pid]['status'] in ('returned', 'failed'):
                break
        if not has_bay:
            self.assertEqual(fleet.return_state[return_pid]['status'], 'failed')
            self.assertEqual(fleet.return_state[return_pid]['reason'],
                             'return_no_progress_timeout')
            self.assertFalse(any(e['kind'] == 'return_completed'
                                 for e in fleet.behavior_events))
            return
        self.assertEqual(fleet.return_state[return_pid]['status'], 'returned')
        self.assertLess(math.dist(fleet.platforms[return_pid]['pos'], (-100, 0)), .01)
        self.assertGreater(fleet.platforms[active_pid]['pos'][0], 60)
        self.assertTrue(any(event['kind'] == 'return_passage_yield_started'
                            for event in fleet.behavior_events))


if __name__ == '__main__':
    unittest.main()
