# -*- coding: utf-8 -*-
"""子问题 2：坦克攻击席位于进入侧，攻击路线不穿目标禁入圆。"""
import math
from pathlib import Path
import sys
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from behaviors import AssaultBehavior
from city_nav import NavMap, point_segment


CENTER = [0.0, 0.0]


def _behavior(staging, objectives=None, **params):
    nav = NavMap((-400, -400, 400, 400), [])
    pids = list(staging)
    behavior = AssaultBehavior(
        dict(job_id='ASL-SECTOR', type='assault', pos=CENTER), nav, pids,
        dict(staging_center=CENTER, staging_radius=60.0,
             objective_radius=20.0, arrive_tol=0.8,
             staging_by_pid=staging, objective_by_pid=objectives,
             scout_pid=None, assessor_pid=None, **params))
    behavior.set_platform_caps({
        pid: dict(kind='TANK', can_climb=False) for pid in pids})
    behavior.speeds = {pid: 10.0 for pid in pids}
    return behavior


def _bearing(point, center=CENTER):
    return math.atan2(point[1] - center[1], point[0] - center[0])


class AssaultApproachSectorTests(unittest.TestCase):
    def test_multidirection_staging_pairs_seats_on_entry_side(self):
        # 三辆坦克从北/东南/西南集结；旧实现按编号配对会把北车派到
        # 南侧席位（穿目标折返）。
        staging = {
            't1': [0.0, 120.0],       # 北
            't2': [104.0, -60.0],     # 东南
            't3': [-104.0, -60.0],    # 西南
        }
        behavior = _behavior(staging)
        audit = behavior.metrics['assault_approach']
        self.assertEqual(audit['mode'], 'entry_side')
        seats = {}
        for pid in staging:
            seat = behavior._assault_target(
                pid, behavior.objective, 'objective')
            seats[pid] = seat
            deviation = abs(math.atan2(
                math.sin(_bearing(seat) - _bearing(staging[pid])),
                math.cos(_bearing(seat) - _bearing(staging[pid]))))
            self.assertLessEqual(
                math.degrees(deviation), 90.0,
                '%s 的攻击席必须位于进入侧' % pid)
        spread = min(
            math.dist(seats[a], seats[b])
            for a in seats for b in seats if a < b)
        self.assertGreater(spread, 5.0, '各车攻击席必须分散')
        keepout = audit['keepout_radius_m']
        for pid in staging:
            self.assertGreaterEqual(
                point_segment(tuple(CENTER), tuple(staging[pid]),
                              tuple(seats[pid])),
                keepout - 1e-6,
                '%s 的进入直线不得穿入禁入圆' % pid)
        kinds = [event['kind'] for event in behavior.history]
        self.assertIn('assault_approach_assigned', kinds)

    def test_opposite_planner_seat_is_audited_not_rewritten(self):
        staging = {'t1': [0.0, 120.0], 't2': [0.0, -120.0]}
        objectives = {'t1': [0.0, -20.0], 't2': [0.0, 20.0]}
        behavior = _behavior(staging, objectives)
        for pid, seat in objectives.items():
            self.assertEqual(
                behavior._assault_target(pid, behavior.objective,
                                         'objective'),
                list(seat), '显式规划席位坐标必须保持契约原样')
        kinds = [event['kind'] for event in behavior.history]
        self.assertIn('assault_approach_warning', kinds)
        members = behavior.metrics['assault_approach']['members']
        self.assertTrue(members['t1']['crosses_keepout'])

    def test_keepout_detour_reroutes_crossing_release_leg(self):
        staging = {'t1': [0.0, 120.0], 't2': [0.0, -120.0]}
        objectives = {'t1': [0.0, -20.0], 't2': [0.0, 20.0]}
        behavior = _behavior(staging, objectives)
        behavior.planned_paths = {
            't1': [(0.0, 120.0), (0.0, -20.0)],
            't2': [(0.0, -120.0), (0.0, 20.0)],
        }
        targets = {pid: behavior._assault_target(
            pid, behavior.objective, 'objective')
            for pid in staging}
        routes = behavior._planned_routes_for(targets, targets)
        keepout = behavior._target_keepout_radius()
        for pid, route in routes.items():
            path = route['path']
            for start, end in zip(path, path[1:]):
                self.assertGreaterEqual(
                    point_segment(tuple(CENTER), tuple(start), tuple(end)),
                    keepout - 1e-6,
                    '%s 改写后的攻击路线仍穿入禁入圆' % pid)
            self.assertEqual(tuple(path[-1]), tuple(targets[pid]))
        self.assertIn('assault_keepout_detour',
                      [event['kind'] for event in behavior.history])
        self.assertIn('t1', behavior.metrics['assault_keepout_detours'])

    def test_release_step_generates_detour_without_planned_path(self):
        staging = {'t1': [0.0, 120.0], 't2': [0.0, -120.0]}
        objectives = {'t1': [0.0, -20.0], 't2': [0.0, 20.0]}
        behavior = _behavior(staging, objectives)
        behavior.set_phase('执行')
        behavior.release_at = {'t1': 0.0, 't2': 0.0}
        behavior.execute_start_t = 0.0
        poses = {pid: (*point, 0.0) for pid, point in staging.items()}
        out = behavior.step(poses, 1.0, 1.0)
        # step 不直接返回 routes；通过 metrics 中的绕行审计验证。
        detours = behavior.metrics.get('assault_keepout_detours', {})
        self.assertIn('t1', detours)
        self.assertIn('t2', detours)
        keepout = behavior._target_keepout_radius()
        for pid, row in detours.items():
            arc = row['points']
            for point in arc:
                self.assertGreaterEqual(math.dist(point, CENTER),
                                        keepout - 1e-6)

    def test_legacy_mode_keeps_index_ring_semantics(self):
        staging = {'t1': [0.0, 120.0], 't2': [104.0, -60.0],
                   't3': [-104.0, -60.0]}
        behavior = _behavior(staging, approach_sector_matching=False)
        self.assertEqual(
            behavior.metrics['assault_approach']['mode'], 'index_ring_legacy')
        for index, pid in enumerate(behavior.assault_pids):
            self.assertEqual(
                behavior._assault_target(pid, behavior.objective,
                                         'objective'),
                list(behavior.objective[index]))

    def test_entry_side_matching_is_deterministic(self):
        staging = {'t1': [0.0, 120.0], 't2': [104.0, -60.0],
                   't3': [-104.0, -60.0]}
        first = _behavior(staging)
        second = _behavior(staging)
        self.assertEqual(first._approach_pairs, second._approach_pairs)

    def test_manual_objective_override_is_excluded_from_pairing(self):
        staging = {'t1': [0.0, 120.0], 't2': [104.0, -60.0],
                   't3': [-104.0, -60.0]}
        objectives = {'t1': [0.0, 20.0]}
        behavior = _behavior(staging, objectives)
        self.assertEqual(
            behavior._assault_target('t1', behavior.objective, 'objective'),
            [0.0, 20.0], '人工覆盖席位坐标必须原样保留')
        self.assertNotIn('t1', behavior._approach_pairs,
                         '人工覆盖席位不参与自动保序配对')
        self.assertIn('t2', behavior._approach_pairs)
        self.assertIn('t3', behavior._approach_pairs)
        members = behavior.metrics['assault_approach']['members']
        self.assertEqual(members['t1']['source'], 'planner_contract')
        warning_pids = [event.get('pid') for event in behavior.history
                        if event['kind'] == 'assault_approach_warning']
        self.assertNotIn('t1', warning_pids,
                         '进入侧人工席位不应被误报警告')


if __name__ == '__main__':
    unittest.main()
