# -*- coding: utf-8 -*-
"""子问题 3：封控分层——核心停车坚守 + 无人机外围识别层，覆盖分层统计。"""
import math
from pathlib import Path
import sys
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from behaviors import ContainmentBehavior

RECT = [[0, 0], [100, 0], [100, 100], [0, 100]]


class _Nav:
    bounds = (-500.0, -500.0, 500.0, 500.0)
    radius = 1.0

    def nearest_free(self, point, max_radius=4.0):
        return [float(point[0]), float(point[1])], 0.0

    def free(self, point, radius=None):
        return True


def _params(**overrides):
    base = dict(
        area=RECT,
        gates=[dict(gate_id="G1", point=[50, 0], width=10, direction=[0, 1])],
        roles={"boundary": 2, "gate": 1, "intercept": 1, "air": 1},
        standoff_m=10.0, gate_standoff_m=6.0, sensor_radius_m=45.0,
        control_level="block", engagement_authority="on_order",
        control_objective="deny_entry", duration_s=30.0,
        max_steps=200, intruders=[],
    )
    base.update(overrides)
    return base


def _behavior(**overrides):
    params = _params(**overrides)
    if isinstance(params['roles'], dict) and all(
            isinstance(value, str) for value in params['roles'].values()):
        pids = list(params['roles'])
    else:
        pids = ['b1', 'b2', 'g1', 'm1', 'air1']
        params['roles'] = {'b1': 'boundary:1/2', 'b2': 'boundary:2/2',
                           'g1': 'gate:G1', 'm1': 'intercept:standby',
                           'air1': 'air:watch'}
    behavior = ContainmentBehavior(
        dict(job_id='SEC-LAYER', pos=[50, 50]), _Nav(), pids, params)
    return behavior


class ContainmentLayerTests(unittest.TestCase):
    def test_boundary_posts_hold_station_by_default(self):
        behavior = _behavior()
        poses = {pid: (*behavior.posts[pid], 0.0) for pid in behavior.pids}
        seen = set()
        for t in range(20):
            out = behavior.step(poses, float(t), 1.0)
            for pid, target in out['targets'].items():
                if pid in behavior.air_pids:
                    continue
                poses[pid] = (float(target[0]), float(target[1]), 0.0)
                seen.add((pid, round(target[0], 3), round(target[1], 3)))
        boundary = [
            pid for pid in behavior.pids
            if behavior.roles[pid].startswith('boundary')]
        for pid in boundary:
            targets = {tuple(point) for member, *point in seen
                       if member == pid}
            self.assertEqual(
                len(targets), 1,
                '边界岗位 %s 默认在岗时必须保持点位' % pid)
        layers = behavior.metrics['containment_layers']
        self.assertEqual(layers['core']['mode'], 'hold_station')

    def test_default_gate_and_standby_posts_keep_local_mobility(self):
        behavior = _behavior()
        poses = {pid: (*behavior.posts[pid], 0.0) for pid in behavior.pids}
        gate = next(pid for pid in behavior.pids
                    if behavior.roles[pid].startswith('gate'))
        standby = next(pid for pid in behavior.pids
                       if behavior.roles[pid].startswith('intercept'))
        gate_seen = set()
        standby_seen = set()
        for t in range(40):
            out = behavior.step(poses, float(t), 1.0)
            for pid, target in out['targets'].items():
                if pid in behavior.air_pids:
                    continue
                poses[pid] = (float(target[0]), float(target[1]), 0.0)
            gate_seen.add((round(poses[gate][0], 1),
                           round(poses[gate][1], 1)))
            standby_seen.add((round(poses[standby][0], 1),
                              round(poses[standby][1], 1)))
        self.assertGreater(len(gate_seen), 8)
        self.assertGreater(len(standby_seen), 1)

    def test_explicit_posture_switches_hold_all_core_posts(self):
        behavior = _behavior(
            patrol_enabled=False,
            gate_patrol_enabled=False,
            mobile_standby_motion=False)
        poses = {pid: (*behavior.posts[pid], 0.0) for pid in behavior.pids}
        seen = set()
        for t in range(20):
            out = behavior.step(poses, float(t), 1.0)
            for pid, target in out['targets'].items():
                if pid in behavior.air_pids:
                    continue
                poses[pid] = (float(target[0]), float(target[1]), 0.0)
                seen.add((pid, round(target[0], 3), round(target[1], 3)))
        core = [pid for pid in behavior.pids if pid not in behavior.air_pids]
        for pid in core:
            targets = {tuple(point) for member, *point in seen
                       if member == pid}
            self.assertEqual(len(targets), 1)

    def test_explicit_patrol_enabled_restores_legacy_sweep(self):
        behavior = _behavior(patrol_enabled=True)
        poses = {pid: (*behavior.posts[pid], 0.0) for pid in behavior.pids}
        boundary = next(pid for pid in behavior.pids
                        if behavior.roles[pid].startswith('boundary'))
        seen = set()
        for t in range(40):
            out = behavior.step(poses, float(t), 1.0)
            for pid, target in out['targets'].items():
                poses[pid] = (float(target[0]), float(target[1]), 0.0)
            seen.add((round(poses[boundary][0], 1),
                      round(poses[boundary][1], 1)))
        self.assertGreater(len(seen), 8)
        self.assertEqual(
            behavior.metrics['containment_layers']['core']['mode'], 'patrol')

    def test_default_air_orbit_is_outside_area_envelope(self):
        behavior = _behavior()
        envelope = behavior.area_envelope_radius_m
        self.assertAlmostEqual(envelope, math.hypot(50, 50), places=3)
        radius = behavior.air_orbit_radius_effective_m
        self.assertGreater(radius, envelope,
                           '外围航线半径必须大于封控区包络')
        self.assertEqual(behavior.air_layer_mode, 'outer_ring')
        self.assertIn('outer_patrol_configured',
                      [event['kind'] for event in behavior.history])
        poses = {pid: (*behavior.posts[pid], 0.0) for pid in behavior.pids}
        air = behavior.air_pids[0]
        poses[air] = (behavior.center[0] + radius, behavior.center[1], 0.0)
        out = behavior.step(poses, 0.0, 1.0)
        self.assertEqual(out['loiter_radius'][air], radius)

    def test_explicit_orbit_radius_keeps_legacy_center_semantics(self):
        behavior = _behavior(air_orbit_radius_m=40.0)
        self.assertEqual(behavior.air_layer_mode, 'legacy_center_orbit')
        self.assertEqual(behavior.air_orbit_radius_effective_m, 40.0)

    def test_core_and_outer_coverage_are_separately_counted(self):
        behavior = _behavior(duration_s=10.0)
        poses = {pid: (*behavior.posts[pid], 0.0) for pid in behavior.pids}
        air = behavior.air_pids[0]
        radius = behavior.air_orbit_radius_effective_m
        for t in range(14):
            angle = 2.0 * math.pi * t / 40.0
            poses[air] = (behavior.center[0] + radius * math.cos(angle),
                          behavior.center[1] + radius * math.sin(angle), 0.0)
            out = behavior.step(poses, float(t), 1.0)
            if out['done']:
                break
        metrics = behavior.metrics
        self.assertIn('core_coverage', metrics)
        self.assertIn('outer_coverage', metrics)
        self.assertGreater(metrics['core_coverage'], 0.0)
        self.assertGreater(metrics['outer_coverage'], 0.0)
        self.assertGreater(metrics['outer_samples'], 0)
        # 核心覆盖只由边界/门哨贡献：把空中平台挪到无穷远，
        # core_coverage 不变而 outer_coverage 下降 → 缺口可复现。
        gap = _behavior(duration_s=10.0)
        gap_poses = {pid: (*gap.posts[pid], 0.0) for pid in gap.pids}
        gap_air = gap.air_pids[0]
        for t in range(14):
            gap_poses[gap_air] = (5000.0, 5000.0, 0.0)
            out = gap.step(gap_poses, float(t), 1.0)
            if out['done']:
                break
        self.assertAlmostEqual(gap.metrics['core_coverage'],
                               metrics['core_coverage'], places=3)
        self.assertLess(gap.metrics['outer_coverage'],
                        metrics['outer_coverage'])

    def test_boundary_coverage_verdict_field_is_unchanged(self):
        behavior = _behavior(duration_s=10.0, intruders=[])
        poses = {pid: (*behavior.posts[pid], 0.0) for pid in behavior.pids}
        for t in range(14):
            out = behavior.step(poses, float(t), 1.0)
            if out['done']:
                break
        self.assertIn('boundary_coverage', behavior.metrics)
        self.assertIn('occupancy_ratio', behavior.metrics)

    def test_absent_fire_radius_marks_fire_coverage_not_evaluated(self):
        behavior = _behavior(duration_s=10.0, intruders=[])
        poses = {pid: (*behavior.posts[pid], 0.0) for pid in behavior.pids}
        for t in range(14):
            out = behavior.step(poses, float(t), 1.0)
            if out['done']:
                break
        metrics = behavior.metrics
        self.assertIsNone(metrics['fire_radius_m'])
        self.assertIsNone(metrics['core_fire_coverage'])
        self.assertEqual(metrics['core_coverage_basis'], 'sensor_only')
        self.assertEqual(metrics['fire_coverage_basis'], 'not_evaluated')
        self.assertIn('火力覆盖未评估', metrics['core_coverage_note'])
        self.assertFalse(
            metrics['containment_layers']['core']['fire_coverage_evaluated'])

    def test_fire_radius_stats_are_separate_from_sensor_coverage(self):
        behavior = _behavior(duration_s=10.0, intruders=[],
                             fire_radius_m=12.0)
        poses = {pid: (*behavior.posts[pid], 0.0) for pid in behavior.pids}
        for t in range(14):
            out = behavior.step(poses, float(t), 1.0)
            if out['done']:
                break
        metrics = behavior.metrics
        self.assertEqual(metrics['fire_radius_m'], 12.0)
        self.assertEqual(metrics['core_coverage_basis'], 'sensor_and_fire')
        self.assertEqual(metrics['fire_coverage_basis'], 'measured')
        self.assertIsNotNone(metrics['core_fire_coverage'])
        self.assertGreater(metrics['core_fire_coverage'], 0.0)
        self.assertLess(metrics['core_fire_coverage'],
                        metrics['core_coverage'],
                        '火力半径小于探测半径时覆盖必须更低')
        self.assertTrue(
            metrics['containment_layers']['core']['fire_coverage_evaluated'])


if __name__ == '__main__':
    unittest.main()
