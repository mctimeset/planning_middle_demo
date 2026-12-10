# -*- coding: utf-8 -*-
"""子问题 4：巡逻航点数量/间距随探测半径与区域形状动态推导。"""
import math
from pathlib import Path
import sys
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from interop.errors import PlanningError
from interop.model import Task
from interop.templates import derive_patrol_layout, patrol_loop


SQUARE = [(0.0, 0.0), (100.0, 0.0), (100.0, 100.0), (0.0, 100.0)]
WIDE_RECT = [(0.0, 0.0), (300.0, 0.0), (300.0, 60.0), (0.0, 60.0)]


def _task(area, **params):
    base = dict(duration_s=600.0, cycles=1, follow_boundary=True)
    base.update(params)
    return Task(
        task_id='PTL-LAYOUT', task_type='T-PTL', priority=1,
        target={'patrol_area': [list(point) for point in area]},
        required_capabilities={'PTL': 1},
        min_units=3, max_units=3,
        window_start_s=0.0, window_end_s=1200.0,
        params=base)


def _spacing(points):
    closed = list(points) + [points[0]]
    legs = [math.dist(a, b) for a, b in zip(closed, closed[1:])]
    return min(legs), max(legs)


class PatrolCoverageLayoutTests(unittest.TestCase):
    def test_layout_scales_with_sensor_radius(self):
        small = derive_patrol_layout(
            _task(SQUARE, sensor_radius_m=10.0), SQUARE)
        large = derive_patrol_layout(
            _task(SQUARE, sensor_radius_m=40.0), SQUARE)
        self.assertIsNotNone(small)
        self.assertIsNotNone(large)
        self.assertGreater(small['count'], large['count'])
        self.assertLess(small['spacing_m'], large['spacing_m'])
        # 目标重叠率 0.25 → 间距 = 2r*0.75，取整后接近目标。
        for row, radius in ((small, 10.0), (large, 40.0)):
            self.assertAlmostEqual(
                row['achieved_overlap'], 0.25, delta=0.08)

    def test_layout_scales_with_area_shape(self):
        square = derive_patrol_layout(
            _task(SQUARE, sensor_radius_m=15.0), SQUARE)
        rect = derive_patrol_layout(
            _task(WIDE_RECT, sensor_radius_m=15.0), WIDE_RECT)
        self.assertNotEqual(square['count'], rect['count'])
        self.assertAlmostEqual(square['perimeter_m'], 400.0, places=1)
        self.assertAlmostEqual(rect['perimeter_m'], 720.0, places=1)
        self.assertAlmostEqual(square['spacing_m'], rect['spacing_m'],
                               delta=1.5)

    def test_patrol_loop_densifies_beyond_fixed_corners(self):
        for area in (SQUARE, WIDE_RECT):
            for radius in (10.0, 40.0):
                with self.subTest(area=len(area), radius=radius):
                    task = _task(area, sensor_radius_m=radius)
                    _, points, _ = patrol_loop(task)
                    layout = task.params['_patrol_layout_audit']
                    self.assertEqual(len(points), layout['count'])
                    self.assertGreater(len(points), 4,
                                       '不得退回固定四角')
                    self.assertEqual(len(set(points)), len(points))
                    low, high = _spacing(points)
                    self.assertGreater(low, 0.5)
                    self.assertLess(high / max(low, 1e-9), 1.5,
                                    '间距应近似等弧长')

    def test_overlap_parameter_changes_spacing(self):
        dense = derive_patrol_layout(
            _task(SQUARE, sensor_radius_m=20.0,
                  patrol_coverage_overlap=0.5), SQUARE)
        loose = derive_patrol_layout(
            _task(SQUARE, sensor_radius_m=20.0,
                  patrol_coverage_overlap=0.05), SQUARE)
        self.assertGreater(dense['count'], loose['count'])
        with self.assertRaises(PlanningError):
            derive_patrol_layout(
                _task(SQUARE, sensor_radius_m=20.0,
                      patrol_coverage_overlap=1.2), SQUARE)

    def test_revisit_period_can_increase_checkpoint_count(self):
        base = derive_patrol_layout(
            _task(SQUARE, sensor_radius_m=40.0), SQUARE)
        tight = derive_patrol_layout(
            _task(SQUARE, sensor_radius_m=40.0,
                  patrol_revisit_s=20.0, patrol_speed_mps=3.0), SQUARE)
        self.assertGreaterEqual(tight['count'], base['count'])
        self.assertEqual(tight['revisit_s'], 20.0)

    def test_legacy_inputs_without_sensor_keep_vertices(self):
        task = _task(SQUARE)
        _, points, _ = patrol_loop(task)
        self.assertEqual(len(points), 4)
        self.assertNotIn('_patrol_layout_audit', task.params)

    def test_layout_is_deterministic_and_bounded(self):
        first = derive_patrol_layout(
            _task(SQUARE, sensor_radius_m=0.01), SQUARE)
        second = derive_patrol_layout(
            _task(SQUARE, sensor_radius_m=0.01), SQUARE)
        self.assertEqual(first, second)
        self.assertLessEqual(first['count'], 512)
        self.assertTrue(first['capped'])

    def test_class_radius_table_uses_weakest_sensor(self):
        task = _task(SQUARE, sensor_radius_m={'ground': 12.0, 'air': 50.0})
        layout = derive_patrol_layout(task, SQUARE)
        self.assertEqual(layout['sensor_radius_m'], 12.0)


if __name__ == '__main__':
    unittest.main()
