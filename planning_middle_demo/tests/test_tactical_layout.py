# -*- coding: utf-8 -*-
"""子问题 5：走廊宽度/任务意图驱动队形选择，巡逻扇区可审计。"""
import math
from pathlib import Path
import sys
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from behaviors import make_behavior
from city_nav import NavMap
from formation_motion import build_plan
try:
    from .test_formation_motion import agents, scene
except ImportError:
    from test_formation_motion import agents, scene


class TacticalFormationTests(unittest.TestCase):
    def test_narrow_corridor_keeps_column_with_width_rationale(self):
        crew = agents()
        nav = scene()
        router = nav.route_router
        original = router.profile_segment_free

        def corridor(a, b, agent, *args, **kw):
            for point in (a, b, ((a[0]+b[0])/2, (a[1]+b[1])/2)):
                if abs(point[1]) > 5:
                    return False
            return original(a, b, agent, *args, **kw)

        with patch.object(router, 'profile_segment_free', side_effect=corridor):
            plan = build_plan(crew, {p: (1000, 0) for p in crew}, router,
                              'narrow-tactical',
                              reference=[(-800, 0), (1000, 0)])
        self.assertIsNotNone(plan)
        self.assertEqual(plan.shape, 'column')
        audit = plan.layout_audit
        self.assertTrue(audit['corridor_samples'])
        widths = [row['left_m'] + row['right_m']
                  for row in audit['corridor_samples'].values()]
        self.assertLess(max(widths), 20.0, '狭窄走廊宽度必须被测量出来')
        for change in plan.shape_schedule:
            if change['to_shape'] == 'column':
                self.assertIn('corridor_width_m', change)
                self.assertIn('rationale', change)

    def test_open_area_expands_with_sensor_rationale(self):
        crew = agents()
        nav = scene()
        plan = build_plan(crew, {p: (1000, 0) for p in crew},
                          nav.route_router, 'open-tactical')
        self.assertIsNotNone(plan)
        self.assertTrue(plan.shape_schedule)
        last = plan.shape_schedule[-1]
        self.assertIn(last['to_shape'], ('line', 'wedge'))
        self.assertNotEqual(last['to_shape'], 'column')
        self.assertIn('corridor_width_m', last)
        self.assertIn('rationale', last)
        self.assertGreater(last['corridor_width_m'],
                           last['required_width_m'] - 1e-6)

    def test_search_intent_prefers_line_for_fixed_wings(self):
        crew = agents('PLANE')
        nav = scene()
        plan = build_plan(crew, {p: (0, 0) for p in crew},
                          nav.route_router, 'search-intent', intent='search')
        self.assertIsNotNone(plan)
        self.assertEqual(plan.preferred_shape, 'line')
        self.assertEqual(plan.layout_audit['intent'], 'search')

    def test_transit_intent_prefers_column_on_ground(self):
        crew = agents()
        nav = scene()
        plan = build_plan(crew, {p: (1000, 0) for p in crew},
                          nav.route_router, 'transit-intent', intent='transit')
        self.assertIsNotNone(plan)
        self.assertEqual(plan.preferred_shape, 'column')
        self.assertEqual(plan.layout_audit['intent'], 'transit')

    def test_default_intent_keeps_legacy_preference(self):
        crew = agents('QUAV')
        crew['3'] = __import__('copy').deepcopy(crew['2'])
        crew['3'].pid = '3'
        crew['3'].x -= 10
        nav = scene()
        plan = build_plan(crew, {p: (1000, 0) for p in crew},
                          nav.route_router, 'legacy-intent')
        self.assertEqual(plan.preferred_shape, 'fingertip')
        self.assertIsNone(plan.layout_audit['intent'])

    def test_unknown_formation_intent_is_rejected(self):
        crew = agents()
        nav = scene()
        with self.assertRaises(ValueError):
            build_plan(crew, {p: (1000, 0) for p in crew},
                       nav.route_router, 'bad-intent', intent='assault')

    def test_formation_intent_is_normalized(self):
        crew = agents('PLANE')
        nav = scene()
        plan = build_plan(crew, {p: (1000, 0) for p in crew},
                          nav.route_router, 'normalized-intent',
                          intent=' SEARCH ')
        self.assertIsNotNone(plan)
        self.assertEqual(plan.layout_audit['intent'], 'search')
        self.assertEqual(plan.preferred_shape, 'line')

    def test_patrol_sectors_are_audited_not_equal_split(self):
        nav = NavMap((-2000, -2000, 2000, 2000), [])
        loop = [[-200, -200], [200, -200], [200, 200], [-200, 200]]
        behavior = make_behavior(
            dict(job_id='PTL-SECTOR', type='patrol', pos=[0, 0]), nav,
            ['w1', 'w2', 'w3'],
            dict(waypoints=loop, cycles=1, air_patrol_speed_mps=30.0,
                 air_trail_spacing_m=200.0))
        behavior.set_platform_caps({
            'w1': dict(kind='PLANE', can_climb=True, start_z=300,
                       sensor_range_m=40.0),
            'w2': dict(kind='PLANE', can_climb=True, start_z=310,
                       sensor_range_m=60.0),
            'w3': dict(kind='PLANE', can_climb=True, start_z=320,
                       sensor_range_m=90.0),
        })
        info = behavior.metrics['air_patrol']
        sectors = info['sectors']
        self.assertEqual(set(sectors), {'w1', 'w2', 'w3'})
        # 硬下限由包络/制动/时距推导；空间不足时优先高度分层，禁止
        # 压缩间隔，也不再按整环均分收紧。
        phases = info['start_phases_m']
        route = behavior.air_routes['w1']
        perimeter = sum(math.dist(a, b) for a, b in
                        zip(route, route[1:] + route[:1]))
        self.assertFalse(info['trail_spacing_compressed'])
        self.assertGreaterEqual(info['trail_spacing_m'], 200.0)
        if info['layout_strategy'] == 'spaced':
            self.assertAlmostEqual(
                phases['w2'] - phases['w1'],
                info['trail_spacing_m'], delta=0.5)
            self.assertAlmostEqual(
                phases['w3'] - phases['w2'],
                info['trail_spacing_m'], delta=0.5)
        else:
            self.assertIn(info['layout_strategy'],
                          ('altitude_layers', 'ring_expansion',
                           'time_slot_entry'))
            if info['layout_strategy'] == 'altitude_layers':
                # Three aircraft can share two layers when the flyable loop
                # carries the full trail spacing twice; stacking one per
                # layer is not required.
                layer_ids = set(info['altitude_layers'].values())
                self.assertGreaterEqual(len(layer_ids), 2)
                self.assertEqual(
                    len(set(info['layer_altitudes_m'])), len(layer_ids))
            elif info['layout_strategy'] == 'time_slot_entry':
                self.assertGreater(
                    info['time_slot_entry_delay_s']['w3'], 0.0)
        # 相位间隔必须显著区别于旧点数均分（len(route)//3 个点）。
        legacy_gap = perimeter * (len(route) // 3) / len(route)
        self.assertNotAlmostEqual(
            phases['w2'] - phases['w1'], legacy_gap, delta=1.0)
        # 扇区宽度由各自传感器半径决定：半径不同 → 扇区不同。
        spans = {pid: row['span_m'] for pid, row in sectors.items()}
        self.assertLess(spans['w1'], spans['w2'])
        self.assertLess(spans['w2'], spans['w3'])
        for pid, row in sectors.items():
            self.assertEqual(row['trail_spacing_m'],
                             info['trail_spacing_m'])
            self.assertGreater(row['sensor_radius_m'], 0.0)


if __name__ == '__main__':
    unittest.main()
