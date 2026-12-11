# -*- coding: utf-8 -*-
"""外围层默认不进入对空威胁区：移心优先、不整圈收缩、显式授权可进入。"""
import math
from pathlib import Path
import sys
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

import city_nav
from behaviors import ContainmentBehavior


RECT = [[0, 0], [100, 0], [100, 100], [0, 100]]
THREAT = dict(id='AIR-T',
              polygon=[(110, 110), (150, 110), (150, 150), (110, 150)])
ROLES = {'p1': 'boundary:1/1', 'p2': 'gate:G1',
         'p3': 'intercept:standby', 'p4': 'air:watch'}


def _behavior(**overrides):
    nav = city_nav.NavMap((-500, -500, 500, 500), [THREAT], radius=1.0)
    nav.air_threat_map = city_nav.NavMap(
        (-500, -500, 500, 500), [THREAT], radius=1.0)
    params = dict(
        area=RECT,
        gates=[dict(gate_id='G1', point=[50, 0], width=10,
                    direction=[0, 1])],
        roles=dict(ROLES), standoff_m=10.0, gate_standoff_m=6.0,
        sensor_radius_m=45.0, duration_s=10.0, intruders=[])
    params.update(overrides)
    return ContainmentBehavior(
        dict(job_id='SEC-THREAT', pos=[50, 50]), nav,
        list(ROLES), params), nav


def _ring(center, radius, count=360):
    for index in range(count):
        angle = 2.0 * math.pi * index / count
        yield (center[0] + radius * math.cos(angle),
               center[1] + radius * math.sin(angle))


class ContainmentOuterThreatTests(unittest.TestCase):
    def test_default_shifts_orbit_center_without_shrinking_radius(self):
        behavior, nav = _behavior()
        self.assertEqual(behavior.air_layer_mode, 'outer_ring')
        self.assertEqual(behavior.outer_orbit_threat_policy, 'avoid')
        self.assertFalse(behavior.outer_orbit_threat_overlap)
        self.assertAlmostEqual(
            behavior.air_orbit_radius_effective_m,
            behavior.air_orbit_radius_m, places=6,
            msg='外围层不得用整圈收缩避让威胁')
        self.assertGreater(behavior.outer_orbit_center_shift_m, 0.0)
        self.assertNotEqual(behavior.air_orbit_center, behavior.center)
        self.assertEqual(behavior.posts['p4'], behavior.air_orbit_center)
        for point in _ring(behavior.air_orbit_center,
                           behavior.air_orbit_radius_effective_m):
            self.assertTrue(nav.air_threat_map.free(point, radius=3.0),
                            '移心后整圈仍须在威胁区外')
        kinds = [event['kind'] for event in behavior.history]
        self.assertIn('outer_patrol_center_shifted', kinds)
        self.assertNotIn('air_orbit_adjusted', kinds)

    def test_entry_authorization_keeps_original_center(self):
        behavior, _ = _behavior(outer_allow_threat_entry=True)
        self.assertEqual(behavior.outer_orbit_threat_policy,
                         'entry_authorized')
        self.assertEqual(behavior.outer_orbit_center_shift_m, 0.0)
        self.assertEqual(behavior.air_orbit_center, behavior.center)
        self.assertAlmostEqual(
            behavior.air_orbit_radius_effective_m,
            behavior.air_orbit_radius_m, places=6)
        kinds = [event['kind'] for event in behavior.history]
        self.assertIn('outer_patrol_entry_authorized', kinds)

    def test_unresolved_overlap_is_audited_without_shrinking(self):
        behavior, _ = _behavior(outer_patrol_max_shift_m=5.0)
        self.assertEqual(behavior.outer_orbit_threat_policy, 'avoid')
        self.assertTrue(behavior.outer_orbit_threat_overlap)
        self.assertAlmostEqual(
            behavior.air_orbit_radius_effective_m,
            behavior.air_orbit_radius_m, places=6)
        kinds = [event['kind'] for event in behavior.history]
        self.assertIn('outer_patrol_threat_overlap_unresolved', kinds)

    def test_legacy_explicit_radius_keeps_shrink_semantics(self):
        behavior, _ = _behavior(air_orbit_radius_m=113.2)
        self.assertEqual(behavior.air_layer_mode, 'legacy_center_orbit')
        self.assertLess(behavior.air_orbit_radius_effective_m,
                        behavior.air_orbit_radius_m)
        self.assertIn('air_orbit_adjusted',
                      [event['kind'] for event in behavior.history])


if __name__ == '__main__':
    unittest.main()
