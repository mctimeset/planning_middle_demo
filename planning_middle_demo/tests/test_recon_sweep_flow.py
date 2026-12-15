"""Exercise arrival, sensing, coordinated sweeps and localization in motion."""
import math
import unittest

from behaviors import AreaReconBehavior
from behavior_runtime import BehaviorRunner
from city_nav import NavMap


class ReconSweepFlowTests(unittest.TestCase):
    def make_behavior(self, tracking=False):
        params = dict(area=[[-120, -120], [120, -120], [120, 120], [-120, 120]],
                      search_starts={'a': [-60, -100], 'b': [60, -100]},
                      search_strategy='parallel_sweep', cell=8, search_limit_s=240,
                      sensor_radius_m=35, coverage_target=.95,
                      air_altitude={'a': 60, 'b': 80}, air_search_speed_mps=12)
        if tracking:
            params['tracking_target'] = dict(target_id='X', start=[0, 0], goal=[145, 0],
                speed_mps=3, move_after_s=2, track_outside_s=2,
                stop_hold_s=3, until_stopped=True, move_after_contact=True)
        b = AreaReconBehavior(dict(job_id='RCN', pos=[0, 0]),
                              NavMap((-400, -400, 400, 400), []), ['a', 'b'], params)
        caps = {p: dict(kind='QUAV', can_climb=True, start_z=z)
                for p, z in [('a', 60), ('b', 80)]}
        b.set_platform_caps(caps)
        return b, caps

    def test_sweep_strips_cover_owned_cells_with_margin(self):
        b, _ = self.make_behavior()
        for cell, pid in b.sector.items():
            route = b.sweep_routes[pid]
            # Every owned cell lies within the sensing disc on a planned leg.
            from interop.geometry import point_segment_distance
            gap = min(point_segment_distance(cell, a, z)
                      for a, z in zip(route, route[1:]))
            self.assertLess(gap, b.sensor_radii[pid])
        self.assertTrue(all(x < 0 for x, y in b.sweep_routes['a']))
        self.assertTrue(all(x > 0 for x, y in b.sweep_routes['b']))
        self.assertGreater(len(b.sweep_routes['a']), 2)

    def test_altitude_and_entry_are_required_before_sensing(self):
        b, _ = self.make_behavior(tracking=True)
        b.current_altitudes = {'a': 0, 'b': 0}
        b.step({'a': (0, 0, 0), 'b': (10, 0, 0)}, 0, .1)
        self.assertFalse(b.search_arrivals)
        self.assertFalse(b.explored)
        self.assertIsNone(b.detected_at)
        b.current_altitudes = {'a': 60, 'b': 80}
        out = b.step({'a': (-300, 0, 0), 'b': (-300, 10, 0)}, 1, .1)
        self.assertFalse(b.search_arrivals)
        self.assertEqual(out['loiter_radius'], {})

    def test_completed_sweep_keeps_pursuing_missed_cells(self):
        b, _ = self.make_behavior()
        pid = 'a'
        route = b.sweep_routes[pid]
        b.sweep_indices[pid] = len(route)-1
        missed = min(q for q in b.cells if b.sector[q] == pid)
        b.unknown = {missed}
        b.claimed = {p: None for p in b.pids}
        self.assertEqual(b._sweep_target(pid, (*route[-1], 0)), missed)
        # Leaving the last endpoint to fill a gap must not restart that leg.
        self.assertEqual(b._sweep_target(pid, (route[-1][0], 0, 0)), missed)
        self.assertEqual(b.sweep_indices[pid], len(route))

    def test_sweep_advances_at_the_coordinated_safe_waypoint(self):
        b, _ = self.make_behavior()
        first = b.sweep_routes['a'][0]
        safe = [first[0], first[1]+12]
        b.set_effective_target('a', first, safe)
        self.assertEqual(b._sweep_target('a', (*safe, 0)), b.sweep_routes['a'][1])
        self.assertEqual(b.sweep_indices['a'], 1)

    def test_unobservable_target_never_produces_a_location(self):
        b, _ = self.make_behavior(tracking=True)
        b.search_arrivals = {'a': 0, 'b': 0}
        b.coverage_reached = True
        for t in range(10):
            b.t = t
            b._track_target({'a': (-110, -110, 0), 'b': (110, -110, 0)}, 1)
        self.assertIsNone(b.detected_at)
        self.assertFalse(b.track_complete)

    def test_fixed_wing_requests_hover_capable_localization(self):
        b, _ = self.make_behavior(tracking=True)
        b.platform_caps['a'].update(kind='PLANE')
        b.params['enforce_flight_envelope'] = True
        b.tracking_target.update(until_stopped=False)
        b.search_arrivals = {'a': 0, 'b': 0}
        b.coverage_reached = True
        b.detected_at = 0
        b.track_move_started_at = 0
        b.track_pid = 'a'
        b.t = 100
        b.speeds = {'a': 46.3, 'b': 12}
        b._track_target({'a': (145, 0, 0), 'b': (0, -110, 0)}, 1)
        self.assertEqual(b.track_pid, 'b')
        self.assertFalse(b.track_complete)

    def test_real_sweep_then_localization_requires_sensor_contact(self):
        b, caps = self.make_behavior(tracking=True)
        runner = BehaviorRunner(b.nav, b, {'a': [-250, -100], 'b': [-250, -60]},
                                speeds={'a': 12, 'b': 12}, caps=caps)
        events = []
        original = b.emit
        def record(kind, **payload):
            if kind in ('target_detected', 'recon_track_report', 'target_localized'):
                p = runner.agents[payload['pid']]
                self.assertLessEqual(math.dist((p.x, p.y), payload['pos']),
                                     b.sensor_radii[p.pid] + 1e-6)
            events.append(kind)
            original(kind, **payload)
        b.emit = record
        for _ in range(420):
            if runner.step():
                break
        self.assertTrue(b.done, b.debug())
        self.assertTrue(b.track_complete, b.result)
        self.assertGreaterEqual(b.coverage(), .95)
        self.assertIn('target_localized', events)
        self.assertLess(events.index('recon_search_arrived'), events.index('target_detected'))
        self.assertNotIn('air_search_station', events)


if __name__ == '__main__':
    unittest.main()
