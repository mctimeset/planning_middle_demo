# -*- coding: utf-8 -*-
"""子问题 1：同任务固定翼同向、纵向梯队、追赶限速，不反向抢线。"""
import math
from pathlib import Path
import sys
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from behaviors import make_behavior
from city_nav import NavMap, distance


def _loop(size=400.0):
    half = size / 2.0
    return [[-half, -half], [half, -half], [half, half], [-half, half]]


def _behavior(pids, size=400.0, **params):
    nav = NavMap((-2000, -2000, 2000, 2000), [])
    behavior = make_behavior(
        dict(job_id='PTL-AIR', type='patrol', pos=[0, 0]), nav, list(pids),
        dict(waypoints=_loop(size), cycles=2, air_patrol_speed_mps=30.0,
             **params))
    behavior.set_platform_caps({
        pid: dict(kind='PLANE', can_climb=True, start_z=300.0 + 10 * index)
        for index, pid in enumerate(pids)})
    behavior.speeds = {pid: 40.0 for pid in pids}
    return behavior


def _arc_list(route):
    arc = [0.0]
    for start, end in zip(route, route[1:] + route[:1]):
        arc.append(arc[-1] + distance(start, end))
    return arc


def _point_at(route, arc, station):
    perimeter = arc[-1]
    station %= perimeter
    for index in range(len(route)):
        if arc[index + 1] >= station - 1e-9:
            start, end = route[index], route[(index + 1) % len(route)]
            span = arc[index + 1] - arc[index]
            fraction = (station - arc[index]) / span if span > 1e-9 else 0.0
            return (start[0] + (end[0] - start[0]) * fraction,
                    start[1] + (end[1] - start[1]) * fraction)
    return route[0]


def _signed_area(route):
    total = 0.0
    for start, end in zip(route, route[1:] + route[:1]):
        total += start[0] * end[1] - end[0] * start[1]
    return total / 2.0


class AirPatrolDeconflictionTests(unittest.TestCase):
    def test_stalled_aircraft_reanchors_forward_not_backwards(self):
        behavior = _behavior(['w1'])
        route = behavior.air_routes['w1']
        arc = _arc_list(route)
        previous = arc[10]
        behavior.t = 200.0
        behavior._loop_progress_t['w1'] = 160.0
        pose = (*_point_at(route, arc, arc[6]), 340.0, 0.0)
        behavior._loop_watch_pose['w1'] = (tuple(pose[:2]), 200.0)
        behavior._loop_stall_since['w1'] = 40.0
        behavior._air_arc_prev['w1'] = previous
        behavior._recover_stalled_patrol('w1', pose, route, is_air=True)
        # ``idx`` points one vertex back from the selected re-anchor point.
        # The nearest vertex is 6; the re-anchor must stay within the small
        # 12 m rollback buffer instead of jumping 20 m back to that vertex.
        self.assertGreaterEqual(behavior.idx['w1'], 7,
                                '失速重锚必须沿闭环前向，不能回到反向半环')

    def test_small_area_expands_orbit_to_certified_turn_radius(self):
        half_w, half_h = 60.0, 45.0
        loop = [[-half_w, -half_h], [half_w, -half_h],
                [half_w, half_h], [-half_w, half_h]]
        nav = NavMap((-2000, -2000, 2000, 2000), [])
        nav.enforce_platform_profiles = True
        behavior = make_behavior(
            dict(job_id='PTL-SMALL', type='patrol', pos=[0, 0]), nav,
            ['wing'],
            dict(waypoints=loop, cycles=1, air_patrol_speed_mps=20.0,
                 enforce_platform_profiles=True))
        behavior.set_platform_caps({
            'wing': dict(kind='PLANE', can_climb=True, start_z=300.0)})
        info = behavior.metrics['air_patrol']
        self.assertEqual(info['layout_strategy'], 'spaced')
        self.assertGreater(info['route_expansion_m'], 0.0,
                           '小任务区必须向外扩展可飞航路而不是压小转弯半径')
        self.assertGreaterEqual(info['corner_radius_m'],
                                info['turn_radius_m'] - 1e-6)
        xs = [point[0] for point in behavior.air_routes['wing']]
        ys = [point[1] for point in behavior.air_routes['wing']]
        self.assertGreater(max(xs), half_w)
        self.assertGreater(max(ys), half_h)

    def test_routes_share_direction_and_keep_trail_phases(self):
        pids = ['w1', 'w2', 'w3']
        behavior = _behavior(pids)
        routes = behavior.air_routes
        self.assertEqual(set(routes), set(pids))
        signs = {math.copysign(1, _signed_area(route))
                 for route in routes.values()}
        self.assertEqual(len(signs), 1, '所有固定翼必须同旋向')
        info = behavior.metrics['air_patrol']
        trail = info['trail_spacing_m']
        self.assertGreater(trail, 0.0)
        self.assertFalse(info['trail_spacing_compressed'])
        self.assertGreaterEqual(trail, info['spacing_basis']['hard_floor_m'])
        phases = behavior.air_route_phases
        perimeter = _arc_list(routes[pids[0]])[-1]
        if info['layout_strategy'] == 'spaced':
            for first in pids:
                for second in pids:
                    if first == second:
                        continue
                    gap = (phases[second] - phases[first]) % perimeter
                    self.assertGreaterEqual(
                        gap + 1e-6, trail,
                        '同层起始相位必须保持最小纵向弧长间隔')
        else:
            self.assertIn(info['layout_strategy'],
                          ('altitude_layers', 'ring_expansion',
                           'time_slot_entry'))
            layers = info['altitude_layers']
            if info['layout_strategy'] == 'altitude_layers':
                # Capacity is now derived from the kinematically flyable
                # loop: two aircraft can share a layer when the perimeter
                # supports the full trail spacing.
                self.assertGreaterEqual(len(set(layers.values())), 2)
                for layer in set(layers.values()):
                    members = [pid for pid, value in layers.items()
                               if value == layer]
                    self.assertLessEqual(len(members), 2)
                altitudes = info['layer_altitudes_m']
                self.assertEqual(len(set(altitudes)), len(altitudes))
                self.assertGreaterEqual(
                    min(b - a for a, b in zip(altitudes, altitudes[1:])),
                    19.0, '高度层之间必须有垂直间隔')

    def test_configured_spacing_overrides_default(self):
        behavior = _behavior(['w1', 'w2'], air_trail_spacing_m=150.0)
        info = behavior.metrics['air_patrol']
        expected = max(150.0, info['spacing_basis']['hard_floor_m'])
        self.assertAlmostEqual(info['trail_spacing_m'], expected, places=2)
        self.assertEqual(info['spacing_basis']['configured_floor_m'], 150.0)
        phases = behavior.air_route_phases
        perimeter = _arc_list(behavior.air_routes['w1'])[-1]
        gap = (phases['w2'] - phases['w1']) % perimeter
        if info['layout_strategy'] == 'spaced':
            self.assertAlmostEqual(gap, expected, places=1)

    def test_small_loop_uses_fallback_without_compressing_spacing(self):
        behavior = _behavior(['w1', 'w2', 'w3'], size=40.0)
        info = behavior.metrics['air_patrol']
        self.assertFalse(info['trail_spacing_compressed'])
        self.assertIn(info['layout_strategy'],
                      ('altitude_layers', 'ring_expansion', 'time_slot_entry'))
        self.assertEqual(info['trail_spacing_m'],
                         info['spacing_basis']['effective_m'])
        kinds = [event['kind'] for event in behavior.history]
        self.assertNotIn('air_patrol_spacing_compressed', kinds)
        self.assertTrue(any(kind in kinds for kind in (
            'air_patrol_altitude_layers', 'air_patrol_ring_expanded',
            'air_patrol_time_slot_entry')))
        phases = behavior.air_route_phases
        perimeter = _arc_list(behavior.air_routes['w1'])[-1]
        gaps = sorted((phases[b] - phases[a]) % perimeter
                      for a in phases for b in phases if a != b)
        if info['layout_strategy'] == 'altitude_layers':
            self.assertEqual(len(set(info['layer_altitudes_m'])), 3)
        else:
            self.assertGreater(min(gaps), 0.0, '相位不得重合')

    def test_headway_parameter_lengthens_hard_floor(self):
        short = _behavior(['w1'], trailing_headway_s=1.0)
        long = _behavior(['w1'], trailing_headway_s=6.0)
        short_basis = short.metrics['air_patrol']['spacing_basis']
        long_basis = long.metrics['air_patrol']['spacing_basis']
        self.assertAlmostEqual(
            short_basis['reaction_m'],
            short_basis['cruise_speed_mps'] * 1.0, places=2)
        self.assertAlmostEqual(
            long_basis['reaction_m'],
            long_basis['cruise_speed_mps'] * 6.0, places=2)
        self.assertGreater(long_basis['hard_floor_m'],
                           short_basis['hard_floor_m'])
        self.assertGreater(long.metrics['air_patrol']['trail_spacing_m'],
                           short.metrics['air_patrol']['trail_spacing_m'])

    def test_ring_expansion_before_time_slot(self):
        behavior = _behavior(['w1', 'w2'], size=300.0,
                             air_max_altitude_layers=1)
        info = behavior.metrics['air_patrol']
        self.assertEqual(info['layout_strategy'], 'ring_expansion')
        self.assertGreater(info['ring_expansion_scale'], 1.0)
        self.assertFalse(info['time_slot_entry_delay_s'])
        self.assertGreater(info['ring_expansion_m'], 0.0)
        kinds = [event['kind'] for event in behavior.history]
        self.assertIn('air_patrol_ring_expanded', kinds)

    def test_time_slot_entry_when_altitude_and_ring_unavailable(self):
        behavior = _behavior(['w1', 'w2'], size=300.0,
                             air_max_altitude_layers=1,
                             air_ring_expand_max_m=0.0)
        info = behavior.metrics['air_patrol']
        self.assertEqual(info['layout_strategy'], 'time_slot_entry')
        delays = info['time_slot_entry_delay_s']
        self.assertEqual(set(delays), {'w1', 'w2'})
        self.assertEqual(delays['w1'], 0.0)
        self.assertGreater(delays['w2'], 0.0)
        kinds = [event['kind'] for event in behavior.history]
        self.assertIn('air_patrol_time_slot_entry', kinds)

    def test_follower_throttles_without_touching_platform_speed(self):
        pids = ['lead', 'trail']
        behavior = _behavior(pids, size=4000.0)
        route = behavior.air_routes['lead']
        arc = _arc_list(route)
        trail = behavior.metrics['air_patrol']['trail_spacing_m']
        behavior.phase = '巡逻'
        lead_station = arc[-1] * 0.3
        poses = {
            'lead': (*_point_at(route, arc, lead_station), 0.0),
            'trail': (*_point_at(route, arc,
                                 lead_station - 0.6 * trail), 0.0),
        }
        scales = behavior._air_spacing_speed(
            poses, behavior._air_speed_scales())
        self.assertLess(scales['trail'], scales['lead'])
        self.assertLess(scales['trail'], 1.0)
        self.assertEqual(behavior.speeds, {'lead': 40.0, 'trail': 40.0})
        kinds = [event['kind'] for event in behavior.history]
        self.assertIn('air_patrol_spacing_throttle', kinds)
        # 间隔拉开后限速释放，前机始终不被加速。
        poses['trail'] = (*_point_at(
            route, arc, lead_station - 2.0 * trail), 0.0)
        behavior._air_arc_prev.clear()
        released = behavior._air_spacing_speed(
            poses, behavior._air_speed_scales())
        self.assertAlmostEqual(released['trail'],
                               behavior._air_speed_scales()['trail'])
        self.assertIn('air_patrol_spacing_released',
                      [event['kind'] for event in behavior.history])

    def test_step_applies_spacing_scale_in_patrol_phase(self):
        pids = ['lead', 'trail']
        behavior = _behavior(pids, size=4000.0)
        route = behavior.air_routes['lead']
        arc = _arc_list(route)
        trail = behavior.metrics['air_patrol']['trail_spacing_m']
        behavior.set_phase('巡逻')
        behavior.patrol_started_at = 0.0
        for pid in pids:
            behavior.visits[pid].append(dict(index=0, t=0.0))
        lead_station = arc[-1] * 0.3
        trail_phase = behavior.air_route_phases['trail']
        lead_phase = behavior.air_route_phases['lead']
        poses = {
            'lead': (*_point_at(behavior.air_routes['lead'],
                                _arc_list(behavior.air_routes['lead']),
                                lead_station - lead_phase), 0.0),
            'trail': (*_point_at(behavior.air_routes['trail'],
                                 _arc_list(behavior.air_routes['trail']),
                                 lead_station - 0.55 * trail
                                 - trail_phase), 0.0),
        }
        out = behavior.step(poses, 1.0, 1.0)
        self.assertIn('trail', out['air_speed_scale'])
        self.assertLess(out['air_speed_scale']['trail'],
                        out['air_speed_scale'].get('lead', 1.0))

    def test_steering_target_never_jumps_to_reverse_segment(self):
        behavior = _behavior(['w1'])
        route = behavior.air_routes['w1']
        arc = _arc_list(route)
        station = arc[-1] * 0.25
        base = _point_at(route, arc, station)
        behavior._air_arc_prev['w1'] = station
        # 让行横偏：把位姿推到闭环对侧附近，转向目标仍须留在前向段。
        opposite = _point_at(route, arc, station + arc[-1] * 0.5)
        pose = (opposite[0] * 0.98, opposite[1] * 0.98, 0.0)
        target = behavior._air_steering_target('w1', pose)
        # 前向投影：目标弧长与当前位置的环形差不得为大幅负值。
        best = None
        for index in range(len(route)):
            start, end = route[index], route[(index + 1) % len(route)]
            dx, dy = end[0] - start[0], end[1] - start[1]
            length2 = dx * dx + dy * dy
            fraction = (0.0 if length2 <= 1e-12 else
                        max(0.0, min(1.0, ((target[0] - start[0]) * dx
                                           + (target[1] - start[1]) * dy)
                                     / length2)))
            gap = math.hypot(target[0] - (start[0] + fraction * dx),
                             target[1] - (start[1] + fraction * dy))
            s_now = arc[index] + fraction * math.sqrt(length2)
            if best is None or gap < best[0]:
                best = (gap, s_now)
        delta = best[1] - station
        perimeter = arc[-1]
        if delta < -perimeter * 0.5:
            delta += perimeter
        self.assertGreaterEqual(delta, -12.0 - 1e-6)
        self.assertLess(distance(base, target), perimeter * 0.5)


if __name__ == '__main__':
    unittest.main()
