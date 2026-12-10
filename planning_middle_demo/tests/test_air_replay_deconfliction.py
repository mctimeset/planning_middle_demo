# -*- coding: utf-8 -*-
"""Fixed-wing replay metrics: spacing, reverse legs, self-crossings.

These tests drive the real behaviour/motion loop (``BehaviorRunner``) rather
than only inspecting planned routes.  They reproduce the two failure shapes
seen in the workbench: repeated tight loops near a station, and two aircraft
whose independent station orbits almost coincide.

A stable orbit necessarily retraces the same closed circle on every lap.
Those near-parallel overlaps are not crossings, so the metric only counts
transverse intersections.  Anything that reverses or cuts through the loop
produces a large crossing angle and is still reported.
"""
import math
from pathlib import Path
import sys
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from behavior_runtime import BehaviorRunner
from behaviors import Behavior, make_behavior
from city_nav import NavMap, distance
from motion_contract import envelope


def _orient(p, q, r):
    return ((q[0] - p[0]) * (r[1] - p[1])
            - (q[1] - p[1]) * (r[0] - p[0]))


def _segments_cross(a, b, c, d):
    def on_segment(p, q, r):
        return (min(p[0], r[0]) - 1e-9 <= q[0] <= max(p[0], r[0]) + 1e-9
                and min(p[1], r[1]) - 1e-9 <= q[1] <= max(p[1], r[1]) + 1e-9)

    o1, o2 = _orient(a, b, c), _orient(a, b, d)
    o3, o4 = _orient(c, d, a), _orient(c, d, b)
    if o1 * o2 < -1e-9 and o3 * o4 < -1e-9:
        return True
    return ((abs(o1) <= 1e-9 and on_segment(a, c, b))
            or (abs(o2) <= 1e-9 and on_segment(a, d, b))
            or (abs(o3) <= 1e-9 and on_segment(c, a, d))
            or (abs(o4) <= 1e-9 and on_segment(c, b, d)))


def _crossing_angle(a, b, c, d):
    ax, ay = b[0] - a[0], b[1] - a[1]
    bx, by = d[0] - c[0], d[1] - c[1]
    na, nb = math.hypot(ax, ay), math.hypot(bx, by)
    if na < 1e-9 or nb < 1e-9:
        return 0.0
    cosine = max(-1.0, min(1.0, (ax * bx + ay * by) / (na * nb)))
    angle = math.degrees(math.acos(cosine))
    return min(angle, 180.0 - angle)


def _self_crossings(track, gap=8, min_angle_deg=20.0):
    count = 0
    for i in range(len(track) - 1):
        a, b = track[i], track[i + 1]
        if distance(a, b) < 1e-6:
            continue
        for j in range(i + gap + 1, len(track) - 1):
            c, d = track[j], track[j + 1]
            if distance(c, d) < 1e-6:
                continue
            if (_segments_cross(a, b, c, d)
                    and _crossing_angle(a, b, c, d) >= min_angle_deg):
                count += 1
    return count


def _reverse_legs(track):
    count = 0
    for index in range(1, len(track) - 1):
        ax, ay = (track[index][0] - track[index - 1][0],
                  track[index][1] - track[index - 1][1])
        bx, by = (track[index + 1][0] - track[index][0],
                  track[index + 1][1] - track[index][1])
        if math.hypot(ax, ay) < 1e-6 or math.hypot(bx, by) < 1e-6:
            continue
        if ax * bx + ay * by < 0.0:
            count += 1
    return count


def _simultaneous_crossing_points(track_a, track_b, window=5):
    """Planar crossings of two tracks within a five-second window.

    The replay stores one sample per simulated second.  Comparing much wider
    windows would count two aircraft retracing the same patrol loop minutes
    apart as a crossing.
    """
    points = []
    for i in range(len(track_a) - 1):
        for j in range(max(0, i - window), min(len(track_b) - 1,
                                              i + window + 1)):
            if _segments_cross(track_a[i], track_a[i + 1],
                               track_b[j], track_b[j + 1]):
                points.append((i, j))
    return points


def _simultaneous_crossings(track_a, track_b, window=5):
    return len(_simultaneous_crossing_points(track_a, track_b, window))


def _min_separation(track_a, track_b, start=0):
    return min(
        math.hypot(track_a[t][0] - track_b[t][0],
                   track_a[t][1] - track_b[t][1])
        for t in range(start, len(track_a)))


def _safety_separation(kind='PLANE'):
    body = float(envelope(kind)['footprint_radius_m'])
    return 2.0 * body + 10.0


class _StationOrbitBehavior(Behavior):
    kind = 'recon'

    def __init__(self, job, nav, pids, params=None, centers=None):
        super().__init__(job, nav, pids, params or {})
        self.centers = dict(centers or {})

    def step(self, poses, t, dt):
        self.t = t
        return dict(
            targets={pid: list(self.centers.get(pid, poses[pid][:2]))
                     for pid in self.pids},
            loiter_radius={pid: 12.0 for pid in self.pids},
            phase='station',
            done=False)


class FixedWingReplayTests(unittest.TestCase):
    def _nav(self):
        nav = NavMap((-2000, -2000, 2000, 2000), [])
        nav.enforce_platform_profiles = True
        return nav

    def _orbit_replay(self, seconds=180.0):
        centers = {
            'plane_a': (-985.0, -1041.0),
            'plane_b': (-1010.0, -1016.0),
        }
        params = dict(
            enforce_platform_profiles=True,
            air_orbit_speed_mps=6.0,
            air_bank_deg=15.0,
        )
        behavior = _StationOrbitBehavior(
            dict(job_id='AIR-ORBIT', type='recon', pos=[-1000.0, -1030.0]),
            self._nav(), list(centers), params, centers=centers)
        behavior.set_platform_caps({
            'plane_a': dict(kind='PLANE', can_climb=True, start_z=340.0,
                            speed=28.3),
            'plane_b': dict(kind='PLANE', can_climb=True, start_z=320.0,
                            speed=28.3),
        })
        behavior.speeds = {'plane_a': 28.3, 'plane_b': 28.3}
        runner = BehaviorRunner(
            behavior.nav, behavior,
            {'plane_a': (-1230.0, -880.0, -2.3),
             'plane_b': (-1200.0, -850.0, -2.2)},
            speeds={'plane_a': 28.3, 'plane_b': 28.3},
            caps={
                'plane_a': dict(kind='PLANE', can_climb=True, start_z=340.0),
                'plane_b': dict(kind='PLANE', can_climb=True, start_z=320.0),
            })
        tracks = {pid: [] for pid in centers}
        for _ in range(int(seconds)):
            runner.step()
            for pid in tracks:
                agent = runner.agents[pid]
                tracks[pid].append((agent.x, agent.y, agent.z))
        return behavior, runner, tracks

    def test_nearby_fixed_wing_stations_share_concentric_orbits(self):
        behavior, runner, tracks = self._orbit_replay(150.0)
        events = [event for event in runner.events
                  if event.get('kind') == 'air_orbit_coordinated']
        self.assertTrue(events, '邻近站点的盘旋必须留下协同事件')
        loiters = [runner.agents[pid].loiter
                   for pid in ('plane_a', 'plane_b')]
        self.assertTrue(all(loiter is not None for loiter in loiters))
        self.assertAlmostEqual(loiters[0].center[0], loiters[1].center[0],
                               places=3)
        self.assertAlmostEqual(loiters[0].center[1], loiters[1].center[1],
                               places=3)
        self.assertEqual(loiters[0].direction, loiters[1].direction,
                         '同心航线的旋向必须一致')
        radii = sorted(loiter.radius for loiter in loiters)
        self.assertGreaterEqual(radii[1] - radii[0],
                                _safety_separation() - 0.5,
                                '同心航线之间必须有径向安全间隔')
        start = int(len(tracks['plane_a']) * 0.4)
        minimum = _min_separation(tracks['plane_a'], tracks['plane_b'], start)
        self.assertGreaterEqual(minimum, _safety_separation() - 0.5,
                                '稳定盘旋阶段两机水平间距不足')
        for pid in tracks:
            track = [(point[0], point[1]) for point in tracks[pid]]
            self.assertEqual(_self_crossings(track), 0,
                             '%s 的盘旋航迹出现横向自交' % pid)
            self.assertLessEqual(_reverse_legs(track), 2,
                                 '%s 的盘旋出现反向航段' % pid)
        planar_a = [(p[0], p[1]) for p in tracks['plane_a']]
        planar_b = [(p[0], p[1]) for p in tracks['plane_b']]
        self.assertEqual(
            _simultaneous_crossings(planar_a[start:], planar_b[start:]),
            0, '稳定盘旋阶段两机在同一时刻的二维航迹发生交叉')
        for left, right in _simultaneous_crossing_points(planar_a, planar_b):
            # An entry crossover is acceptable only because the two wings are
            # flying different altitude layers; a same-altitude crossover is
            # a real conflict and fails here.
            self.assertGreaterEqual(
                abs(tracks['plane_a'][left][2] - tracks['plane_b'][right][2]),
                15.0, '同高度入环航迹交叉')
        # During entry the stations are only ~40 m apart and both aircraft
        # converge on the shared centre.  Horizontal separation alone is not
        # the collision criterion there; the 20 m altitude layer is.
        minimum_3d = min(
            math.dist(tracks['plane_a'][t], tracks['plane_b'][t])
            for t in range(len(tracks['plane_a'])))
        self.assertGreaterEqual(minimum_3d, 15.0,
                                '入环阶段三维间隔不足')

    def test_rebuilt_orbit_keeps_the_same_ring(self):
        behavior, runner, _tracks = self._orbit_replay(30.0)
        before = {pid: (runner.agents[pid].loiter.center,
                        runner.agents[pid].loiter.radius,
                        runner.agents[pid].loiter.direction)
                  for pid in ('plane_a', 'plane_b')}
        for pid in ('plane_a', 'plane_b'):
            agent = runner.agents[pid]
            agent.loiter = None
            runner._set_air_loiter(agent, behavior.centers[pid], 12.0)
        after = {pid: (runner.agents[pid].loiter.center,
                       runner.agents[pid].loiter.radius,
                       runner.agents[pid].loiter.direction)
                 for pid in ('plane_a', 'plane_b')}
        for pid in before:
            self.assertAlmostEqual(before[pid][1], after[pid][1], places=2,
                                   msg='重建盘旋不得让半径逐次外扩')
            self.assertEqual(before[pid][2], after[pid][2],
                             '重建盘旋不得反向')
        tracks = {pid: [] for pid in before}
        for _ in range(90):
            runner.step()
            for pid in tracks:
                agent = runner.agents[pid]
                tracks[pid].append((agent.x, agent.y))
        self.assertGreaterEqual(
            _min_separation(tracks['plane_a'], tracks['plane_b'], 20),
            _safety_separation() - 0.5, '重新入环后间距不足')
        for pid, track in tracks.items():
            self.assertEqual(_self_crossings(track), 0,
                             '%s 的重新入环出现横向自交' % pid)

    def test_patrol_replay_keeps_trail_and_has_no_crossing(self):
        half = 200.0
        loop = [[-half, -half], [half, -half], [half, half], [-half, half]]
        behavior = make_behavior(
            dict(job_id='PTL-REPLAY', type='patrol', pos=[0, 0]),
            self._nav(), ['lead', 'trail'],
            dict(waypoints=loop, cycles=2, air_patrol_speed_mps=30.0,
                 enforce_platform_profiles=True))
        behavior.set_platform_caps({
            pid: dict(kind='PLANE', can_climb=True,
                      start_z=340.0 + 20 * index, speed=28.3)
            for index, pid in enumerate(('lead', 'trail'))})
        behavior.speeds = {'lead': 28.3, 'trail': 28.3}
        route = behavior.air_routes['lead']
        arc = [0.0]
        for start, end in zip(route, route[1:] + route[:1]):
            arc.append(arc[-1] + distance(start, end))
        perimeter = arc[-1]

        def point_at(station):
            station %= perimeter
            for index in range(len(route)):
                if arc[index + 1] >= station - 1e-9:
                    start, end = route[index], route[(index + 1) % len(route)]
                    span = arc[index + 1] - arc[index]
                    fraction = ((station - arc[index]) / span
                                if span > 1e-9 else 0.0)
                    return (start[0] + (end[0] - start[0]) * fraction,
                            start[1] + (end[1] - start[1]) * fraction)
            return route[0]

        starts = {}
        for pid in ('lead', 'trail'):
            station = behavior.air_route_phases[pid]
            point = point_at(station)
            ahead = point_at(station + 5.0)
            starts[pid] = (point[0], point[1],
                           math.atan2(ahead[1] - point[1],
                                      ahead[0] - point[0]))
        runner = BehaviorRunner(
            behavior.nav, behavior, starts,
            speeds={'lead': 28.3, 'trail': 28.3},
            caps={
                'lead': dict(kind='PLANE', can_climb=True, start_z=340.0),
                'trail': dict(kind='PLANE', can_climb=True, start_z=360.0),
            })
        tracks = {'lead': [], 'trail': []}
        for _ in range(180):
            runner.step()
            for pid in tracks:
                agent = runner.agents[pid]
                tracks[pid].append((agent.x, agent.y))
        trail = behavior.metrics['air_patrol']['trail_spacing_m']
        self.assertGreaterEqual(trail, 0.0)
        minimum = _min_separation(tracks['lead'], tracks['trail'])
        # The trail spacing is arc length along the loop.  At a rounded
        # corner the Euclidean distance between two stations is smaller than
        # that arc; the safety floor is therefore the platform envelope, not
        # the along-route headway.
        self.assertGreaterEqual(minimum, _safety_separation(),
                                '固定翼巡逻最小水平间距不足')
        self.assertEqual(
            _simultaneous_crossings(tracks['lead'], tracks['trail']),
            0, '固定翼巡逻出现同一时刻的航迹交叉')
        for pid, track in tracks.items():
            self.assertEqual(_self_crossings(track), 0,
                             '%s 的巡逻航迹出现横向自交' % pid)
            self.assertLessEqual(_reverse_legs(track), 2,
                                 '%s 的巡逻出现反向航段' % pid)


if __name__ == '__main__':
    unittest.main()
