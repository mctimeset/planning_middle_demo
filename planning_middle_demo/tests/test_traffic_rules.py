# -*- coding: utf-8 -*-
"""Stage-2 traffic rules: overtaking, oncoming pairs, holds and reservations."""
import math
import unittest
from types import SimpleNamespace as NS

from behavior_runtime import AgentState
from fleet import kind_of
from interop.corridor import (CorridorReservations, corridor_cells,
                              overlap_windows)
from interop.initial_spread import spread_overlapping_starts
from motion_contract import advance_stoppable, envelope
from traffic_contract import (TRAFFIC_WAIT_TIMEOUT_S, diagnose_deadlock,
                              overtake_clearance, right_of_way, safe_speed,
                              separated, traffic_wait_expired)


def ground(pid, x, y, yaw=0.0, speed=5.0, kind='UGV', target=None):
    agent = AgentState(pid, x, y, yaw=yaw, speed=speed, kind=kind,
                       target=target)
    return agent


def drive(agent, goal, dt=.1):
    agent.path = [(agent.x, agent.y), tuple(goal)]
    agent.follow = NS(index=1, done=False, replan=False)
    agent.target = tuple(goal)


class RightOfWayTests(unittest.TestCase):
    def test_oncoming_pair_has_exactly_one_yielding_body(self):
        east = ground('a', 0, 0, yaw=0.0, kind='TANK')
        west = ground('b', 40, 0.4, yaw=math.pi, kind='TANK')
        east.target = (100, 0)
        west.target = (-100, 0)
        self.assertNotEqual(right_of_way(east, west), right_of_way(west, east))
        self.assertEqual(right_of_way(east, west), False)
        self.assertEqual(right_of_way(west, east), True)

    def test_crossing_yields_to_the_body_on_the_right(self):
        east = ground('a', 0, 0, yaw=0.0)
        southbound = ground('b', 20, -20, yaw=math.pi / 2)
        # Southbound body approaches from the east side: it is on east's right,
        # so east gives way and southbound keeps rolling.
        self.assertTrue(right_of_way(east, southbound))
        self.assertFalse(right_of_way(southbound, east))

    def test_same_flow_keeps_the_leader_and_priority_overrides_the_rest(self):
        leader = ground('a', 20, 0, yaw=0.0)
        follower = ground('b', 0, 0, yaw=0.0)
        leader.target = (200, 0)
        follower.target = (200, 0)
        self.assertTrue(right_of_way(follower, leader))
        self.assertFalse(right_of_way(leader, follower))
        follower.traffic_priority = 5.0
        self.assertFalse(right_of_way(follower, leader))
        self.assertTrue(right_of_way(leader, follower))

    def test_safe_speed_stops_the_yielding_oncoming_body_only(self):
        east = ground('a', 0, 0, yaw=0.0, kind='TANK')
        west = ground('b', 45, 0.2, yaw=math.pi, kind='TANK')
        east.target = (100, 0)
        west.target = (-100, 0)
        self.assertGreater(safe_speed(east, [west], 15.0), 0.0)
        self.assertEqual(safe_speed(west, [east], 15.0), 0.0)


class OvertakeTests(unittest.TestCase):
    def test_narrow_lane_cannot_pass_with_an_oncoming_body(self):
        self.assertFalse(overtake_clearance(
            'TANK', 'TANK', ['TANK'], corridor_width_m=12.0))
        self.assertTrue(overtake_clearance(
            'TANK', 'TANK', ['TANK'], corridor_width_m=40.0))
        self.assertFalse(overtake_clearance(
            'TANK', 'TANK', [], corridor_width_m=12.0))
        self.assertTrue(overtake_clearance(
            'UGV', 'UGV', [], corridor_width_m=12.0))
        self.assertTrue(overtake_clearance(
            'UGV', 'UGV', ['UGV'], corridor_width_m=None))

    def test_fast_follower_never_cuts_through_a_slower_leader(self):
        leader = ground('a', 30.0, 0.0, yaw=0.0, speed=3.0)
        follower = ground('b', 0.0, 0.0, yaw=0.0, speed=5.0)
        drive(leader, (400.0, 0.0))
        drive(follower, (400.0, 0.0))
        leader.ground_v = 3.0
        minimum = 1e9
        for _ in range(600):
            before = (leader.x, leader.y, 0.0, leader.yaw)
            leader_after = (leader.x + 3.0 * .1, leader.y, 0.0, leader.yaw)
            speed = safe_speed(follower, [leader], 5.0)
            after = (follower.x, follower.y, 0.0, follower.yaw)
            advance_stoppable(follower, .1, speed,
                              segment_free=lambda a, b: True)
            now = (follower.x, follower.y, 0.0, follower.yaw)
            self.assertTrue(separated(before, leader_after, leader,
                                      after, now, follower))
            minimum = min(minimum, math.hypot(
                follower.x - leader_after[0], follower.y - leader_after[1]))
            leader.x = leader_after[0]
            leader.path = [(leader.x, leader.y), (400.0, 0.0)]
        self.assertLess(follower.x, leader.x)
        self.assertGreater(follower.x, 5.0)
        self.assertGreaterEqual(minimum, 2 * envelope('UGV')[
            'footprint_radius_m'] - 1e-6)

    def test_meeting_waits_instead_of_stacking_and_can_degrade(self):
        east = ground('a', 0, 0, yaw=0.0, kind='TANK')
        west = ground('b', 40, 0.0, yaw=math.pi, kind='TANK')
        drive(east, (100, 0))
        drive(west, (-100, 0))
        for _ in range(200):
            east_speed = safe_speed(east, [west], 15.0)
            west_speed = safe_speed(west, [east], 15.0)
            before = (east.x, east.y, 0.0, east.yaw)
            advance_stoppable(east, .1, east_speed,
                              segment_free=lambda a, b: True)
            self.assertTrue(separated(
                before, (east.x, east.y, 0.0, east.yaw), east,
                (west.x, west.y, 0.0, west.yaw),
                (west.x, west.y, 0.0, west.yaw), west))
            before = (west.x, west.y, 0.0, west.yaw)
            advance_stoppable(west, .1, west_speed,
                              segment_free=lambda a, b: True)
            self.assertTrue(separated(
                before, (west.x, west.y, 0.0, west.yaw), west,
                (east.x, east.y, 0.0, east.yaw),
                (east.x, east.y, 0.0, east.yaw), east))
        self.assertEqual(safe_speed(east, [west], 15.0), 0.0)
        east._traffic_wait = TRAFFIC_WAIT_TIMEOUT_S + 1.0
        east._traffic_recovery = dict(failed=True)
        self.assertTrue(traffic_wait_expired(east))
        east._traffic_recovery = dict(failed=False)
        self.assertFalse(traffic_wait_expired(east))


class HoldAndDeadlockTests(unittest.TestCase):
    def test_settled_body_is_not_pushed_and_the_other_body_goes_around(self):
        parked = ground('a', 25.0, 0.0, speed=3.0)
        parked.target = (25.0, 0.0)
        parked.arrive_tol = 0.45
        parked.ground_v = 0.0
        mover = ground('b', 0.0, 0.0, speed=3.0)
        drive(mover, (60.0, 0.0))
        router = NS(profile_segment_free=lambda *args: True)
        from traffic_contract import local_detour
        self.assertTrue(local_detour(mover, [parked], router))
        still = (parked.x, parked.y)
        arrived = False
        for _ in range(900):
            before = (mover.x, mover.y, 0.0, mover.yaw)
            advance_stoppable(mover, .1, safe_speed(mover, [parked], 3.0),
                              segment_free=lambda a, b: True)
            self.assertTrue(separated(
                before, (mover.x, mover.y, 0.0, mover.yaw), mover,
                (parked.x, parked.y, 0.0, parked.yaw),
                (parked.x, parked.y, 0.0, parked.yaw), parked))
            if mover.follow.done:
                arrived = True
                break
        self.assertEqual((parked.x, parked.y), still)
        self.assertTrue(arrived, (mover.x, mover.y, mover.follow))
        for a, b in zip(mover.path, mover.path[1:]):
            self.assertGreaterEqual(
                _point_segment_distance(still, a, b),
                envelope('UGV')['footprint_radius_m'] * 2 + 0.25 - 1e-6)

    def test_mutual_wait_is_reported_with_cycle_and_blocked_segment(self):
        east = ground('a', 0, 0, yaw=0.0)
        west = ground('b', 20, 0.3, yaw=math.pi)
        east._traffic_wait = west._traffic_wait = 8.0
        east._traffic_last_blocker = 'b'
        west._traffic_last_blocker = 'a'
        report = diagnose_deadlock({'a': east, 'b': west})
        self.assertIsNotNone(report)
        self.assertEqual(sorted(report['cycle']), ['a', 'b'])
        self.assertEqual(report['waits'], {'a': 'b', 'b': 'a'})
        self.assertEqual(len(report['blocked_segment']), 2)
        east._traffic_last_blocker = None
        self.assertIsNone(diagnose_deadlock({'a': east, 'b': west}))


def _point_segment_distance(point, start, end):
    dx, dy = end[0] - start[0], end[1] - start[1]
    norm = dx * dx + dy * dy
    if norm <= 1e-12:
        return math.hypot(point[0] - start[0], point[1] - start[1])
    u = max(0.0, min(1.0, ((point[0] - start[0]) * dx
                           + (point[1] - start[1]) * dy) / norm))
    return math.hypot(point[0] - (start[0] + u * dx),
                      point[1] - (start[1] + u * dy))


class CorridorReservationTests(unittest.TestCase):
    def test_cells_keep_arc_entry_and_exit(self):
        cells = corridor_cells([(0, 0), (100, 0)], cell_m=10)
        self.assertGreaterEqual(len(cells), 10)
        self.assertTrue(all(entry[2] < entry[3] for entry in cells.values()))

    def test_oncoming_and_crossing_flows_are_deferred(self):
        reservations = CorridorReservations(cell_m=10)
        reservations.reserve([(0, 0), (100, 0)], 0.0, 10.0, 'a')
        start = reservations.next_free_start(
            [(100, 0), (0, 0)], 1.0, 10.0, 'b')
        self.assertGreater(start, 1.0 + 1e-6)
        self.assertEqual(reservations.conflicts(
            [(100, 0), (0, 0)], start, 10.0, 'b'), [])
        crossing = reservations.next_free_start(
            [(50, -60), (50, 60)], 1.0, 8.0, 'c')
        self.assertGreater(crossing, 1.0)

    def test_same_flow_convoy_keeps_its_slot(self):
        reservations = CorridorReservations(cell_m=10)
        reservations.reserve([(0, 0), (100, 0)], 0.0, 10.0, 'a')
        self.assertEqual(reservations.next_free_start(
            [(5, 0), (105, 0)], 1.0, 10.0, 'b'), 1.0)

    def test_overlap_diagnostic_finds_crossing_assignments(self):
        def assignment(unit, path, start_s, travel_s):
            return NS(unit_id=unit, path=path, start_s=start_s,
                      travel_s=travel_s, subtask_id=unit + '-1')
        rows = [
            assignment('a', [(0, 0), (100, 0)], 10.0, 10.0),
            assignment('b', [(50, -60), (50, 60)], 10.0, 10.0),
        ]
        found = overlap_windows(rows)
        self.assertTrue(found)
        self.assertEqual(found[0]['unit_id'], 'b')
        self.assertEqual(found[0]['other_unit'], 'a')


class InitialSpreadTests(unittest.TestCase):
    def scenario(self):
        return dict(
            _meta=dict(cell_size_m=1.0),
            platforms=[
                dict(robot_no=21, pos=[-10.0, -7.5], _start_z=0.0),
                dict(robot_no=22, pos=[-10.0, -2.5], _start_z=0.0),
                dict(robot_no=23, pos=[-10.0, 2.5], _start_z=0.0),
                dict(robot_no=24, pos=[-10.0, 7.5], _start_z=0.0),
                dict(robot_no=1, pos=[0.0, -22.5], _start_z=0.0),
                dict(robot_no=41, pos=[-20.0, -22.5], _start_z=60.0),
                dict(robot_no=42, pos=[-20.0, -17.5], _start_z=65.0),
            ])

    def test_overlapping_tank_rows_are_spread_and_vertical_layers_kept(self):
        scenario = self.scenario()
        before = {item['robot_no']: list(item['pos'])
                  for item in scenario['platforms']}
        moved = spread_overlapping_starts(scenario)
        self.assertEqual({row['kind'] for row in moved}, {'TANK'})
        tanks = [item for item in scenario['platforms']
                 if 21 <= item['robot_no'] <= 24]
        required = 2 * envelope('TANK')['footprint_radius_m'] + 0.5
        for index, first in enumerate(tanks):
            for second in tanks[index + 1:]:
                self.assertGreaterEqual(
                    math.dist(first['pos'], second['pos']),
                    required - 1e-6)
        for item in scenario['platforms']:
            if item['robot_no'] not in (21, 22, 23, 24):
                self.assertEqual(item['pos'], before[item['robot_no']])
        self.assertEqual(spread_overlapping_starts(scenario), [])

    def test_return_home_follows_a_moved_start_only_when_it_was_the_start(self):
        scenario = self.scenario()
        scenario['platforms'][0]['_return_home'] = [-10.0, -7.5]
        spread_overlapping_starts(scenario)
        first = scenario['platforms'][0]
        self.assertEqual(first['_return_home'], first['pos'])

    def test_dense_mixed_column_relaxes_apart_and_keeps_air_layers(self):
        platforms = []
        for row, x in enumerate((0.0, -5.0, -10.0)):
            for slot in range(10):
                robot_no = row * 10 + slot + 1
                platforms.append(dict(
                    robot_no=robot_no,
                    pos=[x, -22.5 + 5.0 * slot],
                    _start_z=0.0,
                    _return_home=[x, -22.5 + 5.0 * slot]))
        air = []
        for slot, z in enumerate((60.0, 65.0, 70.0, 75.0, 80.0)):
            item = dict(robot_no=41 + slot,
                        pos=[-20.0, -22.5 + 5.0 * slot],
                        _start_z=z)
            air.append(list(item['pos']))
            platforms.append(item)
        scenario = dict(_meta=dict(cell_size_m=1.0), platforms=platforms)

        moved = spread_overlapping_starts(scenario)
        self.assertTrue(moved)
        ground = [item for item in platforms if not item['_start_z']]
        for index, first in enumerate(ground):
            for second in ground[index + 1:]:
                required = (
                    envelope(kind_of(first['robot_no']))[
                        'footprint_radius_m']
                    + envelope(kind_of(second['robot_no']))[
                        'footprint_radius_m']
                    + 2.0)
                self.assertGreaterEqual(
                    math.dist(first['pos'], second['pos']),
                    required - 1e-2)
        for item, position in zip(
                [row for row in platforms if row['_start_z']], air):
            self.assertEqual(item['pos'], position)
        self.assertEqual(spread_overlapping_starts(scenario), [])


if __name__ == '__main__':
    unittest.main()
