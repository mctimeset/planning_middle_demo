"""Physical motion checks on neutral routes, independent of task templates."""
import math
from types import SimpleNamespace
import unittest

from behavior_runtime import AgentState
from motion_contract import advance_stoppable, simulate_path
from path_smoothing import smooth_corners
from traffic_contract import restore_motion, snapshot_motion
from vehicle_kinematics import clamp_angle, limits_for


def agent_for(kind, path):
    from interop.platform_profiles import planning_for
    speed = planning_for(kind)['planning_speed_mps']
    agent = AgentState(kind, *path[0], kind=kind, speed=speed, path=path)
    agent.follow = SimpleNamespace(index=1, done=False)
    return agent


class ContinuousMotionTests(unittest.TestCase):
    def test_straight_corridor_does_not_require_turning_clearance(self):
        from continuous_motion import segment_checker
        agent = agent_for('UGV', [(0,0), (40,0)])
        router = SimpleNamespace(
            _scenario=SimpleNamespace(meta={'ground_turn_clearance': True}),
            profile_router=lambda actor: SimpleNamespace(segment_free=lambda a,b: False),
            profile_segment_free=lambda a,b,*args: abs(a[1])+abs(b[1]) < 1e-8)
        checker = segment_checker(router, agent)
        self.assertFalse(checker((0,0),(40,0)))
        self.assertTrue(checker.static_free((0,0),(40,0)))
        self.run_route(agent, checker)
        self.assertEqual((agent.x, agent.y), (40,0))

    def test_braking_displacement_cannot_join_an_obstructed_new_leg(self):
        from continuous_motion import segment_checker
        from interop.geometry import segment_polygon_distance
        agent = agent_for('UGV', [(0, 0), (300, 0)])
        for _ in range(80):
            advance_stoppable(agent, .1, agent.speed)
        origin = agent.x
        obstacle = [(origin+1, 30), (origin+30, 30),
                    (origin+30, 60), (origin+1, 60)]
        router = SimpleNamespace(profile_segment_free=lambda a,b,*args:
            segment_polygon_distance(a,b,obstacle) > .1)
        checker = segment_checker(router, agent)
        agent.path = [(origin, 0), (origin, 80), (origin+100, 80)]
        agent.follow.index = 1
        for _ in range(400):
            before = (agent.x, agent.y)
            advance_stoppable(agent, .1, agent.speed, segment_free=checker)
            self.assertTrue(checker.static_free(before, (agent.x, agent.y)))
            if getattr(agent, 'replan_after_stop', False):
                break
        self.assertTrue(agent.replan_after_stop)
        self.assertEqual(agent.ground_v, 0)
        self.assertEqual(agent.y, 0)
        self.assertGreater(agent.x, origin)

    def test_continuous_patrol_still_stops_at_uncertified_ground_corner(self):
        from continuous_motion import prepare
        for kind in ('UGV', 'TANK'):
            agent = agent_for(kind, [(0, 0), (50, 0), (50, 50)])
            agent.continuous_patrol = True
            # A narrow right-angle corridor admits the two straight legs,
            # but its inside corner cannot admit a curved shortcut.
            def clear(a, b):
                return all(abs(p[1]) < 1e-8 or abs(p[0]-50) < 1e-8 for p in (a,b))
            legs = prepare(agent.path, list(range(3)), agent, clear)
            self.assertGreater(len(legs), 1)
            self.assertEqual(legs[0].caps[-1], 0.0, kind)

    def run_route(self, agent, checker=None):
        rows = []
        for tick in range(10000):
            before = (agent.x, agent.y, agent.yaw, agent.ground_v)
            advance_stoppable(agent, .1, agent.speed, segment_free=checker)
            rows.append((before, (agent.x, agent.y, agent.yaw, agent.ground_v)))
            if agent.follow.done:
                return rows
        self.fail('Neutral path failed to finish')

    def test_collinear_waypoints_do_not_force_stops(self):
        for kind in ('UGV', 'TANK', 'QUAV'):
            with self.subTest(kind=kind):
                agent = agent_for(kind, [(i*10, 0) for i in range(41)])
                rows = self.run_route(agent)
                limits = limits_for(agent, agent.speed)
                ramp_end = agent.speed**2/(2*limits.max_accel)+10
                speeds = [after[3] for before, after in rows
                          if ramp_end < after[0] < 280]
                self.assertGreater(min(speeds), .95*agent.speed)
                self.assertEqual((agent.x, agent.y, agent.ground_v), (400, 0, 0))

    def test_certified_bends_keep_moving_and_obey_physical_limits(self):
        path = smooth_corners([(0, 0), (100, 0), (160, 80), (260, 80)], 35)
        for kind in ('UGV', 'TANK', 'QUAV'):
            with self.subTest(kind=kind):
                agent = agent_for(kind, path)
                rows = self.run_route(agent, lambda a, b: True)
                limits = limits_for(agent, agent.speed)
                previous_w = 0
                for before, after in rows:
                    self.assertLessEqual(after[3]-before[3], limits.max_accel*.1+1e-7)
                    self.assertLessEqual(before[3]-after[3], limits.max_decel*.1+1e-7)
                    self.assertLessEqual(math.dist(before[:2], after[:2]), agent.speed*.1+1e-6)
                    w = clamp_angle(after[2]-before[2])/.1
                    speed = (before[3]+after[3])/2
                    if speed > .01:
                        self.assertLessEqual(abs(w), limits_for(agent, speed).max_yaw_rate+1e-3)
                        self.assertLessEqual(abs(w)*speed, limits.max_lateral_accel+1e-3)
                    self.assertLessEqual(abs(w-previous_w), limits.max_yaw_accel*.1+1e-3)
                    previous_w = w
                stops = [(before, after) for before, after in rows[:-1]
                         if before[3] > .05 and after[3] < .05 and math.dist(after[:2],path[-1])>.001]
                self.assertFalse(stops)
                self.assertEqual((agent.x, agent.y), path[-1])

    def test_narrow_corner_retains_exact_stop_and_does_not_cut(self):
        def corridor(a, b):
            return all(abs(p[1]) < 1e-8 or abs(p[0]-60) < 1e-8 for p in (a, b))
        agent = agent_for('UGV', [(0, 0), (60, 0), (60, 60)])
        rows = self.run_route(agent, corridor)
        self.assertEqual(len(agent._curve_path), 2)
        self.assertTrue(any(after[:2] == (60, 0) and after[3] == 0 for before, after in rows))
        self.assertTrue(all(corridor(before[:2], after[:2]) for before, after in rows))

    def test_reversal_stops_and_rotates_without_skipping_the_route(self):
        agent = agent_for('UGV', [(0, 0), (50, 0), (0, 0)])
        rows = self.run_route(agent, lambda a, b: True)
        self.assertEqual(len(agent._curve_path), 2)
        self.assertAlmostEqual(agent.odometer, 100)
        self.assertTrue(any(math.dist(after[:2], (50, 0)) < 1e-7 and after[3] == 0
                            for before, after in rows))
        self.assertTrue(all(abs(clamp_angle(after[2]-before[2])) <= .070001
                            for before, after in rows))

    def test_rejected_tick_restores_cursor_and_repeats_same_motion(self):
        agent = agent_for('UGV', [(0, 0), (60, 0), (100, 30), (170, 30)])
        free = lambda a, b: True
        for _ in range(150):
            advance_stoppable(agent, .1, agent.speed, segment_free=free)
        state = snapshot_motion(agent)
        advance_stoppable(agent, .1, agent.speed, segment_free=free)
        expected = snapshot_motion(agent)
        restore_motion(agent, state)
        advance_stoppable(agent, .1, agent.speed, segment_free=free)
        self.assertEqual(snapshot_motion(agent), expected)

    def test_small_endpoint_updates_do_not_reset_cruise_into_braking(self):
        agent = agent_for('UGV', [(0, 0), (500, 0)])
        free = lambda a, b: True
        for _ in range(100):
            advance_stoppable(agent, .1, agent.speed, segment_free=free)
        self.assertAlmostEqual(agent.ground_v, agent.speed)
        for i in range(50):
            agent.path = [(agent.x, agent.y), (500, .1*math.sin(i*.1))]
            agent.follow.index = 1
            advance_stoppable(agent, .1, agent.speed, segment_free=free)
            self.assertGreater(agent.ground_v, agent.speed*.99)
            self.assertFalse(getattr(agent, 'replan_after_stop', False))

    def test_retarget_braking_consumes_origin_and_keeps_certified_curve(self):
        agent = agent_for('UGV', [(0, 0), (80, 0), (160, 40), (240, 40)])
        free = lambda a, b: True
        for _ in range(100):
            advance_stoppable(agent, .1, agent.speed, segment_free=free)
        old_leg = agent._curve_path[agent._curve_leg]
        old_s, old_pose = agent._curve_s, (agent.x, agent.y)
        agent.path = [old_pose, (agent.x, agent.y+100)]
        agent.follow.index = 0  # PathFollower.reset(), as in the runtime.
        advance_stoppable(agent, .1, agent.speed, segment_free=free)
        self.assertEqual(agent.follow.index, 1)
        self.assertGreater(agent._curve_s, old_s)
        expected = old_leg.pose(agent._curve_s)
        self.assertEqual((agent.x, agent.y, agent.yaw), expected[:3])
        self.assertGreater(agent.ground_v, 0)

    def test_moving_distant_endpoint_preserves_bends_without_old_origins(self):
        path = [(0, 0), (60, 0), (100, 30), (180, 30), (260, 0)]
        agent = agent_for('UGV', path)
        free = lambda a, b: True
        for tick in range(3000):
            if tick % 10 == 0:
                remaining = agent.path[agent.follow.index:]
                points = [(agent.x, agent.y)]+list(remaining[:-1])+[
                    (260, .5*math.sin(tick*.01))]
                agent.path = [tuple(p) for i, p in enumerate(points)
                              if i == 0 or math.dist(p, points[i-1]) > 1e-7]
                agent.follow.index = 0
                agent.follow.done = False
                self.assertLessEqual(len(agent.path), len(path))
            advance_stoppable(agent, .1, agent.speed, segment_free=free)
            if agent.follow.done:
                break
        self.assertTrue(agent.follow.done)
        self.assertAlmostEqual(agent.x, 260)
        self.assertLess(agent.odometer, 320)

    def test_initial_braking_without_a_prior_certificate_cannot_snap_back(self):
        agent = agent_for('UGV', [(0, 0), (2, 0)])
        agent.ground_v = 10
        for _ in range(10):
            before = agent.x
            advance_stoppable(agent, .1, 10, segment_free=lambda a, b: True)
            self.assertGreaterEqual(agent.x, before)
            self.assertLessEqual(agent.x-before, 1.000001)

    def test_traffic_reserves_the_active_curves_longer_braking_distance(self):
        from traffic_contract import safe_speed
        agent = agent_for('UGV', [(0, 0), (200, 0)])
        peer = agent_for('UGV', [(20, 0), (200, 0)])
        peer.pid = 'peer'
        agent._curve_path = (SimpleNamespace(decel=.5),)
        agent._curve_leg = 0
        allowed = safe_speed(agent, [peer], 10)
        # At .5 m/s² this centre gap cannot safely permit a 5 m/s approach.
        self.assertLess(allowed, 5)

    def test_shortened_target_does_not_force_an_impossible_instant_stop(self):
        agent = agent_for('UGV', [(0, 0), (500, 0)])
        free = lambda a, b: True
        for _ in range(100):
            advance_stoppable(agent, .1, agent.speed, segment_free=free)
        before = (agent.x, agent.y, agent.ground_v)
        agent.path = [(agent.x, agent.y), (agent.x+2, agent.y)]
        agent.follow.index = 1
        advance_stoppable(agent, .1, agent.speed, segment_free=free)
        self.assertGreaterEqual(
            agent.ground_v,
            before[2]-limits_for(agent, agent.speed).max_decel*.1-1e-7)
        self.assertFalse(agent.follow.done)
        self.assertGreater(agent.x, before[0])

    def test_subtolerance_final_replan_finishes_instead_of_spinning(self):
        """A forced replan a few centimetres from the seat must settle.

        Braking to a pivot can overshoot the final seat slightly.  The
        rebuild then routes back to it, and pivoting toward the behind-seat
        heading flipped by ~pi on every rebuild: a permanent in-place spin.
        """
        agent = agent_for('TANK', [(0.0, 0.0), (0.0, -0.2)])
        agent.yaw = 1.5
        agent.ground_v = 0.0
        agent.replan_after_stop = True
        agent.follow.index = 1
        advance_stoppable(agent, .1, agent.speed,
                          segment_free=lambda a, b: True)
        self.assertTrue(agent.follow.done)
        self.assertEqual((agent.x, agent.y), (0.0, -0.2))
        self.assertEqual(agent.ground_v, 0.0)
        self.assertFalse(agent.replan_after_stop)

    def test_midroute_short_gap_still_pivots_instead_of_snapping(self):
        agent = agent_for('TANK', [(0.0, 0.0), (0.0, -0.2), (30.0, -0.2)])
        agent.yaw = 1.5
        agent.ground_v = 0.0
        agent.replan_after_stop = True
        agent.follow.index = 1
        advance_stoppable(agent, .1, agent.speed,
                          segment_free=lambda a, b: True)
        self.assertFalse(agent.follow.done)
        self.assertEqual((agent.x, agent.y), (0.0, 0.0))
        self.assertLess(agent.yaw, 1.5)

    def test_planning_and_execution_use_same_curve_and_timing(self):
        path = [(0, 0), (80, 0), (160, 40), (240, 40)]
        agent = agent_for('TANK', path)
        free = lambda a, b: True
        rows = self.run_route(agent, free)
        planned = simulate_path(path, agent, 0, agent.speed, segment_free=free)
        self.assertAlmostEqual(planned.duration_s, len(rows)*.1)
        actual_distance = sum(math.dist(before[:2], after[:2]) for before, after in rows)
        self.assertGreaterEqual(planned.path_length_m+1e-7, actual_distance)
        self.assertEqual(agent.follow.done, True)
        self.assertGreater(simulate_path([(0, 0), (20, 0)], 'UGV', 0, 10).duration_s, 0)

    def test_rounded_obstacle_route_keeps_every_actual_sweep_clear(self):
        from interop.message import parse_message
        from interop.routing import Router
        from continuous_motion import segment_checker
        from tests.test_interop import formation, message, point_task
        obstacle = dict(constraint_id='BLOCK', type='no_go', applies_to='ground',
                        area={'polygon': [[80, -20], [120, -20],
                                          [120, 60], [80, 60]]})
        raw = formation(constraints=[obstacle])
        raw['formation']['units'] = raw['formation']['units'][:1]
        raw['meta'].update(enforce_platform_profiles=True,
                           grid_bounds_m=[-50, -100, 250, 150])
        scene = parse_message(message(tasks=[point_task(target={'target_list': [[200, 0]]})]), raw)
        platform = scene.platforms[0]
        router = Router(scene, [])
        route = router.route((0, 0), (200, 0), platform=platform)
        agent = agent_for('UGV', route.path)
        rows = self.run_route(agent, segment_checker(router, agent))
        self.assertTrue(all(router.profile_segment_free(
            before[:2], after[:2], agent, 0, 0) for before, after in rows))
        self.assertAlmostEqual(agent.x, 200)
        self.assertAlmostEqual(agent.y, 0)

    def test_turn_clearance_survives_routing_and_controller_smoothing(self):
        from interop.message import parse_message
        from interop.routing import Router
        from interop.geometry import segment_polygon_distance
        from continuous_motion import segment_checker
        from motion_contract import envelope
        from tests.test_interop import formation, message, point_task
        polygon = [[80,-20], [120,-20], [120,60], [80,60]]
        raw = formation(constraints=[dict(constraint_id='BLOCK', type='no_go',
            applies_to='ground', area={'polygon': polygon})])
        raw['meta'].update(enforce_platform_profiles=True,
            ground_turn_clearance=True, grid_bounds_m=[-50,-100,250,150])
        scene = parse_message(message(tasks=[point_task(
            target={'target_list': [[200,0]]})]), raw)
        router = Router(scene, [])
        for kind in ('UGV', 'TANK'):
            with self.subTest(kind=kind):
                agent = agent_for(kind, [(0,0), (200,0)])
                agent.path = router.route((0,0), (200,0), platform=agent).path
                radius = envelope(agent)['footprint_radius_m']
                self.assertTrue(all(segment_polygon_distance(a,b,polygon) >= radius
                    for a,b in zip(agent.path, agent.path[1:])))
                rows = self.run_route(agent, segment_checker(router, agent))
                for before, after in rows:
                    self.assertGreaterEqual(segment_polygon_distance(
                        before[:2], after[:2], polygon), radius)
                    self.assertTrue(router.profile_pose_free(
                        (*before[:2], 0, before[2]),
                        (*after[:2], 0, after[2]), agent))


if __name__ == '__main__':
    unittest.main()
