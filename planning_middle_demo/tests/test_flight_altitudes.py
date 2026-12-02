"""Aircraft sharing a station need physical vertical separation, not a freeze."""
from copy import deepcopy
import math
import unittest

from flight_altitudes import assign_air_altitudes
from motion_contract import ConstraintViolation


class FlightAltitudeTests(unittest.TestCase):
    def test_four_fixed_wings_keep_separate_targets_without_moving_initial_pose(self):
        caps = {f'P{i}': dict(kind='PLANE', can_climb=True, start_z=300, speed=60)
                for i in range(4)}
        params = {'air_altitude': {pid: 60 for pid in caps}}
        before = deepcopy((params, caps))
        altitudes, changes = assign_air_altitudes(params, caps)
        self.assertEqual(list(altitudes.values()), [300, 320, 340, 360])
        self.assertEqual(len(changes), 4)
        self.assertEqual((params, caps), before)

    def test_explicit_separated_layers_and_quadrotor_height_are_preserved(self):
        caps = dict(A=dict(kind='PLANE', can_climb=True, start_z=300, speed=60),
                    B=dict(kind='PLANE', can_climb=True, start_z=340, speed=60),
                    Q=dict(kind='QUAV', can_climb=True, start_z=60, speed=20))
        params = {'air_altitude': dict(A=300, B=340, Q=65)}
        altitudes, changes = assign_air_altitudes(params, caps)
        self.assertEqual(altitudes, params['air_altitude'])
        self.assertEqual(changes, [])

    def test_no_room_below_ceiling_is_an_explicit_failure(self):
        caps = {pid: dict(kind='PLANE', can_climb=True, start_z=5000, speed=60)
                for pid in ('A', 'B')}
        with self.assertRaisesRegex(ConstraintViolation, 'layers_exhausted'):
            assign_air_altitudes({}, caps)

    def test_layered_fixed_wings_reach_the_station_and_keep_moving(self):
        from behavior_runtime import BehaviorRunner
        from behaviors import Behavior
        from city_nav import NavMap

        class Station(Behavior):
            def step(self, poses, t, dt):
                return dict(targets={pid: self.site for pid in self.pids}, done=False,
                            phase='station')

        nav = NavMap((-3000,-3000,3000,3000), [])
        starts = dict(A=(-227.818,-102.958), B=(-195.8783,-38.861),
                      C=(-278.218,-212.753), D=(-134.53,-17.7857))
        from interop.platform_profiles import planning_for
        cruise=planning_for('PLANE')['planning_speed_mps']
        caps = {pid: dict(kind='PLANE', can_climb=True, start_z=300, speed=cruise)
                for pid in starts}
        params = dict(enforce_platform_profiles=True, enforce_flight_envelope=True,
                      air_altitude_m=60, air_orbit_radius_m=55)
        params['air_altitude'], _ = assign_air_altitudes(params, caps)
        center = [-1392.664,831.457]
        behavior = Station(dict(job_id='J', pos=center), nav, list(starts), params=params)
        runner = BehaviorRunner(nav, behavior, starts, speeds={pid:cruise for pid in starts}, caps=caps)
        nearest = {pid:math.inf for pid in starts}
        for _ in range(100):
            before = {pid:(a.x,a.y) for pid,a in runner.agents.items()}
            runner.step()
            for pid, agent in runner.agents.items():
                nearest[pid] = min(nearest[pid], math.dist((agent.x,agent.y),center))
                self.assertGreater(math.dist(before[pid], (agent.x,agent.y)), 25)
        self.assertTrue(all(value < 210 for value in nearest.values()), nearest)
        self.assertFalse(behavior.done)


if __name__ == '__main__':
    unittest.main()
