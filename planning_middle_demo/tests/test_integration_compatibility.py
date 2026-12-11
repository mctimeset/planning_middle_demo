"""Actual motion checks at the tactical/profile branch boundary."""
import math
import unittest
from unittest.mock import patch

from behavior_runtime import BehaviorRunner
from behaviors import Behavior, ContainmentBehavior
from city_nav import NavMap
from motion import AirLoiter
from quad_coordination import QuadSlots
from vehicle_kinematics import limits_for


class IntegrationCompatibilityTests(unittest.TestCase):
    def test_quad_wait_timeout_reports_task_failure_without_crashing_run(self):
        class Blocked(Behavior):
            def step(self, poses, t, dt):
                return dict(targets={'q':(30,0)},phase='transit',done=False)
        nav = NavMap((-100,-100,100,100), [])
        nav.enforce_platform_profiles = True
        behavior = Blocked(dict(job_id='blocked',pos=[30,0]),nav,['q'])
        runner = BehaviorRunner(nav,behavior,{'q':(0,0,0)},speeds={'q':4},
                                caps={'q':dict(kind='QUAV',can_climb=True,start_z=30)})
        runner.agents['q']._quad_wait_s = 59.95
        with patch('quad_coordination.speed_limit',return_value=0):
            self.assertTrue(runner.step())
        self.assertTrue(behavior.result['constraint_failure'])
        self.assertIn('quad_separation_wait_timeout',behavior.result['termination'])
        self.assertEqual((runner.agents['q'].x,runner.agents['q'].y),(0,0))
        self.assertEqual(runner.events[-1]['kind'],'motion_constraint_failed')

    def test_profile_defaults_and_coordinated_direction_coexist(self):
        orbit = AirLoiter((0, 0), 28.3, radius=400, kind='PLANE', direction=-1)
        limits = limits_for('PLANE', 28.3)
        self.assertEqual(orbit.direction, -1)
        self.assertEqual(orbit.max_yaw_rate, limits.max_yaw_rate)
        self.assertEqual(orbit.max_accel, limits.max_accel)

    def test_strict_quad_surveillance_actually_reaches_and_traverses_outer_ring(self):
        nav = NavMap((-220, -220, 220, 220), [])
        nav.enforce_platform_profiles = True
        behavior = ContainmentBehavior(
            dict(job_id='OUTER', pos=[0, 0]), nav, ['q'],
            dict(area=[[-45,-45],[45,-45],[45,45],[-45,45]],
                 roles={'q':'air:watch'}, sensor_radius_m=40,
                 air_altitude_m=60, air_orbit_radius_m=40,
                 enforce_outer_layer=True, duration_s=240, max_steps=270,
                 enforce_platform_profiles=True))
        caps = {'q':dict(kind='QUAV',can_climb=True,start_z=60)}
        behavior.set_platform_caps(caps)
        runner = BehaviorRunner(nav,behavior,{'q':(0,0,0)},speeds={'q':8},caps=caps)
        targets = set()
        for _ in range(180):
            runner.step()
            targets.add(tuple(runner.agents['q'].target or ()))
        samples = [math.dist(row['agents']['q'][:2],behavior.air_orbit_center)
                   for row in runner.samples if row['t'] >= 90]
        self.assertGreater(min(samples),behavior.area_envelope_radius_m)
        self.assertGreater(runner.agents['q'].odometer,200)
        self.assertGreater(len(targets),16)
        self.assertTrue(any(row['kind']=='quad_surveillance_started'
                            for row in behavior.history))

    def test_outer_ring_respects_known_map_bounds(self):
        nav = NavMap((-100,-100,100,100), [])
        behavior = Behavior(dict(job_id='slot',pos=[0,0]),nav,['q'])
        behavior.kind = 'blockade'
        behavior.air_pids = ['q']
        behavior.params['area'] = [[-10,-10],[10,-10],[10,10],[-10,10]]
        runner = BehaviorRunner(nav,behavior,{'q':(0,0,0)},speeds={'q':4},
                                caps={'q':dict(kind='QUAV',can_climb=True,start_z=30)})
        slots = QuadSlots(runner)
        self.assertTrue(slots.clear(runner.agents['q'],(70,0)))
        self.assertFalse(slots.clear(runner.agents['q'],(101,0)))


if __name__ == '__main__':
    unittest.main()
