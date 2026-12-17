# -*- coding: utf-8 -*-
"""Cross-platform profile invariants, provenance labels and urban derating."""
import unittest
from copy import deepcopy
from types import SimpleNamespace
from unittest.mock import patch

from interop.platform_profiles import (
    CLASS_PROFILE_IDS,
    braking_distance_m,
    parameter_source,
    profile_for,
    validate_profiles,
)
from vehicle_kinematics import limits_for


def all_profiles():
    return {kind: profile_for(kind) for kind in CLASS_PROFILE_IDS}


class ValidateProfilesTests(unittest.TestCase):
    def test_canonical_profiles_pass(self):
        self.assertTrue(validate_profiles())

    def test_rotor_must_outrun_every_ground_platform(self):
        profiles = all_profiles()
        profiles['QUAV']['planning']['planning_speed_mps'] = 5.0
        profiles['QUAV']['planning']['max_speed_mps'] = 5.0
        with self.assertRaisesRegex(ValueError, '旋翼'):
            validate_profiles(profiles)

    def test_tank_must_accelerate_worse_than_light_ugv(self):
        profiles = all_profiles()
        profiles['TANK']['planning']['max_acceleration_mps2'] = (
            profiles['UGV']['planning']['max_acceleration_mps2'])
        with self.assertRaisesRegex(ValueError, '加速'):
            validate_profiles(profiles)

    def test_tank_yaw_cap_must_not_exceed_light_ugv(self):
        profiles = all_profiles()
        profiles['TANK']['planning']['max_yaw_rate_rad_s'] = (
            profiles['UGV']['planning']['max_yaw_rate_rad_s'] + .1)
        with self.assertRaisesRegex(ValueError, '转向'):
            validate_profiles(profiles)

    def test_tank_braking_distance_must_be_longest_on_ground(self):
        profiles = all_profiles()
        profiles['UGV']['planning']['max_deceleration_mps2'] = 0.05
        with self.assertRaisesRegex(ValueError, '制动距离'):
            validate_profiles(profiles)

    def test_yaw_cap_must_match_reference_radius_for_fixed_wing(self):
        profiles = all_profiles()
        profiles['PLANE']['planning']['min_turn_radius_ref_m'] = 50.0
        profiles['PLANE']['turning_rule']['radius_floor_m'] = 50.0
        with self.assertRaisesRegex(ValueError, '偏航角速度'):
            validate_profiles(profiles, strict_reference=True)

    def test_lateral_acceleration_must_match_radius(self):
        profiles = all_profiles()
        profiles['TANK']['planning']['max_lateral_acceleration_mps2'] = 0.5
        with self.assertRaisesRegex(ValueError, '横向加速度'):
            validate_profiles(profiles, strict_reference=True)

    def test_speed_ordering_is_enforced(self):
        profiles = all_profiles()
        profiles['UGV']['planning']['planning_speed_mps'] = 30.0
        with self.assertRaisesRegex(ValueError, '速度'):
            validate_profiles(profiles)

    def test_urban_factors_cannot_exceed_baseline(self):
        profiles = all_profiles()
        profiles['TANK']['environment_profiles'] = {
            'urban': {'acceleration_factor': 1.2}}
        with self.assertRaisesRegex(ValueError, '环境档'):
            validate_profiles(profiles)

    def test_unknown_provenance_label_is_rejected(self):
        profiles = all_profiles()
        profiles['UGV']['parameter_provenance'] = {
            'default': 'guessed'}
        with self.assertRaisesRegex(ValueError, '来源'):
            validate_profiles(profiles)

    def test_single_profile_mode_skips_cross_platform_rules(self):
        tank = profile_for('TANK')
        tank['planning']['max_acceleration_mps2'] = 5.0
        self.assertTrue(validate_profiles(
            {'TANK': tank}, cross_platform=False))
        with self.assertRaises(ValueError):
            validate_profiles(all_profiles() | {'TANK': tank})


class ProvenanceTests(unittest.TestCase):
    def test_every_profile_defaults_to_sim_default(self):
        for kind in CLASS_PROFILE_IDS:
            profile = profile_for(kind)
            self.assertEqual(
                parameter_source(profile, 'planning.max_acceleration_mps2'),
                'sim_default')

    def test_restored_profiles_use_default_source_without_invented_labels(self):
        for kind in ('PLANE', 'QUAV'):
            profile = profile_for(kind)
            self.assertEqual(
                parameter_source(profile, 'planning.max_speed_mps'),
                'sim_default')

    def test_manual_calibration_pending_is_accepted(self):
        profile = profile_for('TANK')
        profile['parameter_provenance'] = {'overrides': {}}
        profile['parameter_provenance']['overrides'][
            'planning.max_deceleration_mps2'] = {
                'source': 'manual_calibration_pending'}
        self.assertEqual(
            parameter_source(profile, 'planning.max_deceleration_mps2'),
            'manual_calibration_pending')
        self.assertTrue(validate_profiles({'TANK': profile},
                                          cross_platform=False))


class MassMonotonicMotionTests(unittest.TestCase):
    def test_acceleration_and_braking_follow_mass_order(self):
        ugv = profile_for('UGV')
        tank = profile_for('TANK')
        ugv_mass = ugv['basic_parameters']['vehicle_mass']['value']
        tank_mass = tank['basic_parameters']['combat_mass']['value']
        self.assertLess(ugv_mass, tank_mass)
        self.assertLess(tank['planning']['max_acceleration_mps2'],
                        ugv['planning']['max_acceleration_mps2'])
        self.assertLess(tank['planning']['max_deceleration_mps2'],
                        ugv['planning']['max_deceleration_mps2'])
        self.assertGreater(braking_distance_m(tank),
                           braking_distance_m(ugv))

    def test_same_command_produces_mass_ordered_acceleration_curves(self):
        from behavior_runtime import AgentState
        from motion_contract import advance_stoppable
        traces = {}
        command_speed = min(limits_for(kind).max_speed
                            for kind in ('UGV', 'TANK'))
        for kind in ('UGV', 'TANK'):
            agent = AgentState(
                kind, 0, 0, kind=kind,
                speed=command_speed,
                path=[(0, 0), (3000, 0)])
            agent.follow = SimpleNamespace(index=1, done=False)
            speeds = []
            for _ in range(60):
                advance_stoppable(agent, .1, command_speed)
                speeds.append(agent.ground_v)
            traces[kind] = speeds
        for ugv_v, tank_v in zip(traces['UGV'], traces['TANK']):
            self.assertLessEqual(tank_v, ugv_v + 1e-9)

    def test_braking_distance_matches_v_squared_over_two_a(self):
        for kind in ('UGV', 'TANK'):
            profile = profile_for(kind)
            planning = profile['planning']
            expected = (planning['max_speed_mps'] ** 2
                        / (2 * planning['max_deceleration_mps2']))
            self.assertAlmostEqual(braking_distance_m(profile), expected)


class UrbanDeratingTests(unittest.TestCase):
    def test_restored_ground_profiles_have_no_implicit_urban_derating(self):
        for kind in ('UGV', 'TANK'):
            base = limits_for(kind)
            urban = limits_for(SimpleNamespace(
                platform_class=kind, environment='urban'))
            self.assertEqual(urban.max_accel, base.max_accel)
            self.assertEqual(urban.max_decel, base.max_decel)
            self.assertEqual(urban.max_yaw_rate, base.max_yaw_rate)
            self.assertEqual(urban.max_lateral_accel, base.max_lateral_accel)
            self.assertEqual(urban.max_speed, base.max_speed)

    def test_offroad_is_the_unchanged_default(self):
        for kind in ('UGV', 'TANK', 'PLANE', 'QUAV'):
            base = limits_for(kind)
            explicit = limits_for(SimpleNamespace(
                platform_class=kind, environment='offroad'))
            self.assertEqual(base.max_accel, explicit.max_accel)
            self.assertEqual(base.max_yaw_rate, explicit.max_yaw_rate)

    def test_environment_flows_from_formation_meta(self):
        from tests.test_interop import formation, message, point_task
        from interop.message import parse_message
        raw = formation()
        raw['meta']['environment'] = 'urban'
        scenario = parse_message(
            message(tasks=[point_task()]), raw)
        unit = scenario.platforms[0]
        self.assertEqual(unit.environment, 'urban')
        base = limits_for('UGV', unit.speed_mps)
        urban = limits_for(unit)
        self.assertEqual(urban.max_accel, base.max_accel)

    def test_explicit_urban_factors_remain_supported(self):
        profile = profile_for('TANK')
        profile['environment_profiles'] = {'urban': {
            'acceleration_factor': .6, 'deceleration_factor': .8,
            'yaw_rate_factor': .6, 'lateral_acceleration_factor': .6}}
        with patch('vehicle_kinematics._motion_profile', return_value=profile):
            base = limits_for('TANK')
            urban = limits_for(SimpleNamespace(platform_class='TANK', environment='urban'))
        self.assertAlmostEqual(urban.max_accel, base.max_accel * .6)
        self.assertAlmostEqual(urban.max_decel, base.max_decel * .8)
        self.assertAlmostEqual(urban.max_lateral_accel, base.max_lateral_accel * .6)

    def test_map_id_defaults_to_urban_without_explicit_field(self):
        from tests.test_interop import formation, message, point_task
        from interop.message import parse_message
        raw = formation()
        raw['meta']['map_id'] = 'residential'
        scenario = parse_message(message(tasks=[point_task()]), raw)
        self.assertEqual(scenario.platforms[0].environment, 'urban')

    def test_invalid_environment_is_rejected(self):
        from tests.test_interop import formation, message, point_task
        from interop.message import parse_message, WireError
        raw = formation()
        raw['meta']['environment'] = 'desert'
        with self.assertRaises(WireError):
            parse_message(message(tasks=[point_task()]), raw)


if __name__ == '__main__':
    unittest.main()
