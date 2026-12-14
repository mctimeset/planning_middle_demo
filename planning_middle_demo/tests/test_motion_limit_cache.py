import copy
from dataclasses import FrozenInstanceError
import unittest
from unittest.mock import patch

import vehicle_kinematics as motion


class MotionLimitCacheTests(unittest.TestCase):
    def test_equal_kinematics_keep_each_custom_body_profile(self):
        from types import SimpleNamespace
        from interop.platform_profiles import motion_spec_for
        first_spec=motion_spec_for('UGV')
        second_spec=copy.deepcopy(first_spec)
        second_spec['envelope']['width_m']*=2
        first=motion.limits_for(SimpleNamespace(kind='UGV',motion_spec=first_spec),8)
        second=motion.limits_for(SimpleNamespace(kind='UGV',motion_spec=second_spec),8)
        self.assertEqual(first.max_speed,second.max_speed)
        self.assertEqual(second.profile['envelope']['width_m'],
                         first.profile['envelope']['width_m']*2)
        self.assertIsNot(first,second)

    def test_cached_limits_stay_frozen_and_follow_profile_changes(self):
        profile=copy.deepcopy(motion._motion_profile('UGV'))
        with patch.object(motion,'_motion_profile',return_value=profile):
            first=motion.limits_for('UGV',10)
            self.assertIs(first,motion.limits_for('UGV',10))
            with self.assertRaises(FrozenInstanceError):
                first.max_accel=99
            profile['planning']['max_acceleration_mps2']*=.5
            changed=motion.limits_for('UGV',10)
            self.assertEqual(changed.max_accel,first.max_accel*.5)
            self.assertIsNot(first,changed)
            self.assertLess(motion.limits_for('UGV',5).max_speed,changed.max_speed)

    def test_limit_cache_has_a_fixed_memory_bound(self):
        for i in range(700):
            motion.limits_for('PLANE',28.3+i*.01)
        self.assertLessEqual(motion._cached_limits.cache_info().currsize,512)

    def test_private_profile_mapping_changes_invalidate_the_fast_spec(self):
        profile=copy.deepcopy(motion._motion_profile('UGV'))
        with patch.object(motion,'_motion_profile',return_value=profile):
            first=motion.limits_for('UGV',8)
            profile['planning'].update(max_deceleration_mps2=first.max_decel*.5)
            second=motion.limits_for('UGV',8)
            self.assertEqual(second.max_decel,first.max_decel*.5)
            profile['turning_rule']['speed_exponent']=float(
                profile['turning_rule']['speed_exponent'])+1
            third=motion.limits_for('UGV',8)
            self.assertIsNot(third,second)
            self.assertGreaterEqual(third.min_turn_radius,8/third.max_yaw_rate)

    def test_repeated_queries_skip_parameter_reconstruction(self):
        profile=copy.deepcopy(motion._motion_profile('UGV'))
        motion._calculate_spec_limits.cache_clear()
        with patch.object(motion,'_motion_profile',return_value=profile), \
                patch.object(motion,'_calculate_limits',wraps=motion._calculate_limits) as calculate:
            for _ in range(1000):motion.limits_for('UGV',7)
            self.assertEqual(calculate.call_count,1)

    def test_copying_a_warmed_profile_preserves_missing_optional_fields(self):
        profile=copy.deepcopy(motion._motion_profile('UGV'))
        for key in ('min_altitude_agl_m','max_altitude_agl_m'):
            profile['planning'].pop(key,None)
        with patch.object(motion,'_motion_profile',return_value=profile):
            original=motion.limits_for('UGV',7)
        warmed=copy.deepcopy(profile)
        with patch.object(motion,'_motion_profile',return_value=warmed):
            copied=motion.limits_for('UGV',7)
        self.assertEqual(copied,original)
        self.assertIsNone(copied.min_altitude_agl)
        self.assertIsNone(copied.max_altitude_agl)
