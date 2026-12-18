"""User supplied maxima survive profile editing and runtime projection."""
import math
import unittest
from interop.platform_profiles import profile_for, motion_spec_for, validate_profiles, editor_profiles
from interop.profile_configuration import resolved_profile


class MotionRevisionTests(unittest.TestCase):
    def test_speed_units_and_rotations(self):
        for kind, speed in [('TANK', 70), ('UGV', 60), ('PLANE', 210), ('QUAV', 71.6)]:
            self.assertAlmostEqual(motion_spec_for(kind)['max_speed_mps'] * 3.6, speed)
        for kind in ('TANK', 'UGV'):
            spec = motion_spec_for(kind)
            self.assertAlmostEqual(math.degrees(spec['max_yaw_rate_rad_s']), 36)
            self.assertAlmostEqual(math.degrees(spec['pivot_yaw_rate_rad_s']), 36)
        self.assertAlmostEqual(math.degrees(motion_spec_for('QUAV')['max_yaw_rate_rad_s']), 120)
        self.assertAlmostEqual(motion_spec_for('QUAV')['max_climb_rate_mps'] * 3.6, 17.4)
        self.assertTrue(validate_profiles())

    def test_fixed_wing_controls_remain_independent_and_editable(self):
        spec = motion_spec_for('PLANE')
        self.assertAlmostEqual(math.degrees(spec['flight']['max_roll_rate_rad_s']), 72)
        self.assertAlmostEqual(math.degrees(spec['flight']['instantaneous_turn_rate_rad_s']), 60)
        self.assertLess(spec['max_yaw_rate_rad_s'], spec['flight']['instantaneous_turn_rate_rad_s'])
        edited = resolved_profile('PLANE', {'PLANE': {'flight.max_roll_rate_rad_s': 1.0}})
        self.assertEqual(motion_spec_for('PLANE', edited)['flight']['max_roll_rate_rad_s'], 1)
        self.assertEqual(edited['planning']['max_yaw_rate_rad_s'], profile_for('PLANE')['planning']['max_yaw_rate_rad_s'])
        self.assertTrue(editor_profiles())


if __name__ == '__main__':
    unittest.main()
