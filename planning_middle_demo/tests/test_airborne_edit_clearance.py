"""An airborne edit checks the current body, not a fictitious ground pad."""
from copy import deepcopy
import unittest

from interop.mesh_maps import validate_positions
from interop.message import parse_message
from tests.test_profile_contract import inputs


class AirborneEditClearanceTests(unittest.TestCase):
    def scene(self, *, altitude=70, height=20, scope='all', point=(0, 0)):
        message, formation = inputs('QUAV')
        unit = formation['formation']['units'][0]
        unit.update(unit_id='QUAV-43', robot_id=43,
                    position=list(point), altitude_m=max(10, altitude))
        formation['meta'].update(map_id='overture_full', air_recovery_mode='air_hold')
        zone = dict(type='no_go', applies_to=scope,
                    area=dict(polygon=[[-10, -10], [10, -10], [10, 10], [-10, 10]]))
        if height is not None:
            zone['height_m'] = height
        formation['constraints'] = [zone]
        scene = parse_message(message, formation)
        # Wire inputs require a cruise altitude; geometry also handles the
        # controller's touchdown/takeoff pose at ground level.
        scene.platforms[0].altitude_m = altitude
        return scene

    def test_airborne_quad_above_roof_is_valid_without_moving_it(self):
        scene = self.scene()
        before = deepcopy(scene)
        validate_positions(scene)
        self.assertEqual(scene, before)

    def test_ground_takeoff_inside_obstacle_still_fails(self):
        scene = self.scene(altitude=0, scope='ground')
        with self.assertRaisesRegex(ValueError, 'QUAV-43.*垂直起降点.*障碍'):
            validate_positions(scene)

    def test_airborne_body_must_clear_the_roof_including_vertical_margin(self):
        for altitude in (10, 20.1):
            with self.subTest(altitude=altitude):
                with self.assertRaisesRegex(ValueError, '平台 QUAV-43.*障碍'):
                    validate_positions(self.scene(altitude=altitude))

    def test_unbounded_air_and_all_domain_no_go_remain_blocking(self):
        for scope in ('all', 'air'):
            with self.subTest(scope=scope):
                with self.assertRaisesRegex(ValueError, '平台 QUAV-43.*障碍'):
                    validate_positions(self.scene(scope=scope, height=None))

    def test_ground_quad_outside_polygon_still_needs_footprint_clearance(self):
        with self.assertRaisesRegex(ValueError, '垂直起降点.*净空'):
            validate_positions(self.scene(altitude=0, scope='ground', point=(11, 0)))

    def test_airborne_quad_still_needs_map_boundary_clearance(self):
        with self.assertRaisesRegex(ValueError, '地图运行区'):
            validate_positions(self.scene(point=(499, 0)))


if __name__ == '__main__':
    unittest.main()
