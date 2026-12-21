"""Fused parameters, three-dimensional clearance and equivalent range regression."""
import math
import unittest
from types import SimpleNamespace
from interop.platform_profiles import motion_spec_for,editor_profiles
from interop.profile_configuration import resolved_profile,apply_configuration
from interop.scheduler import Planner
from interop.fused_parameters import inventory
from motion_contract import MissionBudget,ConstraintViolation
from vehicle_kinematics import limits_for
from body_geometry import rectangle,overlap,swept_pose,separated

class FusedParameterTests(unittest.TestCase):
    def test_restored_motion_values_reach_editor_and_runtime(self):
        expected = {
            'UGV': (60/3.6, 5.73), 'TANK': (70/3.6, 38.198),
            'PLANE': (210/3.6, 175.137702229), 'QUAV': (71.6/3.6, 5.)}
        rows = editor_profiles()
        for kind, (maximum, reference_radius) in expected.items():
            profile = resolved_profile(kind)
            spec = motion_spec_for(kind)
            self.assertAlmostEqual(profile['planning']['max_speed_mps'], maximum)
            self.assertAlmostEqual(spec['max_speed_mps'], maximum)
            self.assertAlmostEqual(spec['min_turn_radius_m'], reference_radius)
            self.assertAlmostEqual(limits_for(kind, maximum).max_speed, maximum)
            displayed = {r['key']: r['value'] for r in rows[kind]['parameters']}
            self.assertAlmostEqual(displayed['planning.max_speed_mps'], maximum)
            self.assertEqual(profile['envelope']['horizontal_margin_m'], 0)
            self.assertEqual(profile['envelope']['vertical_margin_m'], 0)
            limit = limits_for(kind, maximum)
            self.assertLessEqual(maximum / limit.min_turn_radius,
                                 profile['planning']['max_yaw_rate_rad_s'] + 1e-6)
            self.assertLessEqual(maximum**2 / limit.min_turn_radius,
                                 profile['planning']['max_lateral_acceleration_mps2'] + 1e-6)
    def test_document_values_and_hidden_legacy_fields(self):
        rows=editor_profiles()
        self.assertEqual(list(rows),['UGV','TANK','PLANE','QUAV'])
        for kind,mass,rng,acc in [('UGV',2000,400000,1.8),('TANK',55000,400000,.8),('PLANE',32,200000,3),('QUAV',1.38,50000,6)]:
            spec=motion_spec_for(kind);self.assertEqual(spec['mass_kg'],mass);self.assertEqual(spec['max_range_m'],rng);self.assertEqual(spec['max_accel_mps2'],acc)
            keys={r['key'] for r in rows[kind]['parameters']}
            self.assertFalse(keys & {'envelope.footprint_radius_m','planning.mission_time_budget_s','planning.can_stop_on_route','planning.min_altitude_agl_m'})
    def test_roundtrip_function_range_and_signed_pitch(self):
        edits={'UGV':{'physical.mass_kg':2100,'range.max_range_m':350000,'task_function.upper_min_pitch_deg':-20,'task_function.upper_missile_count':8}}
        p=resolved_profile('UGV',edits)
        self.assertEqual(p['planning']['mission_path_budget_m'],350000)
        self.assertEqual(p['task_function']['upper_min_pitch_deg'],-20)
        self.assertEqual(p['physical']['mass_kg'],2100)
        self.assertEqual(inventory(p['task_function'])['upper_missile'],8)
        self.assertEqual(resolved_profile('UGV')['physical']['mass_kg'],2000)
    def test_invalid_count_coefficient_fov(self):
        for kind,edit in [('QUAV',{'range.hover_range_factor':1.2}),('UGV',{'task_function.upper_missile_count':2.5}),('UGV',{'task_function.front_fov_h_deg':400})]:
            with self.assertRaises(ValueError):resolved_profile(kind,{kind:edit})
    def test_hover_and_motion_are_distinct_and_no_time_budget(self):
        rate=.9*71.6/3.6;b=MissionBudget(1e30,30000,last_end=0,hover_rate_mps=rate)
        b.charge(60,(0,0,10,0),(0,0,10,0));self.assertAlmostEqual(b.used_path,1074)
        b.charge(61,(0,0,10,0),(3,4,10,0));self.assertAlmostEqual(b.actual_path_m,5)
        b.pause_until(62);self.assertAlmostEqual(b.used_path,1074+5+rate)
        with self.assertRaises(ConstraintViolation):b.charge(1e5,(3,4,10,0),(3,4,10,0))
    def test_ground_wait_has_no_hover_cost(self):
        b=MissionBudget(1e30,400000,last_end=0);b.charge(10000,(0,0,0,0),(0,0,0,0));self.assertEqual(b.used_path,0)

    def test_battery_keeps_one_baseline_across_tasks_and_hover(self):
        from interop.fused_parameters import sync_range_status
        budget=MissionBudget(1e30,1000,last_end=0,hover_rate_mps=10)
        state=dict(battery=80,_mission_budget=budget,return_profile=dict(motion=dict(range_based=True,max_range_m=1000)))
        budget.charge(10,(0,0,10,0),(0,0,10,0));sync_range_status(state)
        self.assertAlmostEqual(state['battery'],72)
        sync_range_status(state);self.assertAlmostEqual(state['battery'],72)
        budget.charge(20,(0,0,10,0),(100,0,10,0));sync_range_status(state)
        self.assertAlmostEqual(state['battery'],64)
        self.assertEqual(state['range_status']['hover_path_m'],100)
    def test_planned_wait_matches_hover_accounting(self):
        p=SimpleNamespace(motion_spec=motion_spec_for('QUAV'),altitude_m=10,speed_mps=10)
        distance,_=Planner._synchronization_wait_cost(p,60);self.assertAlmostEqual(distance,1074)
    def test_turn_radius_varies_with_speed(self):
        low=limits_for('QUAV',1);high=limits_for('QUAV',71.6/3.6)
        self.assertGreaterEqual(low.min_turn_radius,5)
        self.assertGreaterEqual(high.min_turn_radius,(71.6/3.6)**2/6-1e-7)
    def test_oriented_box_and_vertical_separation(self):
        e={'length_m':4.,'width_m':1.,'height_m':2.}
        body=rectangle((0,0),e,0)
        wall=[(-1,1),(1,1),(1,2),(-1,2)]
        self.assertFalse(overlap(body,wall));self.assertTrue(overlap(rectangle((0,0),e,math.pi/2),wall))
        self.assertTrue(separated((0,0,5,0),(0,0,5,0),e,(0,0,0,0),(0,0,0,0),e,True,False))
        rotating=swept_pose((0,0,5,0),(0,0,5,math.pi/2),e)
        self.assertTrue(overlap(rotating,wall))
    def test_precision_and_inventory(self):
        p=resolved_profile('QUAV');self.assertAlmostEqual(p['planning']['max_speed_mps'],71.6/3.6)
        self.assertEqual(inventory(resolved_profile('TANK')['task_function'])['machine_gun'],300)
        self.assertEqual(inventory(resolved_profile('PLANE')['task_function'])['tracking_right'],2)

    def test_max_speed_edit_clamps_default_and_yaw_limit_is_canonical(self):
        p=resolved_profile('QUAV',{'QUAV':{'planning.max_speed_mps':10}})
        self.assertEqual(p['planning']['planning_speed_mps'],10)
        spec=motion_spec_for('TANK')
        self.assertEqual(spec['max_yaw_rate_rad_s'],resolved_profile('TANK')['planning']['max_yaw_rate_rad_s'])

    def test_channel_limits_and_initial_ammunition(self):
        from interop.message import parse_message
        from tests.test_profile_contract import inputs
        msg,formation=inputs('QUAV');unit=formation['formation']['units'][0]
        unit['sensor']={'type':'lidar'}
        platform=parse_message(msg,formation).platforms[0]
        self.assertEqual(platform.sensor_spec['range_m'],70)
        unit['sensor']['range_m']=71
        with self.assertRaisesRegex(ValueError,'点云能力上限'):parse_message(msg,formation)
        msg,formation=inputs('PLANE')
        platform=parse_message(msg,formation).platforms[0]
        self.assertEqual(platform.sensor_spec['range_m'],10000)
        self.assertEqual(platform.ammo,2)
