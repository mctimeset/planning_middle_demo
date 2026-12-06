"""Editable sensor capabilities and task radii keep separate runtime meanings."""
from copy import deepcopy
from types import SimpleNamespace
import unittest

from interop.gate import sensor_ok
from interop.message import parse_message
from interop.runtime import to_v2_dict
from workbench_patrol_editor import _check_settings
from tests.test_interop import formation, message, point_task


class SensorRangeTests(unittest.TestCase):
    def test_four_class_overrides_survive_all_five_runtime_conversions(self):
        from workbench_task_editor import editor_task_types
        radii = dict(UGV=10.5, TANK=20.25, PLANE=80.5, QUAV=40.75)
        for kind, template in editor_task_types().items():
            with self.subTest(kind=kind):
                task = deepcopy(template['demo'])
                task['params']['sensor_radius_by_class_m'] = radii
                from workbench_server import interop_inputs_for
                preset = {'T-PTL':'interop_patrol','T-SEC':'interop_containment','T-RCN':'interop_recon','T-ASL':'interop_asl','T-HLD':'interop_hold'}[kind]
                _, full_formation = interop_inputs_for(preset)
                full_formation['constraints'] = []
                scene = parse_message(message(tasks=[task]), full_formation)
                data = to_v2_dict(scene)
                self.assertEqual(data['jobs'][0]['_behavior']['sensor_radius_by_class_m'], radii)

    def test_all_behaviors_export_platform_radii_for_replay(self):
        from tests.test_formation_phases import task_runner
        from mock_fleet import MockFleet
        radii = dict(UGV=10.5, TANK=20.25, PLANE=80.5, QUAV=40.75)
        for kind in ('patrol', 'recon', 'blockade', 'hold', 'assault'):
            with self.subTest(kind=kind):
                runner, _ = task_runner(kind)
                behavior = runner.behavior
                behavior.params['sensor_radius_by_class_m'] = radii
                caps = {pid: dict(behavior.platform_caps[pid], kind=cls,
                    can_climb=cls in ('PLANE', 'QUAV'))
                    for pid, cls in zip(behavior.pids, radii)}
                behavior.set_platform_caps(caps)
                expected = dict(zip(behavior.pids, radii.values()))
                self.assertEqual({pid: behavior.sensor_radius_for(pid) for pid in behavior.pids}, expected)
                if kind in ('patrol', 'recon'):
                    self.assertEqual(behavior.sensor_radii, expected)
                structure = MockFleet(motion='real', nav=runner.nav)._behavior_structure(behavior)
                self.assertEqual(structure['sensor_radii'], expected)
                self.assertEqual(structure['sensor_radius_by_class_m'], radii)

    def test_containment_discovery_uses_the_observing_platform_radius(self):
        from tests.test_formation_phases import task_runner
        runner, _ = task_runner('blockade')
        behavior = runner.behavior
        short, long = behavior.pids[:2]
        behavior.params['sensor_radius_by_class_m'] = dict(UGV=5, TANK=20)
        behavior.platform_caps[long]['kind'] = 'TANK'
        poses = {pid: (1000,1000) for pid in behavior.pids}
        poses[short] = (0,0)
        self.assertIsNone(behavior._nearest_observer(poses, (15,0)))
        poses[long] = (0,0)
        self.assertEqual(behavior._nearest_observer(poses, (15,0)), long)

    def test_coverage_does_not_apply_longest_range_to_every_observer(self):
        from containment_geom import coverage_ratio
        samples = [{'point': [10,0]}, {'point': [85,0]}]
        self.assertEqual(coverage_ratio(samples, [(0,0), (100,0)], [1,20]), .5)
        self.assertEqual(coverage_ratio(samples, [(0,0), (100,0)], 20), 1)

    def test_containment_and_hold_measure_coverage_with_each_platform_radius(self):
        from tests.test_formation_phases import task_runner
        for kind in ('blockade', 'hold'):
            with self.subTest(kind=kind):
                runner, _ = task_runner(kind)
                behavior = runner.behavior
                short, long = behavior.pids[:2]
                behavior.platform_caps[long]['kind'] = 'TANK'
                behavior.params['sensor_radius_by_class_m'] = dict(UGV=1, TANK=20, QUAV=1)
                behavior.samples = [{'point': [10,0]}, {'point': [85,0]}]
                poses = {pid: (1000,1000) for pid in behavior.pids}
                poses[short], poses[long] = (0,0), (100,0)
                if kind == 'blockade':
                    behavior._on_post = {short: True, long: True}
                    behavior._track_control(poses, 1, 1)
                else:
                    behavior.on_post = {short: True, long: True}
                    behavior._track_observation(poses, 1, 1)
                self.assertEqual(behavior._last_coverage, .5)

    def test_hold_air_watch_depends_on_aircraft_sensing_distance(self):
        from tests.test_formation_phases import task_runner
        runner, _ = task_runner('hold')
        behavior = runner.behavior
        behavior.params['sensor_radius_by_class_m'] = dict(QUAV=1)
        poses = {pid: (50,0) for pid in behavior.pids}
        self.assertFalse(behavior._air_on_station(poses))
        behavior.params['sensor_radius_by_class_m']['QUAV'] = 20
        self.assertTrue(behavior._air_on_station(poses))

    def test_invalid_class_ranges_are_rejected_at_message_boundary(self):
        for value in ({}, {'WING': 40}, {'UGV': 0}, {'TANK': -1},
                      {'PLANE': float('inf')}, {'QUAV': True}, {'UGV': '40'}):
            with self.subTest(value=value), self.assertRaises(ValueError):
                task = point_task(params={'sensor_radius_by_class_m': value})
                parse_message(message(tasks=[task]), formation(constraints=[]))

    def test_platform_distance_survives_parsing_and_changes_capability_gate(self):
        task = point_task(params={'sensor_required': {'type': 'eo', 'min_range_m': 1000}})
        units = formation(constraints=[])
        unit = units['formation']['units'][0]
        unit['sensor'] = dict(type='eo', range_m=4321.25, fov_deg=60, resolution_m=.3)
        scene = parse_message(message(tasks=[task]), units)
        platform = scene.platforms[0]
        self.assertEqual(platform.sensor_spec['range_m'], 4321.25)
        self.assertTrue(sensor_ok(platform, scene.tasks[0].params['sensor_required'])[0])
        unit['sensor']['range_m'] = 500.5
        scene = parse_message(message(tasks=[task]), units)
        self.assertFalse(sensor_ok(scene.platforms[0], scene.tasks[0].params['sensor_required'])[0])

    def test_task_radius_survives_runtime_conversion_without_changing_platform_range(self):
        from workbench_task_editor import editor_task_types
        for kind, template in editor_task_types().items():
            with self.subTest(kind=kind):
                task = deepcopy(template['demo'])
                radius = {'ground': 42.5, 'air': 85.25} if kind in ('T-PTL','T-RCN') else 52.5
                task['params']['sensor_radius_m'] = radius
                from workbench_server import interop_inputs_for
                preset = {'T-PTL':'interop_patrol','T-SEC':'interop_containment','T-RCN':'interop_recon','T-ASL':'interop_asl','T-HLD':'interop_hold'}[kind]
                _, full_formation = interop_inputs_for(preset)
                full_formation['constraints'] = []
                scene = parse_message(message(tasks=[task]), full_formation)
                _check_settings(scene.tasks[0])
                job = to_v2_dict(scene)['jobs'][0]
                self.assertEqual(job['_behavior']['sensor_radius_m'], radius)
                self.assertEqual(scene.platforms[0].sensor_spec['range_m'], 2500)

    def test_assault_display_radius_rejects_invalid_values(self):
        for value in (0, -1, float('nan'), float('inf'), True, '50'):
            with self.subTest(value=value), self.assertRaises(ValueError):
                _check_settings(SimpleNamespace(task_id='A', task_type='T-ASL',
                    params={'sensor_radius_m': value}, window_start_s=0))
        _check_settings(SimpleNamespace(task_id='A', task_type='T-ASL',
            params={'sensor_radius_m': .25}, window_start_s=0))
