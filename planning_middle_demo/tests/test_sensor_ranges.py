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
    def test_resolution_expands_scalar_dict_and_default_inputs(self):
        from sensor_ranges import resolve_platform_radii
        caps = {
            'u1': dict(kind='UGV', sensor='eo', sensor_range_m=100.0),
            'p1': dict(kind='PLANE', sensor='sar', sensor_range_m=500.0),
        }
        scalar = resolve_platform_radii(
            {'sensor_radius_m': 35.0}, list(caps), caps)
        self.assertEqual({pid: row['radius_m'] for pid, row in scalar.items()},
                         {'u1': 35.0, 'p1': 35.0})
        self.assertTrue(all(row['source'] == 'scalar'
                            for row in scalar.values()))
        grouped = resolve_platform_radii(
            {'sensor_radius_m': {'ground': 16.0, 'air': 23.0}},
            list(caps), caps)
        self.assertEqual({pid: row['radius_m'] for pid, row in grouped.items()},
                         {'u1': 16.0, 'p1': 23.0})
        default = resolve_platform_radii({}, list(caps), caps)
        self.assertEqual({pid: row['radius_m']
                          for pid, row in default.items()},
                         {'u1': 100.0, 'p1': 500.0})
        self.assertTrue(all(row['source'] == 'capability_default'
                            for row in default.values()))

    def test_resolution_marks_missing_sensor_and_bad_override(self):
        from sensor_ranges import resolve_platform_radii
        caps = {
            'blind': dict(kind='UGV', sensor='none', sensor_range_m=0.0),
            'unknown': dict(kind='WING'),
        }
        rows = resolve_platform_radii(
            {'sensor_radius_mode': 'override',
             'sensor_radius_by_class_m': {'UGV': 50.0}},
            list(caps), caps)
        self.assertIsNone(rows['blind']['radius_m'])
        self.assertEqual(rows['blind']['reason'], '平台无传感器能力')
        self.assertIsNone(rows['unknown']['radius_m'])
        self.assertIn('平台感知能力上限', rows['unknown']['reason'])

    def test_every_dispatched_platform_has_radius_or_reason(self):
        from tests.test_formation_phases import task_runner
        from mock_fleet import MockFleet
        for kind in ('patrol', 'recon', 'blockade', 'hold', 'assault'):
            with self.subTest(kind=kind):
                runner, _ = task_runner(kind)
                behavior = runner.behavior
                behavior.params['sensor_radius_mode'] = 'override'
                behavior.params['sensor_radius_by_class_m'] = {
                    'UGV': 12.0, 'TANK': 18.0, 'PLANE': 30.0, 'QUAV': 24.0}
                behavior.set_platform_caps(behavior.platform_caps)
                structure = MockFleet(
                    motion='real', nav=runner.nav)._behavior_structure(behavior)
                self.assertEqual(set(structure['pids']), set(behavior.pids))
                for pid in behavior.pids:
                    has_radius = pid in structure['sensor_radii']
                    has_reason = pid in structure['sensor_radius_missing']
                    self.assertNotEqual(has_radius, has_reason,
                                        '每个平台必须有半径或明确原因')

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


class SensorInheritanceTests(unittest.TestCase):
    def test_same_class_devices_inherit_their_own_limits_in_all_behaviors(self):
        from tests.test_formation_phases import task_runner
        for kind in ('patrol', 'recon', 'blockade', 'hold', 'assault'):
            with self.subTest(kind=kind):
                runner, _ = task_runner(kind)
                b = runner.behavior
                b.params['sensor_radius_mode'] = 'inherit'
                caps = {pid: dict(cap, sensor_range_m=25.5 + i)
                        for i, (pid, cap) in enumerate(b.platform_caps.items())}
                b.set_platform_caps(caps)
                expected = {pid: cap['sensor_range_m'] for pid, cap in caps.items()}
                self.assertEqual({pid: b.sensor_radius_for(pid) for pid in b.pids}, expected)
                if kind in ('patrol', 'recon'):
                    self.assertEqual(b.sensor_radii, expected)
                from mock_fleet import MockFleet
                structure = MockFleet(motion='real', nav=runner.nav)._behavior_structure(b)
                self.assertEqual(structure['sensor_radii'], expected)

    def test_override_validation_checks_each_device_not_class_maximum(self):
        task = point_task(params={'sensor_radius_mode': 'override',
                                  'sensor_radius_by_class_m': {'UGV': 50.5}})
        f = formation(constraints=[])
        first = f['formation']['units'][0]
        first['sensor'] = dict(type='eo', range_m=50, fov_deg=60, resolution_m=.3)
        with self.assertRaisesRegex(ValueError, '超过平台能力上限'):
            parse_message(message(tasks=[task]), f)
        task['params']['sensor_radius_by_class_m']['UGV'] = 50
        scene = parse_message(message(tasks=[task]), f)
        job = to_v2_dict(scene)['jobs'][0]
        self.assertEqual(job['_behavior']['sensor_radius_mode'], 'override')
        from contracts_v2 import build_platforms, delivery_block
        platform = build_platforms(to_v2_dict(scene))[0]
        self.assertEqual(delivery_block(platform)['sensor_spec']['range_m'], 50)

    def test_partial_overrides_inherit_and_legacy_is_preserved(self):
        from sensor_ranges import task_radius
        params = dict(sensor_radius_mode='override', sensor_radius_by_class_m={'UGV': 10})
        self.assertEqual(task_radius(params, 'QUAV', 99), 99)
        self.assertEqual(task_radius(params, 'UGV', 50), 10)
        self.assertEqual(task_radius({'sensor_radius_m': 40}, 'UGV', 20), 40)
        with self.assertRaisesRegex(ValueError, '超过'):
            task_radius(params, 'UGV', 5)
        for mode in ('bad', True, 3):
            with self.assertRaises(ValueError):
                parse_message(message(tasks=[point_task(params={'sensor_radius_mode': mode})]), formation())

    def test_new_presets_use_small_radii_without_mutating_templates(self):
        from interop.demo_defaults import fleet_task_defaults, TASK_SENSOR_RADII_M
        raw = point_task(params={'sensor_radius_m': 40})
        before = deepcopy(raw)
        result = fleet_task_defaults(raw)
        self.assertEqual(result['params']['sensor_radius_mode'], 'override')
        self.assertEqual(result['params']['sensor_radius_by_class_m'], TASK_SENSOR_RADII_M)
        self.assertEqual(raw, before)

    def test_new_presets_and_editor_examples_use_small_effective_radii(self):
        from workbench_server import interop_inputs_for
        from workbench_task_editor import editor_task_types, TASK_DEFAULTS
        from interop.demo_defaults import TASK_SENSOR_RADII_M
        from sensor_ranges import task_radius
        for preset in ('interop_patrol', 'interop_recon', 'interop_containment',
                       'interop_hold', 'interop_asl'):
            with self.subTest(preset=preset):
                msg, units = interop_inputs_for(preset)
                params = msg['tasks'][0]['params']
                self.assertEqual(params['sensor_radius_mode'], 'override')
                self.assertEqual(params['sensor_radius_by_class_m'], TASK_SENSOR_RADII_M)
                scene = parse_message(msg, units)
                for unit in scene.platforms:
                    kind = unit.platform_class
                    maximum = unit.sensor_spec['range_m']
                    self.assertEqual(task_radius(params, kind, maximum), TASK_SENSOR_RADII_M[kind])
                    self.assertGreater(maximum, TASK_SENSOR_RADII_M[kind])
        for kind, spec in editor_task_types().items():
            with self.subTest(editor=kind):
                self.assertEqual(spec['demo']['params']['sensor_radius_mode'], 'override')
                self.assertEqual(spec['demo']['params']['sensor_radius_by_class_m'], TASK_SENSOR_RADII_M)
                self.assertEqual(TASK_DEFAULTS[kind]['params']['sensor_radius_by_class_m'], TASK_SENSOR_RADII_M)
        multi, units = interop_inputs_for('interop_bench_multitask')
        self.assertEqual(len(multi['tasks']), 5)
        for task in multi['tasks']:
            self.assertEqual(task['params']['sensor_radius_mode'], 'override')
            self.assertEqual(task['params']['sensor_radius_by_class_m'], TASK_SENSOR_RADII_M)
        parse_message(multi, units)

    def test_new_defaults_preserve_explicit_modes_and_custom_radii(self):
        from interop.demo_defaults import fleet_task_defaults, platform_contract_inputs
        for params in ({'sensor_radius_mode': 'inherit'},
                       {'sensor_radius_mode': 'override', 'sensor_radius_by_class_m': {'UGV': 12.5}},
                       {'sensor_radius_by_class_m': {'UGV': 12.5}}):
            raw = point_task(params=deepcopy(params))
            before = deepcopy(raw)
            result = fleet_task_defaults(raw)
            msg = message(tasks=[raw])
            frozen = deepcopy(msg)
            contracted, _ = platform_contract_inputs(msg, formation())
            for converted in (result, contracted['tasks'][0]):
                for key, value in params.items():
                    self.assertEqual(converted['params'][key], value)
            self.assertEqual(raw, before)
            self.assertEqual(msg, frozen)

    def test_new_default_radii_are_independent_between_tasks(self):
        from interop.demo_defaults import fleet_task_defaults, TASK_SENSOR_RADII_M
        first = fleet_task_defaults(point_task())
        second = fleet_task_defaults(point_task())
        first['params']['sensor_radius_by_class_m']['UGV'] = 1
        self.assertEqual(second['params']['sensor_radius_by_class_m']['UGV'], 50)
        self.assertEqual(TASK_SENSOR_RADII_M['UGV'], 50)


    def test_real_dispatch_delivers_sensor_limit_into_runtime_and_replay(self):
        from tests.test_profile_contract import inputs
        from interop.runtime import InteropPlanner, nav_from_scenario
        from run_demo_v2 import simulate
        msg, f = inputs('QUAV')
        msg['tasks'][0]['params']['sensor_radius_mode'] = 'inherit'
        f['formation']['units'][0]['sensor'] = dict(type='eo', range_m=73.25, fov_deg=90, resolution_m=.5)
        scene = parse_message(msg, f)
        observed = []
        def inspect(core, fleet, now):
            for job in fleet.jobs.values():
                runner = job.get('bh_runner')
                if runner:
                    observed.append(dict(runner.behavior.sensor_radii))
        simulate(to_v2_dict(scene), planner=InteropPlanner(scene),
                 nav=nav_from_scenario(scene), behavior=True, motion='real',
                 max_ticks=5, after_tick=inspect)
        self.assertTrue(observed, 'No behavior was actually dispatched')
        from fleet import pid_of
        expected = {pid_of(scene.platforms[0].robot_id): 73.25}
        self.assertTrue(all(radii == expected for radii in observed), observed)
