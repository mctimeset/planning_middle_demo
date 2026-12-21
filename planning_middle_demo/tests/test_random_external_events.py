# -*- coding: utf-8 -*-
"""Random external ingress, sensor discovery and five-task reactions."""
from copy import deepcopy
import math
import unittest

from behaviors import AreaReconBehavior, Behavior, ContainmentBehavior
from city_nav import NavMap
from external_events import (
    containment_target, generate_external_specs, hold_event,
    normalize_random_external_events, patrol_target, rcn_target)
from interop.demo_defaults import TASK_SENSOR_RADII_M
from interop.message import parse_message
from interop.runtime import to_v2_dict
from workbench_server import interop_inputs_for
from workbench_attack_defaults import apply_workbench_attack_defaults
from tests.test_behaviors import run as run_patrol, scenario as patrol_scenario
from tests.test_containment import (
    _Nav as ContainmentNav, _params as containment_params,
    _run as run_containment)
from tests.test_hold import (
    _behavior as hold_behavior, _run as run_hold)
from tests.test_task_attack_integration import (
    TaskPolicyRuntimeTests, kinds, real_run)
from city_nav import build_nav
from behaviors import make_behavior


CONFIG = dict(
    enabled=True, seed=17, count=1, start_delay_s=0, interval_s=2,
    speed_mps=4, standoff_m=30, penetration_m=30,
    track_duration_s=5, target_type='UGV', authorized=False,
    compliance=False, kind='probe')
SQUARE = [[-60, -60], [60, -60], [60, 60], [-60, 60]]
BOUNDS = [-160, -160, 160, 160]


def _inside(point, polygon):
    x, y = point
    result = False
    for index, (x0, y0) in enumerate(polygon):
        x1, y1 = polygon[(index + 1) % len(polygon)]
        if ((y0 > y) != (y1 > y)
                and x < (x1 - x0) * (y - y0) / (y1 - y0) + x0):
            result = not result
    return result


def _segment_distance(point, start, goal):
    vx, vy = goal[0] - start[0], goal[1] - start[1]
    length2 = vx * vx + vy * vy
    if length2 <= 0:
        return math.dist(point, start)
    fraction = ((point[0] - start[0]) * vx
                + (point[1] - start[1]) * vy) / length2
    fraction = max(0.0, min(1.0, fraction))
    return math.hypot(point[0] - (start[0] + vx * fraction),
                      point[1] - (start[1] + vy * fraction))


def _kind(history, name):
    return [event for event in history if event['kind'] == name]


class ExternalModelTests(unittest.TestCase):
    def test_seeded_paths_start_outside_and_enter_the_region(self):
        first = generate_external_specs(
            CONFIG, job_id='T1', task_type='T-RCN', center=[0, 0],
            polygon=SQUARE, bounds=BOUNDS)[0]
        repeated = generate_external_specs(
            CONFIG, job_id='T1', task_type='T-RCN', center=[0, 0],
            polygon=SQUARE, bounds=BOUNDS)[0]
        changed = generate_external_specs(
            dict(CONFIG, seed=18), job_id='T1', task_type='T-RCN',
            center=[0, 0], polygon=SQUARE, bounds=BOUNDS)[0]
        self.assertEqual(first, repeated)
        self.assertNotEqual(first['start'], changed['start'])
        self.assertFalse(_inside(first['start'], SQUARE))
        self.assertTrue(_inside(first['goal'], SQUARE))
        self.assertTrue(first['external_generated'])
        self.assertTrue(first['ingress'])
        self.assertEqual(first['target_type'], 'UGV')

    def test_focus_points_do_not_force_ingress_through_task_platforms(self):
        square = [[-300, -300], [300, -300], [300, 300], [-300, 300]]
        bounds = [-500, -500, 500, 500]
        focus = [[-300.0, 100.0], [300.0, -100.0]]
        starts = set()
        for seed in range(6):
            with self.subTest(seed=seed):
                spec = generate_external_specs(
                    dict(CONFIG, seed=seed, penetration_m=20,
                         standoff_m=45),
                    job_id='T1', task_type='T-SEC', center=[0, 0],
                    polygon=square, bounds=bounds,
                    focus_points=focus, focus_radius_m=35)[0]
                self.assertFalse(_inside(spec['start'], square))
                self.assertTrue(_inside(spec['goal'], square))
                self.assertTrue(all(
                    _segment_distance(point, spec['start'], spec['goal'])
                    > 35
                    for point in focus))
                starts.add(tuple(spec['start']))
        self.assertGreater(len(starts), 1)

    def test_config_contract_rejects_invalid_fields_and_bad_counts(self):
        normalized = normalize_random_external_events(
            dict(CONFIG, target_type='tank'), 'T1')
        self.assertEqual(normalized['target_type'], 'TANK')
        for invalid in (
                dict(CONFIG, count=0), dict(CONFIG, speed_mps=0),
                dict(CONFIG, target_type='building'),
                dict(CONFIG, unknown=1)):
            with self.subTest(invalid=invalid):
                with self.assertRaises(ValueError):
                    normalize_random_external_events(invalid, 'T1')
        disabled = normalize_random_external_events(None, 'T1')
        self.assertFalse(disabled['enabled'])
        self.assertEqual(generate_external_specs(
            disabled, job_id='T1', task_type='T-RCN', center=[0, 0],
            polygon=SQUARE, bounds=BOUNDS), [])


class RuntimeContractTests(unittest.TestCase):
    def test_workbench_defaults_enable_random_ingress_and_automatic_attack(self):
        cases = {
            'interop_recon': 'T-RCN',
            'interop_patrol': 'T-PTL',
            'interop_containment': 'T-SEC',
            'interop_hold': 'T-HLD',
            'interop_asl': 'T-ASL',
        }
        for preset, task_type in cases.items():
            with self.subTest(preset=preset):
                message, formation = interop_inputs_for(preset)
                task = message['tasks'][0]
                self.assertEqual(task['task_type'], task_type)
                policy = task['params']['attack_policy']
                self.assertTrue(policy['enabled'])
                self.assertTrue(policy['auto'])
                self.assertEqual(
                    policy['target_ids'],
                    ['@external'] if task_type == 'T-ASL' else ['@task'])
                self.assertEqual(policy['weapons'], [])
                external = task['params']['random_external_events']
                self.assertTrue(external['enabled'])
                self.assertGreaterEqual(external['seed'], 1)
                self.assertEqual(external['target_type'], 'UGV')
                self.assertEqual(external['penetration_m'], 220.0)
                self.assertEqual(external['count'], 4)
                self.assertGreaterEqual(external['standoff_m'], 300)
                if task_type == 'T-ASL':
                    self.assertEqual(task['params']['target_type'], 'building')
                mobile_targets = [
                    task['params'].get('tracking_target'),
                    task['params'].get('observation_target'),
                ] + list(task['params'].get('intruders') or []) + list(
                    task['params'].get('enemy_events') or [])
                self.assertTrue(all(
                    target.get('target_type') == 'UGV'
                    for target in mobile_targets if isinstance(target, dict)))
                parse_message(message, formation)

    def test_explicit_workbench_disable_is_not_replaced_by_defaults(self):
        message, _ = interop_inputs_for('interop_patrol')
        task = message['tasks'][0]
        task['params']['attack_policy'] = dict(
            task['params']['attack_policy'], enabled=False)
        task['params']['random_external_events'] = dict(
            task['params']['random_external_events'], enabled=False, seed=321)
        applied = apply_workbench_attack_defaults(message)['tasks'][0]['params']
        self.assertFalse(applied['attack_policy']['enabled'])
        self.assertFalse(applied['random_external_events']['enabled'])
        self.assertEqual(applied['random_external_events']['seed'], 321)

    def test_new_contact_speed_is_slower_and_explicit_speed_is_preserved(self):
        from external_events import RANDOM_EXTERNAL_DEFAULTS
        self.assertEqual(RANDOM_EXTERNAL_DEFAULTS['speed_mps'], 1.5)
        for preset in ('interop_recon', 'interop_patrol', 'interop_containment',
                       'interop_hold', 'interop_asl'):
            message, _ = interop_inputs_for(preset)
            task = message['tasks'][0]
            self.assertEqual(task['params']['random_external_events']['speed_mps'], 1.5)
            task['params']['random_external_events']['speed_mps'] = 4.0
            applied = apply_workbench_attack_defaults(message)
            self.assertEqual(applied['tasks'][0]['params']['random_external_events']['speed_mps'], 4.0)

    def test_default_patrol_configuration_fires_without_manual_attack_details(self):
        message, formation = interop_inputs_for('interop_patrol')
        self.assertEqual(
            message['tasks'][0]['params']['attack_policy']['weapons'], [])
        message['tasks'][0]['params']['random_external_events']['seed'] = 17
        report, audit = real_run(
            deepcopy(message), deepcopy(formation), max_ticks=1000)
        self.assertTrue(report['all_succeeded'])
        entered = kinds(audit, 'external_event_entered_scene')
        detected = kinds(audit, 'external_event_detected')
        policy = kinds(audit, 'attack_policy_action')
        fired = kinds(audit, 'attack_fired')
        resolved = kinds(audit, 'attack_resolved')
        self.assertTrue(entered and detected and policy and fired and resolved)
        entered_at = {event['target_id']: event['t'] for event in entered}
        self.assertEqual(len(entered_at), 4)
        self.assertTrue(all(event['t'] > entered_at[event['target_id']]
                            for event in detected))
        approach = kinds(audit, 'external_contact_approach')
        self.assertTrue(approach)
        self.assertTrue(all(event['range_m'] > event['attack_range_m'] for event in approach))
        self.assertLessEqual(entered[0]['t'], detected[0]['t'])
        self.assertIn(policy[0]['target'], {event['target_id'] for event in entered})
        self.assertEqual(fired[0]['target'], policy[0]['target'])
        self.assertIn(fired[0]['weapon'], ('upper_missile', 'lower_missile',
                                           'right_rocket', 'left_rocket',
                                           'machine_gun'))

    def test_default_recon_configuration_fires_without_manual_attack_details(self):
        message, formation = interop_inputs_for('interop_recon')
        task = message['tasks'][0]
        self.assertEqual(
            task['params']['platform_mix']['counts'],
            {'TANK': 2, 'QUAV': 1})
        self.assertEqual(task['params']['attack_policy']['weapons'], [])
        task['params']['random_external_events']['seed'] = 17
        report, audit = real_run(
            deepcopy(message), deepcopy(formation), max_ticks=600)
        entered = kinds(audit, 'external_event_entered_scene')
        detected = kinds(audit, 'external_event_detected')
        policy = kinds(audit, 'attack_policy_action')
        fired = kinds(audit, 'attack_fired')
        resolved = kinds(audit, 'attack_resolved')
        self.assertTrue(entered and detected and policy and fired and resolved)
        self.assertLessEqual(entered[0]['t'], detected[0]['t'])
        self.assertIn(policy[0]['target'], {event['target_id'] for event in entered})
        self.assertEqual(fired[0]['target'], policy[0]['target'])
        # Default probabilities allow misses; require a real adjudicated outcome.
        self.assertTrue(all(isinstance(item['hit'], bool) for item in resolved))
        self.assertEqual(len(fired), len(resolved))

    def test_default_assault_policy_attacks_only_the_external_contact(self):
        message, formation = interop_inputs_for('interop_asl')
        task = message['tasks'][0]
        self.assertEqual(task['params']['attack_policy']['target_ids'],
                         ['@external'])
        task['params']['random_external_events']['seed'] = 17
        report, audit = real_run(
            deepcopy(message), deepcopy(formation), max_ticks=1000)
        self.assertTrue(report['all_succeeded'])
        entered = kinds(audit, 'external_event_entered_scene')
        detected = kinds(audit, 'external_event_detected')
        policy = kinds(audit, 'attack_policy_action')
        fired = kinds(audit, 'attack_fired')
        resolved = kinds(audit, 'attack_resolved')
        self.assertTrue(entered and detected and policy and fired and resolved)
        target_id = policy[0]['target']
        self.assertIn(target_id, {event['target_id'] for event in entered})
        self.assertEqual(policy[0]['target'], target_id)
        self.assertEqual(fired[0]['target'], target_id)
        self.assertTrue(resolved[0]['hit'])
        self.assertNotEqual(fired[0]['target'], task['params']['target_id'])

    def test_expanded_containment_ingress_is_spread_around_the_boundary(self):
        from interop.demo_defaults import fit_demo_area_defaults
        from interop.urban_maps import _map_items
        message, formation = interop_inputs_for('interop_containment')
        message = fit_demo_area_defaults(
            message, _map_items('overture_full')['bounds'])
        area = message['tasks'][0]['target']['defense_area']
        gates = message['tasks'][0]['params'].get('gates') or []
        parsed = parse_message(message, formation)
        data = to_v2_dict(parsed, message, formation)
        job = next(row for row in data['jobs']
                   if row.get('_task_type') == 'T-SEC')
        external = [target for target in job['_behavior']['intruders']
                    if target.get('external_generated')]
        self.assertTrue(external)
        for spec in external:
            self.assertFalse(_inside(spec['start'], area))
            self.assertTrue(_inside(spec['goal'], area))
            self.assertGreaterEqual(min(math.dist(gate['point'], spec['start'])
                                        for gate in gates), 180)
        self.assertEqual(len(external), 4)
        self.assertEqual(len({tuple(spec['start']) for spec in external}), 4)

    def test_all_five_tasks_receive_seeded_external_specs(self):
        cases = {
            'interop_recon': 'tracking_target',
            'interop_patrol': 'observation_target',
            'interop_containment': 'intruders',
            'interop_hold': 'enemy_events',
            'interop_asl': 'external_targets',
        }
        for preset, field in cases.items():
            with self.subTest(preset=preset):
                message, formation = interop_inputs_for(preset)
                message = deepcopy(message)
                message['tasks'][0]['params']['random_external_events'] = dict(
                    CONFIG, count=1)
                parsed = parse_message(message, formation)
                first = to_v2_dict(parsed, message, formation)
                second = to_v2_dict(
                    parse_message(deepcopy(message), formation),
                    deepcopy(message), deepcopy(formation))
                job = next(item for item in first['jobs']
                           if item['_task_type'] == parsed.tasks[0].task_type)
                value = job['_behavior'][field]
                item = value[0] if isinstance(value, list) else value
                repeated_job = next(
                    row for row in second['jobs']
                    if row['job_id'] == job['job_id'])
                repeated = repeated_job['_behavior'][field]
                repeated_item = (repeated[0] if isinstance(repeated, list)
                                 else repeated)
                self.assertTrue(item['external_generated'])
                self.assertEqual(item['start'], repeated_item['start'])
                self.assertEqual(item['goal'], repeated_item['goal'])
                self.assertGreater(TASK_SENSOR_RADII_M['UGV'], 50)

    def test_parser_accepts_multiple_targets_for_recon_and_patrol(self):
        for preset in ('interop_recon', 'interop_patrol'):
            message, formation = interop_inputs_for(preset)
            message = deepcopy(message)
            message['tasks'][0]['params']['random_external_events'] = dict(
                CONFIG, count=4)
            with self.subTest(preset=preset):
                parsed = parse_message(message, formation)
                self.assertEqual(parsed.tasks[0].params['random_external_events']['count'], 4)


class BehaviorDetectionTests(unittest.TestCase):
    def test_patrol_enters_detects_and_reports(self):
        spec = generate_external_specs(
            CONFIG, job_id='J6', task_type='T-PTL', center=[0, 0],
            polygon=[[-20, -20], [20, -20], [20, 20], [-20, 20]],
            bounds=[-100, -100, 100, 100])[0]
        scene = patrol_scenario()
        nav, _ = build_nav(scene)
        job = next(item for item in scene['jobs'] if item['job_id'] == 'J6')
        loop = make_behavior(job, nav, ['rover_01']).loop
        behavior = make_behavior(
            job, nav, ['rover_01'],
            params=dict(
                waypoints=loop, cycles=1,
                sensor_radius_by_class_m={'UGV': 180},
                observation_target=patrol_target(spec)))
        behavior.set_platform_caps({
            'rover_01': dict(kind='UGV', can_climb=False,
                             sensor_range_m=500)})
        run_patrol(behavior, {'rover_01': behavior.loop[0]}, max_steps=300)
        entered = _kind(behavior.history, 'external_event_entered_scene')
        detected = _kind(behavior.history, 'external_event_detected')
        self.assertTrue(entered and detected)
        self.assertLessEqual(detected[0]['range'],
                             detected[0]['sensor_radius_m'])
        self.assertGreater(behavior.target_report_count, 0)

    def test_recon_enters_detects_and_starts_tracking(self):
        spec = generate_external_specs(
            dict(CONFIG, speed_mps=10, track_duration_s=1),
            job_id='RCN', task_type='T-RCN', center=[0, 0],
            polygon=SQUARE, bounds=BOUNDS)[0]
        params = dict(
            area=SQUARE, search_starts={'a': [0, 0]},
            search_strategy='parallel_sweep', cell=8,
            search_limit_s=120,
            sensor_radius_by_class_m={'QUAV': 200},
            coverage_target=.5, air_altitude={'a': 60},
            air_search_speed_mps=12, wait_for_all_arrivals=False,
            tracking_target=rcn_target(spec))
        behavior = AreaReconBehavior(
            dict(job_id='RCN', pos=[0, 0]),
            NavMap((-150, -150, 150, 150), []), ['a'], params)
        behavior.set_platform_caps({
            'a': dict(kind='QUAV', can_climb=True, start_z=60,
                      sensor_range_m=500)})
        poses = {'a': (0.0, 0.0)}
        for index in range(100):
            result = behavior.step(poses, float(index), 1.0)
            point = (result.get('targets') or {}).get('a')
            if point:
                poses['a'] = (point[0], point[1])
            if result.get('done'):
                break
        self.assertTrue(_kind(
            behavior.history, 'external_event_entered_scene'))
        detected = _kind(behavior.history, 'external_event_detected')
        self.assertTrue(detected)
        self.assertLessEqual(detected[0]['range'],
                             detected[0]['sensor_radius_m'])
        self.assertTrue(_kind(behavior.history, 'recon_track_started'))
        self.assertTrue(_kind(behavior.history, 'recon_track_completed'))

    def test_containment_detects_and_assigns_interceptor(self):
        spec = generate_external_specs(
            dict(CONFIG, kind='intruder'), job_id='T1', task_type='T-SEC',
            center=[0, 0], polygon=SQUARE, bounds=BOUNDS)[0]
        params = containment_params(
            area=SQUARE, intruders=[containment_target(spec)],
            target_start_mode='after_control')
        params['sensor_radius_by_class_m'] = {'UGV': 180}
        behavior = ContainmentBehavior(
            dict(job_id='T1', pos=[0, 0]), ContainmentNav(),
            ['U1', 'U2', 'U3'], params)
        behavior.set_platform_caps({
            pid: dict(kind='UGV', sensor_range_m=500)
            for pid in behavior.pids})
        run_containment(behavior, steps=50)
        detected = _kind(behavior.history, 'external_event_detected')
        self.assertTrue(detected)
        self.assertLessEqual(detected[0]['range'],
                             detected[0]['sensor_radius_m'])
        self.assertTrue(_kind(behavior.history, 'intercept_assigned'))

    def test_hold_detects_ingress_before_enemy_response(self):
        spec = generate_external_specs(
            CONFIG, job_id='T1', task_type='T-HLD', center=[0, 40],
            region_radius_m=24, bounds=[-100, -100, 100, 200])[0]
        behavior = hold_behavior(
            caps={pid: dict(kind='UGV', sensor_range_m=500)
                  for pid in ('U1', 'U2', 'U3', 'U4')},
            enemy_events=[hold_event(spec)],
            counter_attack=dict(authorized=True, max_range_m=200,
                                allowed_in_position=True))
        behavior.params['sensor_radius_by_class_m'] = {'UGV': 180}
        behavior.sensor_radius = 180
        behavior._attack_external_policy = True
        run_hold(behavior, steps=80)
        entered = _kind(behavior.history, 'external_event_entered_scene')
        detected = _kind(behavior.history, 'external_event_detected')
        enemy = _kind(behavior.history, 'enemy_attack')
        designated = _kind(behavior.history, 'enemy_target_designated')
        self.assertTrue(entered and detected and enemy and designated)
        self.assertLessEqual(entered[0]['t'], detected[0]['t'])
        self.assertLessEqual(detected[0]['t'], enemy[0]['t'])
        self.assertEqual(detected[0]['target_id'],
                         designated[0]['target_id'])

    def test_assault_strikes_detected_external_target(self):
        helper = TaskPolicyRuntimeTests()
        message, formation = helper._assault_effect_inputs(
            'damage', max_actions=10)
        message['tasks'][0]['params']['random_external_events'] = dict(CONFIG)
        report, audit = real_run(message, formation, max_ticks=700)
        self.assertTrue(report['all_succeeded'])
        self.assertTrue(kinds(audit, 'external_event_entered_scene'))
        detected = kinds(audit, 'external_event_detected')
        self.assertTrue(detected)
        target_id = detected[0]['target_id']
        fired = [event for event in kinds(audit, 'attack_fired')
                 if event.get('target') == target_id]
        self.assertTrue(fired)


if __name__ == '__main__':
    unittest.main()
