"""Original task targets, finite policies and destruction semantics."""
from copy import deepcopy
import unittest

from attack_runtime import RuntimeAttacks
from attack_simulation import AttackSimulation, defaults
from behaviors import (AreaReconBehavior, ContainmentBehavior,
                       CN_STATE_WARNED, PatrolBehavior)
from city_nav import NavMap
from interop.message import WireError, parse_message
from interop.runtime import InteropPlanner, nav_from_scenario, to_v2_dict
from run_demo_v2 import simulate
from target_registry import (TargetRegistry, build_scene_entities,
                             normalize_target_type)
from task_attack_policy import (normalize_attack_policy,
                                validate_policy_actions)
from tests.test_attack_runtime import inputs
from tests.test_containment import (_Nav as ContainmentNav, _intruder,
                                    _params as containment_params)
from tests.test_hold import _behavior as hold_behavior, _run as run_hold
from tests.test_subtask_reassignment import _ugv
from workbench_target_editor import apply_targets, editor_targets
from workbench_task_editor import editor_task_types


def kinds(rows, kind):
    return [row['event'] for row in rows
            if (row.get('event') or {}).get('kind') == kind]


def real_run(message, formation, *, max_ticks=600, mode='normal',
             max_attempts=2):
    parsed = parse_message(message, formation)
    data = to_v2_dict(parsed, message, formation)
    return simulate(
        data, mode=mode, max_attempts=max_attempts,
        motion='real', behavior=True, max_ticks=max_ticks,
        planner=InteropPlanner(parsed, data=data),
        nav=nav_from_scenario(parsed))


class PolicyContractTests(unittest.TestCase):
    def test_policy_defaults_and_overlap_validation(self):
        from workbench_attack_defaults import default_attack_policy
        policy = normalize_attack_policy(dict(
            enabled=True, weapons=['upper_missile'], max_actions=3,
            deadline_s=0), 'TASK')
        self.assertEqual(policy['target_ids'], ['@task'])
        self.assertEqual(policy['max_actions'], 3)
        self.assertTrue(policy['auto'])
        self.assertFalse(policy['manual'])
        self.assertIsNone(policy['deadline_s'])
        bad = dict(id='A', target='IN-1', weapon='upper_missile')
        policy['target_ids'] = ['IN-1']
        with self.assertRaisesRegex(ValueError, '重叠'):
            validate_policy_actions(policy, [bad], 'TASK')
        with self.assertRaisesRegex(ValueError, '至少允许'):
            normalize_attack_policy(dict(
                enabled=True, auto=False, manual=False,
                weapons=['upper_missile']), 'TASK')
        default = default_attack_policy({})
        self.assertEqual(default['max_actions'], 0)
        self.assertEqual(default['ammo_budget'], 0)
        self.assertFalse(default['stop_on_target_destroyed'])
        self.assertEqual(default['target_priority'], 'listed')
        self.assertEqual(default['weapon_selection'], 'efficient')
        self.assertEqual(default['engagement_order'], 'target_first')

    def test_parser_rejects_duplicate_and_accepts_suppress_or_seize_policy(self):
        message, formation = inputs()
        task = message['tasks'][0]
        task['params']['attack_actions'] = [dict(
            id='ONE', attacker='assigned', target='RED-01',
            weapon='upper_missile')]
        task['params']['attack_policy'] = dict(
            enabled=True, target_ids=['RED-01'],
            weapons=['upper_missile'], max_actions=1)
        with self.assertRaises(WireError):
            parse_message(message, formation)
        task['params'].pop('attack_actions')
        task.update(task_type='T-ASL', target={'point': [30, 0]},
                    min_units=3, max_units=3)
        task['params'].update(
            payload_required=1, scout=dict(count=1, capabilities={'RCN': 1}),
            assessor=dict(count=1, capabilities={'RCN': 1}),
            target_id='ASL-1', target_type='point',
            attack_policy=dict(
                enabled=True, auto=True, target_ids=['@task'],
                weapons=['upper_missile'], max_actions=2))
        for effect in ('suppress', 'seize'):
            with self.subTest(effect=effect):
                task['params']['effect'] = effect
                parsed = parse_message(deepcopy(message), formation)
                data = to_v2_dict(parsed, deepcopy(message), formation)
                self.assertEqual(
                    parsed.tasks[0].params['attack_policy']['max_actions'], 2)
                self.assertTrue(
                    data['jobs'][0]['_behavior']['external_attack'])
                self.assertTrue(
                    data['jobs'][0]['_behavior']['attack_policy'])

    def test_legacy_action_on_original_target_checks_type_with_own_job_id(self):
        from tests.test_attack_runtime import run
        message, formation = inputs()
        task = message['tasks'][0]
        task.update(task_type='T-SEC', min_units=3, max_units=3,
                    required_capabilities={'HLD': 1},
                    target={'defense_area': [[0, 0], [100, 0], [100, 100], [0, 100]]})
        task['params'] = containment_params(intruders=[_intruder()], attack_actions=[
            dict(id='LEGACY', attacker='assigned', target='IN-1', weapon='upper_missile')])
        with self.assertRaisesRegex(ValueError, 'T1.*IN-1.*target_type'):
            run(message, formation, ticks=2)

    def test_task_alias_requires_type_before_runtime_starts(self):
        message, formation = inputs()
        task = message['tasks'][0]
        task.update(
            task_type='T-SEC',
            target={'defense_area': [[0, 0], [100, 0], [100, 100], [0, 100]]},
            min_units=3, max_units=3, required_capabilities={'HLD': 1})
        task['params'] = containment_params(intruders=[_intruder()])
        task['params']['attack_policy'] = dict(
            enabled=True, auto=True, target_ids=['@task'],
            weapons=['upper_missile'], max_actions=1)
        parsed = parse_message(message, formation)
        data = to_v2_dict(parsed, message, formation)
        with self.assertRaisesRegex(ValueError, '缺少 target_type'):
            simulate(
                data, motion='teleport', behavior=False, max_ticks=2,
                planner=InteropPlanner(parsed, data=data))


class TargetIdentityTests(unittest.TestCase):
    def test_original_target_is_registered_once_with_single_writer(self):
        raw = dict(tasks=[dict(
            task_id='T1', task_type='T-SEC', params=dict(intruders=[
                dict(target_id='IN-1', target_type='UGV', team='red',
                     start=[10, 0], goal=[20, 0])]))])
        jobs = [dict(job_id='T1', type='blockade', _behavior={})]
        controlled = [dict(id='A', kind='UGV', category='platform',
                           team='blue', position=[0, 0, 0],
                           inventory={'upper_missile': 5})]
        entities, metadata = build_scene_entities(
            controlled, [], jobs, raw, defaults())
        sim = AttackSimulation(entities)
        registry = TargetRegistry(sim, metadata, {'A'})
        self.assertEqual(sum(e['id'] == 'IN-1' for e in entities), 1)
        registry.publish([dict(
            id='IN-1', position=[12, 0, 0], present=True,
            writer='task:T1:intruder:IN-1')], 1)
        self.assertEqual(sim.entities['IN-1']['position'], [12, 0, 0])
        with self.assertRaisesRegex(ValueError, '多个位置写入方'):
            registry.publish([
                dict(id='IN-1', position=[12, 0, 0], present=True,
                     writer='task:T1:intruder:IN-1'),
                dict(id='IN-1', position=[12.1, 0, 0], present=True,
                     writer='task:T2:intruder:IN-1'),
            ], 2)
        sim.entities['IN-1']['state'] = 'destroyed'
        registry.publish([dict(
            id='IN-1', position=[99, 99, 0], present=True,
            writer='task:T1:intruder:IN-1')], 3)
        self.assertEqual(sim.entities['IN-1']['position'], [12, 0, 0])
        self.assertEqual(normalize_target_type('建筑'), 'building')

    def test_shared_relay_target_has_explicit_single_writer_handoff(self):
        from mock_fleet import RelayTarget
        raw = dict(tasks=[
            dict(task_id='RCN', task_type='T-RCN', params=dict(
                tracking_target=dict(
                    target_id='SHARED', target_type='UGV',
                    start=[0, 0], goal=[20, 0]),
                relay_target=dict(
                    target_id='SHARED', target_type='UGV',
                    start=[0, 0], goal=[20, 0], speed_mps=2))),
            dict(task_id='SEC', task_type='T-SEC', params=dict(
                intruders=[dict(
                    target_id='SHARED', target_type='UGV',
                    start=[0, 0], goal=[20, 0])]))])
        jobs = [
            dict(job_id='RCN', pos=[0, 0], _task_type='T-RCN',
                 _behavior={}),
            dict(job_id='SEC', pos=[0, 0], _task_type='T-SEC',
                 _behavior={}),
        ]
        entities, metadata = build_scene_entities(
            [dict(id='A', kind='UGV', category='platform', team='blue',
                  position=[0, 0, 0], inventory={})],
            [], jobs, raw, defaults())
        self.assertEqual(sum(item['id'] == 'SHARED' for item in entities), 1)
        sim = AttackSimulation(entities)
        registry = TargetRegistry(sim, metadata, {'A'})
        relay = RelayTarget(dict(
            target_id='SHARED', start=[0, 0], goal=[20, 0],
            speed_mps=2, source_job_id='RCN'))
        relay.started_at = 0
        nav = NavMap((-200, -200, 200, 200), [])
        patrol = PatrolBehavior(
            dict(job_id='RCN', pos=[0, 0], _relay_target=relay,
                 _relay_origin_s=0),
            nav, ['A'], dict(
                waypoints=[[-20, -20], [20, -20], [20, 20], [-20, 20]],
                cycles=1, radius=20,
                sensor_radius_m={'ground': 80, 'air': 80},
                observation_target=dict(
                    target_id='SHARED', target_type='UGV',
                    start=[0, 0], goal=[20, 0], speed_mps=2)))
        patrol.set_platform_caps({'A': dict(kind='UGV')})
        patrol.patrol_started_at = 0
        patrol.t = 3
        patrol._observe_target({'A': (-20, -20, 0)})
        registry.publish(patrol.attack_target_states(), 3)
        self.assertEqual(registry.record('SHARED')['owner'], 'relay:RCN')

        containment = ContainmentBehavior(
            dict(job_id='SEC', pos=[0, 0], _relay_target=relay,
                 _relay_origin_s=0),
            ContainmentNav(), ['A'],
            containment_params(intruders=[_intruder(
                target_id='SHARED', target_type='UGV',
                start=[0, 0], goal=[20, 0])]))
        containment.control_established_at = 0
        target = containment.targets[0]
        containment._update_target(
            target, {'A': (0, 0, 0)}, 4, 1, 10)
        registry.publish(containment.attack_target_states(), 4)
        record = registry.record('SHARED')
        self.assertEqual(record['owner'], 'task:SEC:intruder:SHARED')
        self.assertEqual(record['handoffs'][-1]['previous'], 'relay:RCN')
        self.assertIn('task:SEC:intruder', record['sources'])
        frozen = list(sim.entities['SHARED']['position'])
        sim.entities['SHARED']['state'] = 'destroyed'
        containment.mark_attack_target_destroyed('SHARED')
        registry.publish([dict(
            id='SHARED', position=[80, 0, 0], present=True,
            writer='task:SEC:intruder:SHARED')], 5)
        self.assertEqual(sim.entities['SHARED']['position'], frozen)

    def test_recon_destruction_fails_required_tracking_not_fakes_completion(self):
        params = dict(
            area=[[-120, -120], [120, -120], [120, 120], [-120, 120]],
            search_starts={'a': [-60, -100], 'b': [60, -100]},
            search_strategy='parallel_sweep', cell=8, search_limit_s=240,
            sensor_radius_m=35, coverage_target=.95,
            air_altitude={'a': 60, 'b': 80}, air_search_speed_mps=12,
            tracking_target=dict(
                target_id='X', target_type='UGV', start=[0, 0],
                goal=[145, 0], speed_mps=3, move_after_s=2,
                track_outside_s=2, stop_hold_s=3, until_stopped=True,
                move_after_contact=True))
        behavior = AreaReconBehavior(
            dict(job_id='RCN', pos=[0, 0]),
            NavMap((-400, -400, 400, 400), []), ['a', 'b'], params)
        caps = {pid: dict(kind='QUAV', can_climb=True, start_z=z)
                for pid, z in [('a', 60), ('b', 80)]}
        behavior.set_platform_caps(caps)
        behavior.search_arrivals = {'a': 0, 'b': 0}
        behavior.explored = set(behavior.cells)
        behavior.unknown = set()
        behavior.coverage_reached = True
        behavior.detected_at = 0
        behavior.track_pid = 'a'
        behavior.target_sample = dict(
            target_id='X', pos=[10, 0], status='tracking')
        behavior.t = 20
        behavior.mark_attack_target_destroyed('X')
        out = behavior.step(
            {'a': (10, 2, 60), 'b': (20, -2, 80)}, 20, .1)
        self.assertTrue(out['done'])
        self.assertFalse(behavior.track_complete)
        self.assertEqual(behavior.target_sample['status'], 'destroyed')
        self.assertEqual(behavior.result['overall'], 'failed')
        self.assertEqual(behavior.result['termination'],
                         'tracking_target_destroyed')
        self.assertIn('recon_target_disabled',
                      [event['kind'] for event in behavior.history])

    def test_patrol_stops_observation_motion_after_destruction(self):
        nav = NavMap((-200, -200, 200, 200), [])
        loop = [[-20, -20], [20, -20], [20, 20], [-20, 20]]
        params = dict(
            waypoints=loop, cycles=2, radius=20,
            sensor_radius_m={'ground': 80, 'air': 80},
            observation_target=dict(
                target_id='OBS-1', target_type='UGV',
                start=[0, 0], goal=[60, 0], speed_mps=2))
        behavior = PatrolBehavior(
            dict(job_id='PTL', pos=[0, 0]), nav, ['a'], params)
        behavior.set_platform_caps({'a': dict(kind='UGV')})
        poses = {'a': (-20, -20, 0)}
        for t in range(6):
            out = behavior.step(poses, float(t), 1)
            point = (out['targets']['a'][0], out['targets']['a'][1], 0)
            poses['a'] = point
        self.assertTrue(behavior.target_active)
        frozen = list(behavior.target_position)
        behavior.mark_attack_target_destroyed('OBS-1')
        before_visits = sum(len(value) for value in behavior.visits.values())
        for t in range(6, 14):
            out = behavior.step(poses, float(t), 1)
            if out.get('done'):
                break
        self.assertFalse(behavior.target_active)
        self.assertEqual(behavior.target_position, frozen)
        self.assertEqual(behavior.target_sample['status'], 'destroyed')
        self.assertGreaterEqual(
            sum(len(value) for value in behavior.visits.values()),
            before_visits)

    def test_containment_destruction_does_not_count_as_intercepted(self):
        behavior = ContainmentBehavior(
            dict(job_id='SEC', pos=[50, 50]), ContainmentNav(),
            ['a', 'b', 'c'],
            containment_params(intruders=[
                _intruder(target_type='UGV')]))
        behavior.control_established_at = 0
        target = behavior.targets[0]
        target.appeared = True
        target.state = CN_STATE_WARNED
        target.pos = [50, -10]
        behavior.t = 5
        self.assertTrue(behavior.attack_target_eligible('IN-1'))
        frozen = list(target.pos)
        behavior.mark_attack_target_destroyed('IN-1')
        behavior._update_target(
            target, {pid: (0, 0, 0) for pid in behavior.pids}, 6, 1, 10)
        self.assertEqual(target.pos, frozen)
        self.assertTrue(target.attack_destroyed)
        self.assertEqual(behavior.counts['intercepted'], 0)
        self.assertEqual(behavior.counts['breach'], 0)
        self.assertIn('target_disabled',
                      [event['kind'] for event in behavior.history])

    def test_hold_enemy_destruction_keeps_original_hold_requirements(self):
        behavior = hold_behavior(
            attack_policy={},
            counter_attack=dict(authorized=True, max_range_m=200),
            enemy_events=[dict(
                t_s=1, kind='probe', direction='N',
                target_type='UGV')])
        behavior._attack_external_policy = True
        run_hold(behavior, steps=35)
        self.assertIsNotNone(behavior.control_established_at)
        self.assertTrue(behavior.attack_enemy_targets)
        target = behavior.attack_enemy_targets[0]
        self.assertFalse(target['resolved'])
        behavior.mark_attack_target_destroyed(target['id'])
        self.assertTrue(target['resolved'])
        self.assertEqual(behavior.counts['repelled'], 1)
        self.assertIsNone(behavior.control_lost_at)
        # Destruction ends the enemy activity, not the timer or control task.
        behavior._handle_enemy(
            dict(t_s=1, kind='probe', direction='S', target_type='UGV'),
            {pid: (0, 0, 0) for pid in behavior.pids}, 40)
        self.assertIsNone(behavior.control_released_at)


class RandomIngressAttackTests(unittest.TestCase):
    def test_patrol_random_ingress_is_detected_then_attacked_as_a_task_target(self):
        message, formation = inputs(probability=1)
        task = message['tasks'][0]
        task.update(
            task_type='T-PTL',
            target={'patrol_area': [
                [-50, -50], [50, -50], [50, 50], [-50, 50]]},
            min_units=1, max_units=1, required_capabilities={})
        task['window']['end_s'] = 500
        formation['formation']['units'] = [dict(
            _ugv(1), unit_id='U1', position={'x': -45, 'y': -45})]
        formation['meta'].update(
            enforce_platform_profiles=False,
            scene_bounds=[-150, -150, 150, 150],
            grid_bounds_m=[-150, -150, 150, 150])
        formation['meta']['attack_simulation']['entities'] = []
        task['params'] = dict(
            duration_s=120, cycles=1, follow_boundary=False,
            random_external_events=dict(
                enabled=True, seed=777, count=1, start_delay_s=2,
                interval_s=10, speed_mps=4, standoff_m=35,
                penetration_m=40, track_duration_s=20,
                target_type='UGV', authorized=False,
                compliance=False, kind='probe'),
            attack_policy=dict(
                enabled=True, auto=True, target_ids=['@task'],
                weapons=['upper_missile'], max_actions=1,
                deadline_s=180, stop_when_task_effect_achieved=False))
        for mode in ('normal', 'failure'):
            with self.subTest(mode=mode):
                report, audit = real_run(
                    deepcopy(message), deepcopy(formation),
                    max_ticks=900, mode=mode)
                self.assertTrue(report['all_succeeded'])
                if mode == 'failure':
                    self.assertEqual(report['jobs'][0]['attempts'], 2)
                entered = kinds(audit, 'external_event_entered_scene')
                detected = kinds(audit, 'external_event_detected')
                fired = kinds(audit, 'attack_fired')
                resolved = kinds(audit, 'attack_resolved')
                self.assertEqual(len(entered), 1)
                self.assertTrue(detected and fired and resolved)
                target_id = entered[0]['target_id']
                self.assertEqual(detected[0]['target_id'], target_id)
                self.assertEqual(fired[0]['target'], target_id)
                self.assertTrue(resolved[0]['hit'])
                entity = next(
                    row for row in report['attacks']['entities']
                    if row['id'] == target_id)
                self.assertEqual(entity['state'], 'normal')
                self.assertEqual(entity['durability'], 100.0)


class TaskPolicyRuntimeTests(unittest.TestCase):
    def test_enabled_policy_creates_runtime_without_special_attack_sample(self):
        message, formation = inputs()
        formation['meta'].pop('attack_simulation', None)
        message['tasks'][0]['params']['attack_policy'] = dict(
            enabled=True, auto=True, target_ids=['@task'],
            weapons=['upper_missile'], max_actions=1)
        parsed = parse_message(message, formation)
        data = to_v2_dict(parsed, message, formation)
        report, _ = simulate(
            data, motion='teleport', behavior=False, max_ticks=300,
            planner=InteropPlanner(parsed, data=data))
        self.assertIn('attacks', report)
        self.assertEqual(
            report['attacks']['task_policies']['T1']['max_actions'], 1)
        self.assertTrue(report['attacks']['policy_runs']['T1']['stopped'])

    def test_attack_policy_does_not_replace_task_navigation_visibility(self):
        message, formation = inputs()
        formation['meta'].pop('attack_simulation', None)
        message['tasks'][0]['params']['attack_policy'] = dict(
            enabled=True, auto=True, target_ids=['@task'],
            weapons=['upper_missile'], max_actions=1)
        parsed = parse_message(message, formation)
        data = to_v2_dict(parsed, message, formation)
        nav = nav_from_scenario(parsed)
        original = getattr(nav, 'visibility_index', None)
        observed = []

        def capture(core, fleet, now):
            if now == 0:
                observed.append((
                    getattr(nav, 'visibility_index', None),
                    fleet.attack_runtime.sim.visibility_index))

        simulate(
            data, motion='teleport', behavior=False, max_ticks=2,
            planner=InteropPlanner(parsed, data=data), nav=nav,
            before_tick=capture)
        self.assertEqual(len(observed), 1)
        self.assertIs(observed[0][0], original)
        self.assertIsNot(observed[0][1], original)

    def test_out_of_range_policy_never_fires_or_consumes_ammo(self):
        message, formation = inputs()
        task = message['tasks'][0]
        task['params']['attack_policy'] = dict(
            enabled=True, auto=True, target_ids=['RED-01'],
            weapons=['upper_missile'], max_actions=2)
        formation['meta']['attack_simulation']['entities'][0][
            'position'] = [5000, 0, 0]
        parsed = parse_message(message, formation)
        data = to_v2_dict(parsed, message, formation)
        report, audit = simulate(
            data, motion='teleport', behavior=False, max_ticks=300,
            planner=InteropPlanner(parsed, data=data))
        self.assertEqual(kinds(audit, 'attack_fired'), [])
        self.assertTrue(report['all_succeeded'])
        self.assertEqual(report['attacks']['policy_runs']['T1']['actions'], 0)
        self.assertTrue(report['attacks']['policy_runs']['T1']['stopped'])
        self.assertEqual(
            sum(row['inventory']['upper_missile']
                for row in report['attacks']['entities']
                if row['id'] in report['attacks']['managed']), 20)

    def test_policy_misses_are_individually_numbered_and_bounded(self):
        message, formation = inputs(0)
        task = message['tasks'][0]
        task['params']['attack_policy'] = dict(
            enabled=True, auto=True, target_ids=['RED-01'],
            weapons=['upper_missile'], max_actions=2)
        parsed = parse_message(message, formation)
        data = to_v2_dict(parsed, message, formation)
        report, audit = simulate(
            data, motion='teleport', behavior=False, max_ticks=300,
            planner=InteropPlanner(parsed, data=data))
        fired = kinds(audit, 'attack_fired')
        self.assertEqual(len(fired), 2)
        self.assertEqual(len({item['action_id'] for item in fired}), 2)
        self.assertTrue(all(item['action_id'].startswith('policy|')
                            for item in fired))
        resolved = kinds(audit, 'attack_resolved')
        self.assertEqual(len(resolved), 2)
        self.assertTrue(all(not item['hit'] for item in resolved))
        run = report['attacks']['policy_runs']['T1']
        self.assertEqual((run['actions'], run['hits'], run['misses']),
                         (2, 0, 2))
        self.assertEqual(run['stop_reason'], 'max_actions_reached')
        self.assertTrue(report['all_succeeded'])

    def test_explicit_policy_member_order_controls_the_attacker(self):
        for member_order, expected in ((['U2', 'U1'], 'rover_02'),
                                       (['U1', 'U2'], 'rover_01')):
            with self.subTest(member_order=member_order):
                message, formation = inputs(1)
                task = message['tasks'][0]
                task['params']['attack_policy'] = dict(
                    enabled=True, auto=True, target_ids=['RED-01'],
                    weapons=['upper_missile'], members=member_order,
                    max_actions=1)
                parsed = parse_message(message, formation)
                data = to_v2_dict(parsed, message, formation)
                _, audit = simulate(
                    data, motion='teleport', behavior=False, max_ticks=20,
                    planner=InteropPlanner(parsed, data=data))
                fired = kinds(audit, 'attack_fired')
                self.assertEqual(len(fired), 1)
                self.assertEqual(fired[0]['attacker'], expected)

    def test_policy_deadline_is_measured_from_task_policy_start(self):
        message, formation = inputs(0)
        task = message['tasks'][0]
        task['params']['attack_policy'] = dict(
            enabled=True, auto=True, target_ids=['RED-01'],
            weapons=['upper_missile'], max_actions=10,
            delay_s=10, deadline_s=15)
        parsed = parse_message(message, formation)
        data = to_v2_dict(parsed, message, formation)
        report, audit = simulate(
            data, motion='teleport', behavior=False, max_ticks=300,
            planner=InteropPlanner(parsed, data=data))
        fired = kinds(audit, 'attack_fired')
        stopped = kinds(audit, 'attack_policy_stopped')
        self.assertTrue(fired)
        run = report['attacks']['policy_runs']['T1']
        deadline = run['started_at'] + 15
        self.assertTrue(all(item['time'] <= deadline for item in fired))
        self.assertEqual(stopped[0]['reason'], 'deadline_reached')
        self.assertLessEqual(stopped[0]['time'], deadline + 1.0)
        self.assertEqual(run['stop_reason'], 'deadline_reached')

    def test_policy_destruction_stop_can_continue_to_other_targets(self):
        from tests.test_attack_runtime import inputs as attack_inputs
        for stop in (True, False):
            with self.subTest(stop_on_target_destroyed=stop):
                message, formation = attack_inputs(1)
                task = message['tasks'][0]
                task['params']['attack_policy'] = dict(
                    enabled=True, auto=True,
                    target_ids=['S1', 'S2'],
                    weapons=['upper_missile'], max_actions=2,
                    stop_on_target_destroyed=stop)
                formation['meta']['attack_simulation']['entities'] = [
                    dict(id='S1', kind='UGV', category='platform',
                         team='red', position=[5, 0, 0], inventory={},
                         durability=100),
                    dict(id='S2', kind='UGV', category='platform',
                         team='red', position=[6, 0, 0], inventory={},
                         durability=100),
                ]
                parsed = parse_message(message, formation)
                data = to_v2_dict(parsed, message, formation)
                report, audit = simulate(
                    data, motion='teleport', behavior=False, max_ticks=300,
                    planner=InteropPlanner(parsed, data=data))
                fired = kinds(audit, 'attack_fired')
                self.assertEqual(len(fired), 1 if stop else 2)
                entity = {row['id']: row
                          for row in report['attacks']['entities']}
                self.assertEqual(entity['S1']['state'], 'destroyed')
                self.assertEqual(
                    entity['S2']['state'],
                    'normal' if stop else 'destroyed')
                run = report['attacks']['policy_runs']['T1']
                self.assertEqual(
                    run['stop_reason'],
                    'target_destroyed' if stop else 'max_actions_reached')

    def test_default_policy_retries_misses_until_real_ammo_is_exhausted(self):
        message, formation = inputs(0)
        task = message['tasks'][0]
        task['window']['end_s'] = 500
        task['params']['duration_s'] = 300
        task['params']['attack_policy'] = dict(
            enabled=True, auto=True, target_ids=['RED-01'],
            weapons=['upper_missile'], max_actions=0,
            stop_on_target_destroyed=False)
        parsed = parse_message(message, formation)
        data = to_v2_dict(parsed, message, formation)
        report, audit = simulate(
            data, motion='teleport', behavior=False, max_ticks=500,
            planner=InteropPlanner(parsed, data=data))
        fired = kinds(audit, 'attack_fired')
        self.assertGreater(len(fired), 4)
        self.assertEqual(len(fired), len({row['action_id'] for row in fired}))
        self.assertTrue(all(row['consumed'] == 1 for row in fired))
        run = report['attacks']['policy_runs']['T1']
        self.assertEqual(run['actions'], len(fired))
        self.assertEqual(run['ammo_used'], len(fired))
        self.assertEqual(run['stop_reason'], 'ammo_unavailable')
        self.assertNotEqual(run['stop_reason'], 'max_actions_reached')

    def test_ammo_budget_uses_actual_consumed_rounds_not_button_count(self):
        message, formation = inputs(0)
        task = message['tasks'][0]
        task['window']['end_s'] = 500
        task['params']['duration_s'] = 300
        task['params']['attack_policy'] = dict(
            enabled=True, auto=True, target_ids=['RED-01'],
            weapons=['machine_gun'], max_actions=0, ammo_budget=15)
        parsed = parse_message(message, formation)
        data = to_v2_dict(parsed, message, formation)
        report, audit = simulate(
            data, motion='teleport', behavior=False, max_ticks=500,
            planner=InteropPlanner(parsed, data=data))
        fired = kinds(audit, 'attack_fired')
        self.assertEqual(len(fired), 1)
        self.assertEqual(fired[0]['consumed'], 10)
        run = report['attacks']['policy_runs']['T1']
        self.assertEqual((run['actions'], run['ammo_used']), (1, 10))
        self.assertEqual(run['stop_reason'], 'ammo_budget_reached')

    def test_damage_per_hit_and_remaining_durability_threshold(self):
        message, formation = inputs(1)
        task = message['tasks'][0]
        task['window']['end_s'] = 500
        task['params'].update(
            duration_s=300,
            attack_policy=dict(
                enabled=True, auto=True, target_ids=['DUR-1'],
                weapons=['upper_missile'], max_actions=10,
                damage_per_hit=60, damage_threshold=100,
                stop_on_target_destroyed=False))
        formation['meta']['attack_simulation']['entities'] = [dict(
            id='DUR-1', category='platform', kind='UGV', team='red',
            position=[5, 0, 0], inventory={},
            durability=250, damage_per_hit=10)]
        parsed = parse_message(message, formation)
        data = to_v2_dict(parsed, message, formation)
        report, audit = simulate(
            data, motion='teleport', behavior=False, max_ticks=500,
            planner=InteropPlanner(parsed, data=data))
        damaged = kinds(audit, 'entity_damaged')
        self.assertEqual([row['durability'] for row in damaged],
                         [190.0, 130.0, 70.0])
        self.assertTrue(all(row['damage'] == 60.0 for row in damaged))
        self.assertEqual(len(kinds(audit, 'attack_fired')), 3)
        target = next(
            row for row in report['attacks']['entities']
            if row['id'] == 'DUR-1')
        self.assertEqual((target['durability'], target['state']),
                         (70.0, 'normal'))
        run = report['attacks']['policy_runs']['T1']
        self.assertEqual(run['stop_reason'], 'targets_completed')
        self.assertEqual(run['completed_targets'], ['DUR-1'])

    def test_automatic_selection_priority_and_engagement_orders(self):
        config = defaults()
        config['platforms']['UGV']['weapons'] = {
            'balanced': dict(cost=2, initial_count=20, probability=0.80),
            'precise': dict(cost=10, initial_count=20, probability=0.90),
            'cheap': dict(cost=1, initial_count=20, probability=0.20),
        }
        sim = AttackSimulation([
            dict(id='A', category='platform', kind='UGV', team='blue',
                 position=[0, 0, 0],
                 inventory={'balanced': 20, 'precise': 20, 'cheap': 20}),
            dict(id='NEAR', category='platform', kind='UGV', team='red',
                 position=[4, 0, 0], durability=80, inventory={}),
            dict(id='FAR', category='platform', kind='UGV', team='red',
                 position=[30, 0, 0], durability=20, inventory={}),
        ], config=config)
        runtime = object.__new__(RuntimeAttacks)
        runtime.sim = sim

        expected = {'efficient': 'balanced',
                    'reliable': 'precise',
                    'economical': 'cheap'}
        for selection, weapon in expected.items():
            with self.subTest(weapon_selection=selection):
                self.assertEqual(
                    runtime._policy_weapons(
                        {'weapon_selection': selection}, ['A'])[0],
                    weapon)

        self.assertEqual(
            runtime._policy_prioritize_targets(
                ['FAR', 'NEAR'], ['A'], {'target_priority': 'closest'}),
            ['NEAR', 'FAR'])
        self.assertEqual(
            runtime._policy_prioritize_targets(
                ['NEAR', 'FAR'], ['A'], {'target_priority': 'weakest'}),
            ['FAR', 'NEAR'])

        targets, weapons, members = ['T1', 'T2'], ['W1', 'W2'], ['A1', 'A2']
        self.assertEqual(
            list(runtime._policy_combinations(
                targets, weapons, members, 'target_first'))[:3],
            [('A1', 'T1', 'W1'), ('A2', 'T1', 'W1'),
             ('A1', 'T1', 'W2')])
        self.assertEqual(
            list(runtime._policy_combinations(
                targets, weapons, members, 'weapon_first'))[:3],
            [('A1', 'T1', 'W1'), ('A2', 'T1', 'W1'),
             ('A1', 'T2', 'W1')])
        self.assertEqual(
            list(runtime._policy_combinations(
                targets, weapons, members, 'member_first'))[:3],
            [('A1', 'T1', 'W1'), ('A1', 'T1', 'W2'),
             ('A1', 'T2', 'W1')])

    def test_patrol_policy_and_disabled_control_keep_cycle_requirement(self):
        results = {}
        for armed in (True, False):
            with self.subTest(armed=armed):
                message, formation = inputs()
                task = message['tasks'][0]
                task.update(
                    task_type='T-PTL',
                    target={'patrol_area': [
                        [-40, -40], [40, -40], [40, 40], [-40, 40]]},
                    min_units=1, max_units=1,
                    required_capabilities={})
                task['window']['end_s'] = 500
                params = dict(
                    duration_s=200, cycles=1, follow_boundary=False,
                    observation_target=dict(
                        target_id='OBS-1', target_type='UGV',
                        start=[0, 0], goal=[15, 0], speed_mps=1))
                if armed:
                    params['attack_policy'] = dict(
                        enabled=True, auto=True, target_ids=['@task'],
                        weapons=['upper_missile'], max_actions=1)
                task['params'] = params
                from tests.test_subtask_reassignment import _ugv
                formation['formation']['units'] = [dict(
                    _ugv(1), unit_id='ONE',
                    position={'x': -40, 'y': -40})]
                formation['meta'].update(
                    enforce_platform_profiles=False,
                    scene_bounds=[-200, -200, 200, 200],
                    grid_bounds_m=[-200, -200, 200, 200])
                report, audit = real_run(message, formation, max_ticks=600)
                self.assertTrue(report['all_succeeded'])
                self.assertTrue(kinds(audit, 'cycle_completed'))
                fired = kinds(audit, 'attack_fired')
                self.assertEqual(len(fired), 1 if armed else 0)
                results[armed] = report['jobs'][0]['status']
        self.assertEqual(results, {True: 'succeeded', False: 'succeeded'})

    def test_containment_policy_and_disabled_control_keep_authorization(self):
        for armed in (True, False):
            with self.subTest(armed=armed):
                message, formation = inputs()
                task = message['tasks'][0]
                task.update(
                    task_type='T-SEC',
                    target={'defense_area': [
                        [0, 0], [100, 0], [100, 100], [0, 100]]},
                    min_units=3, max_units=3,
                    required_capabilities={'HLD': 1})
                task['window']['end_s'] = 300
                params = containment_params(intruders=[_intruder(
                    target_type='UGV', start=[50, -10], goal=[50, 50],
                    t_start_s=0, authorized=False, compliance=False)])
                params['duration_s'] = 80
                if armed:
                    params['attack_policy'] = dict(
                        enabled=True, auto=True, target_ids=['@task'],
                        weapons=['upper_missile'], max_actions=1)
                task['params'] = params
                from tests.test_subtask_reassignment import _ugv
                formation['formation']['units'] = [
                    dict(_ugv(index), unit_id='U%d' % (50 + index),
                         position={'x': point[0], 'y': point[1]})
                    for index, point in enumerate(
                        [(0, 50), (50, 0), (50, 90)], 1)]
                formation['meta'].update(
                    enforce_platform_profiles=False,
                    scene_bounds=[-100, -100, 200, 200],
                    grid_bounds_m=[-100, -100, 200, 200])
                report, audit = real_run(message, formation, max_ticks=500)
                self.assertTrue(report['all_succeeded'])
                fired = kinds(audit, 'attack_fired')
                self.assertEqual(len(fired), 1 if armed else 0)
                self.assertTrue(kinds(audit, 'control_established'))

    def test_hold_policy_and_disabled_control_keep_duration_and_control(self):
        for armed in (True, False):
            with self.subTest(armed=armed):
                message, formation = inputs()
                task = message['tasks'][0]
                task.update(
                    task_type='T-HLD', target={'key_point': [0, 0]},
                    min_units=3, max_units=3,
                    required_capabilities={'HLD': 1})
                task['window']['end_s'] = 400
                params = dict(
                    hold_duration_s=80,
                    positions=[
                        dict(id='P1', point=[-20, 0], facing_deg=270,
                             min_units=1),
                        dict(id='P2', point=[20, 0], facing_deg=90,
                             min_units=1)],
                    roles={'post': 2, 'reserve': 1, 'air': 0},
                    min_on_post=2, hold_criteria='quantity',
                    threat_directions=[dict(
                        id='N', bearing_deg=0, width_deg=60)],
                    sensor_radius_m=50, observation_ring_m=24,
                    observation_gap_max_s=8,
                    min_key_point_coverage=.5,
                    relief=dict(interval_s=0, handover_tol_m=3,
                                swap_requires_arrival=False,
                                relief_cycles=0),
                    reinforce=dict(trigger='position_lost',
                                   enemy_ratio=1.5, arrive_within_s=60),
                    counter_attack=dict(
                        authorized=True, max_range_m=70,
                        allowed_in_position=True),
                    enemy_events=[dict(
                        t_s=8, kind='probe', direction='N',
                        target_type='UGV')],
                    assembly_point=[0, -60])
                if armed:
                    params['attack_policy'] = dict(
                        enabled=True, auto=True, target_ids=['@task'],
                        weapons=['upper_missile'], max_actions=1)
                task['params'] = params
                from tests.test_subtask_reassignment import _ugv
                formation['formation']['units'] = [
                    dict(_ugv(index), unit_id='U%d' % index,
                         position={'x': point[0], 'y': point[1]},
                         speed_mps=5)
                    for index, point in enumerate(
                        [(-20, 0), (20, 0), (0, -10)], 1)]
                formation['meta'].update(
                    enforce_platform_profiles=False,
                    scene_bounds=[-100, -100, 100, 100],
                    grid_bounds_m=[-100, -100, 100, 100])
                report, audit = real_run(message, formation, max_ticks=600)
                self.assertTrue(report['all_succeeded'])
                control = kinds(audit, 'control_established')
                complete = kinds(audit, 'behavior_complete')
                self.assertTrue(control and complete)
                self.assertGreaterEqual(complete[0]['t'] - control[0]['t'],
                                        79.0)
                fired = kinds(audit, 'attack_fired')
                self.assertEqual(len(fired), 1 if armed else 0)

    def test_recon_destruction_fails_every_retry_without_revival(self):
        for armed in (True, False):
            with self.subTest(armed=armed):
                message, formation = inputs()
                task = message['tasks'][0]
                task.update(
                    task_type='T-RCN',
                    target={'area': [
                        [-30, -30], [30, -30], [30, 30], [-30, 30]]},
                    min_units=2, max_units=2,
                    required_capabilities={'RCN': 1})
                task['window']['end_s'] = 400
                params = dict(
                    duration_s=120, search_limit_s=100, cell=6,
                    coverage_target=.5,
                    sensor_radius_m={'ground': 35, 'air': 35},
                    tracking_target=dict(
                        target_id='RCN-T', target_type='UGV',
                        start=[10, 0], goal=[120, 0], speed_mps=2,
                        move_after_s=0, track_outside_s=3,
                        move_after_contact=False),
                    search_points=[[-5, 0], [5, 0]],
                    wait_for_all_arrivals=True,
                    air_search_speed_mps=12)
                if armed:
                    formation['meta']['attack_simulation']['config'][
                        'platform_durability'] = 100
                    params['attack_policy'] = dict(
                        enabled=True, auto=True, target_ids=['@task'],
                        weapons=['upper_missile'], max_actions=1)
                task['params'] = params
                from tests.test_subtask_reassignment import _ugv
                formation['formation']['units'] = [
                    dict(_ugv(1), unit_id='U1',
                         position={'x': -5, 'y': 0}, speed_mps=5),
                    dict(_ugv(41), unit_id='U41',
                         platform_class='QUAV', altitude_m=40,
                         position={'x': 5, 'y': 0}, speed_mps=12)]
                formation['meta'].update(
                    enforce_platform_profiles=False,
                    scene_bounds=[-100, -100, 200, 200],
                    grid_bounds_m=[-100, -100, 200, 200])
                report, audit = real_run(message, formation, max_ticks=500)
                fired = kinds(audit, 'attack_fired')
                self.assertEqual(len(fired), 1 if armed else 0)
                if armed:
                    self.assertFalse(report['all_succeeded'])
                    self.assertEqual(report['jobs'][0]['attempts'], 2)
                    reports = kinds(audit, 'report_sent')
                    self.assertTrue(reports)
                    self.assertTrue(all(
                        item['termination'] == 'tracking_target_destroyed'
                        for item in reports))
                else:
                    self.assertTrue(report['all_succeeded'])

    def test_policy_executes_on_tank_ugv_and_fixed_wing(self):
        from tests.test_subtask_reassignment import _ugv
        from interop.platform_profiles import motion_spec_for
        for kind, number, weapon, remaining in [
                ('TANK', 21, 'missile', 9),
                ('UGV', 1, 'upper_missile', 4),
                ('PLANE', 31, 'tracking_right', 1)]:
            with self.subTest(kind=kind):
                message, formation = inputs(1)
                task = message['tasks'][0]
                task.update(
                    min_units=1, max_units=1,
                    target={'target_list': [[100, 0]]})
                task['window']['end_s'] = 500
                task['params'] = dict(
                    duration_s=40,
                    altitude_m=60 if kind == 'PLANE' else 0,
                    attack_policy=dict(
                        enabled=True, auto=True, manual=False,
                        target_ids=['RED-01'], weapons=[weapon],
                        max_actions=1))
                unit = dict(
                    _ugv(number), platform_class=kind, unit_id='ONE',
                    altitude_m=60 if kind == 'PLANE' else 0,
                    speed_mps=motion_spec_for(kind)['planning_speed_mps'])
                formation['formation']['units'] = [unit]
                formation['meta'].update(
                    enforce_platform_profiles=True,
                    scene_bounds=[-1000, -1000, 1000, 1000],
                    grid_bounds_m=[-1000, -1000, 1000, 1000])
                formation['meta']['attack_simulation']['entities'][0][
                    'position'] = [85, 0, 0]
                # The task target point is extended in the v2 conversion.
                task['params']['attack_policy']['target_ids'] = ['RED-01']
                parsed = parse_message(message, formation)
                data = to_v2_dict(parsed, message, formation)
                report, audit = simulate(
                    data, motion='real', behavior=False,
                    max_ticks=260,
                    planner=InteropPlanner(parsed, data=data),
                    nav=nav_from_scenario(parsed))
                fired = kinds(audit, 'attack_fired')
                self.assertEqual(len(fired), 1)
                self.assertEqual(fired[0]['weapon'], weapon)
                self.assertEqual(fired[0]['remaining'], remaining)
                self.assertTrue(report['all_succeeded'])

    def test_assault_building_uses_finite_policy_and_shared_inventory(self):
        message, formation = inputs(1)
        task = message['tasks'][0]
        task.update(
            task_id='ASL', task_type='T-ASL',
            target={'point': [30, 0]}, min_units=3, max_units=3,
            required_capabilities={})
        task['window']['end_s'] = 900
        task['params'] = dict(
            duration_s=120, payload_required=1,
            scout=dict(count=1, capabilities={'RCN': 1}),
            assessor=dict(count=1, capabilities={'RCN': 1}),
            staging_center=[-30, 0], staging_radius=15,
            objective_radius=14, arrive_tol=4,
            attack_window=[80, 800], timeout_s=800,
            execute_deadline=500, confirmation_deadline=100,
            required_level=3, target_id='DEPOT-1',
            target_type='building', target_durability=75,
            target_damage_per_hit=25,
            attack_policy=dict(
                enabled=True, auto=True, manual=False,
                target_ids=['@task'], weapons=['upper_missile'],
                max_actions=3, damage_threshold=25,
                stop_on_target_destroyed=True))
        for index, unit in enumerate(formation['formation']['units']):
            unit['position'] = dict(x=-50, y=index * 15)
        formation['formation']['units'] = formation['formation']['units'][:3]
        formation['meta'].update(
            enforce_platform_profiles=True,
            scene_bounds=[-200, -200, 200, 200],
            grid_bounds_m=[-200, -200, 200, 200])
        parsed = parse_message(message, formation)
        data = to_v2_dict(parsed, message, formation)
        report, audit = simulate(
            data, motion='real', behavior=True, max_ticks=700,
            planner=InteropPlanner(parsed, data=data),
            nav=nav_from_scenario(parsed))
        fired = kinds(audit, 'attack_fired')
        self.assertEqual(len(fired), 2)
        self.assertEqual(len({item['action_id'] for item in fired}), 2)
        self.assertTrue(all(item['action_id'].startswith('policy|')
                            for item in fired))
        self.assertFalse(kinds(audit, 'salvo_fired'))
        target = next(entity for entity in report['attacks']['entities']
                      if entity['id'] == 'DEPOT-1')
        self.assertEqual(target['durability'], 25)
        self.assertEqual(target['state'], 'normal')
        self.assertEqual(report['attacks']['policy_runs']['ASL']['actions'], 2)
        self.assertIn('DEPOT-1', report['attacks']['targets'])
        self.assertIn('action_ids',
                      report['attacks']['policy_runs']['ASL'])
        self.assertTrue(report['all_succeeded'])
        stocks = {
            pid: row['upper_missile']
            for pid, row in
            ((p['pid'], p['ammo_inventory']) for p in report['platforms'])
        }
        self.assertEqual(sum(stocks.values()), 13)

    def test_assault_policy_exhaustion_fails_when_threshold_is_not_met(self):
        message, formation = inputs(1)
        task = message['tasks'][0]
        task.update(
            task_id='ASL', task_type='T-ASL',
            target={'point': [30, 0]}, min_units=3, max_units=3,
            required_capabilities={})
        task['window']['end_s'] = 900
        task['params'] = dict(
            duration_s=120, payload_required=1,
            scout=dict(count=1, capabilities={'RCN': 1}),
            assessor=dict(count=1, capabilities={'RCN': 1}),
            staging_center=[-30, 0], staging_radius=15,
            objective_radius=14, arrive_tol=4,
            attack_window=[80, 800], timeout_s=800,
            execute_deadline=500, confirmation_deadline=100,
            required_level=3, target_id='DEPOT-1',
            target_type='building', target_durability=75,
            target_damage_per_hit=25,
            attack_policy=dict(
                enabled=True, auto=True, target_ids=['@task'],
                weapons=['upper_missile'], max_actions=1,
                damage_threshold=25))
        for index, unit in enumerate(formation['formation']['units']):
            unit['position'] = dict(x=-50, y=index * 15)
        formation['formation']['units'] = formation['formation']['units'][:3]
        formation['meta'].update(
            enforce_platform_profiles=True,
            scene_bounds=[-200, -200, 200, 200],
            grid_bounds_m=[-200, -200, 200, 200])
        report, audit = real_run(message, formation, max_ticks=700)
        self.assertFalse(report['all_succeeded'])
        fired = kinds(audit, 'attack_fired')
        self.assertEqual(len(fired), 1)
        self.assertEqual(kinds(audit, 'salvo_fired'), [])
        target = next(entity for entity in report['attacks']['entities']
                      if entity['id'] == 'DEPOT-1')
        self.assertEqual(target['durability'], 50)
        self.assertIn('attack_policy_exhausted', [
            event.get('reason') for event in kinds(audit, 'terminate')])

    def _assault_effect_inputs(self, effect, *, probability=1,
                               max_actions=10, **extra):
        message, formation = inputs(probability)
        task = message['tasks'][0]
        task.update(
            task_id='ASL', task_type='T-ASL',
            target={'point': [30, 0]}, min_units=4, max_units=4,
            required_capabilities={})
        task['window']['end_s'] = 900
        params = dict(
            duration_s=120, payload_required=1,
            scout=dict(count=1, capabilities={'RCN': 1}),
            assessor=dict(count=1, capabilities={'RCN': 1}),
            staging_center=[-30, 0], staging_radius=15,
            objective_radius=14, arrive_tol=4,
            attack_window=[80, 800], timeout_s=800,
            execute_deadline=500, confirmation_deadline=100,
            effect=effect, target_id='ASL-TARGET', target_type='point',
            attack_policy=dict(
                enabled=True, auto=True, manual=False,
                target_ids=['@task'], weapons=['upper_missile'],
                max_actions=max_actions, damage_threshold=0))
        params.update(extra)
        task['params'] = params
        for index, unit in enumerate(formation['formation']['units']):
            unit['position'] = dict(x=-50, y=index * 15)
        formation['meta'].update(
            enforce_platform_profiles=True,
            scene_bounds=[-200, -200, 200, 200],
            grid_bounds_m=[-200, -200, 200, 200])
        return message, formation

    def test_assault_suppress_policy_requires_continuous_real_hits(self):
        message, formation = self._assault_effect_inputs(
            'suppress', required_duration=8.0, recovery_gap=3.0,
            max_actions=12)
        report, audit = real_run(message, formation, max_ticks=700)
        self.assertTrue(report['all_succeeded'])
        fired = kinds(audit, 'attack_fired')
        self.assertGreaterEqual(len(fired), 9)
        self.assertLessEqual(len(fired), 12)
        self.assertEqual(len({item['action_id'] for item in fired}),
                         len(fired))
        self.assertTrue(all(item['action_id'].startswith('policy|')
                            for item in fired))
        self.assertEqual(kinds(audit, 'salvo_fired'), [])
        achieved = kinds(audit, 'effect_achieved')
        self.assertTrue(achieved)
        self.assertEqual(achieved[0]['effect_kind'], 'suppress')
        self.assertGreaterEqual(achieved[0]['suppression_s'], 8.0)
        target = next(entity for entity in report['attacks']['entities']
                      if entity['id'] == 'ASL-TARGET')
        self.assertEqual(target['state'], 'normal')
        self.assertEqual(target['category'], 'point')
        self.assertTrue(report['attacks']['policy_runs']['ASL']['stopped'])
        self.assertIn(
            report['attacks']['policy_runs']['ASL']['stop_reason'],
            ('task_effect_achieved', 'task_terminal'))

    def test_assault_suppress_policy_misses_do_not_count_as_coverage(self):
        message, formation = self._assault_effect_inputs(
            'suppress', probability=0, required_duration=2.0,
            recovery_gap=3.0, max_actions=3)
        report, audit = real_run(message, formation, max_ticks=700)
        self.assertFalse(report['all_succeeded'])
        fired = kinds(audit, 'attack_fired')
        self.assertEqual(len(fired), 3)
        resolved = kinds(audit, 'attack_resolved')
        self.assertEqual(len(resolved), 3)
        self.assertTrue(all(not item['hit'] for item in resolved))
        self.assertEqual(kinds(audit, 'effect_achieved'), [])
        self.assertIn('attack_policy_exhausted', [
            event.get('reason') for event in kinds(audit, 'terminate')])
        run = report['attacks']['policy_runs']['ASL']
        self.assertEqual((run['hits'], run['misses']), (0, 3))
        self.assertEqual(run['stop_reason'], 'max_actions_reached')

    def test_assault_suppress_policy_short_coverage_fails_explicitly(self):
        message, formation = self._assault_effect_inputs(
            'suppress', required_duration=8.0, recovery_gap=3.0,
            max_actions=2)
        report, audit = real_run(message, formation, max_ticks=700)
        self.assertFalse(report['all_succeeded'])
        fired = kinds(audit, 'attack_fired')
        self.assertEqual(len(fired), 2)
        resolved = kinds(audit, 'attack_resolved')
        self.assertEqual(len(resolved), 2)
        self.assertTrue(all(item['hit'] for item in resolved))
        self.assertEqual(kinds(audit, 'effect_achieved'), [])
        self.assertIn('attack_policy_exhausted', [
            event.get('reason') for event in kinds(audit, 'terminate')])

    def test_assault_seize_policy_keeps_control_timer_after_policy_stops(self):
        message, formation = self._assault_effect_inputs(
            'seize', required_control_s=10.0, max_actions=2)
        report, audit = real_run(message, formation, max_ticks=700)
        self.assertTrue(report['all_succeeded'])
        fired = kinds(audit, 'attack_fired')
        self.assertEqual(len(fired), 2)
        self.assertEqual(kinds(audit, 'salvo_fired'), [])
        control = kinds(audit, 'control_established')
        self.assertTrue(control)
        achieved = kinds(audit, 'effect_achieved')
        self.assertTrue(achieved)
        self.assertEqual(achieved[0]['effect_kind'], 'seize')
        self.assertGreaterEqual(achieved[0]['t'] - control[0]['t'], 9.9)
        stopped = [item for item in kinds(audit, 'attack_policy_stopped')
                   if item.get('job_id') == 'ASL']
        self.assertTrue(stopped)
        self.assertEqual(stopped[0]['reason'], 'max_actions_reached')
        sim_time = {}
        for row in audit:
            event = row.get('event') or {}
            if event.get('kind') in ('control_established',
                                     'effect_achieved',
                                     'attack_policy_stopped'):
                sim_time.setdefault(event['kind'], row['sim_s'])
        self.assertLess(
            sim_time['attack_policy_stopped'], sim_time['effect_achieved'])
        self.assertGreaterEqual(
            sim_time['effect_achieved'] - sim_time['control_established'], 9.9)
        self.assertNotIn('attack_policy_exhausted', [
            event.get('reason') for event in kinds(audit, 'terminate')])
        self.assertTrue(kinds(audit, 'handover'))

    def test_assault_suppress_and_seize_disabled_policy_keep_old_flow(self):
        disabled = dict(enabled=False, auto=False, manual=False)
        for effect, extra in (
                ('suppress', dict(required_duration=8.0, recovery_gap=3.0)),
                ('seize', dict(required_control_s=10.0))):
            with self.subTest(effect=effect):
                message, formation = self._assault_effect_inputs(
                    effect, attack_policy=disabled, **extra)
                report, audit = real_run(message, formation, max_ticks=700)
                self.assertTrue(report['all_succeeded'])
                self.assertEqual(kinds(audit, 'attack_fired'), [])
                achieved = kinds(audit, 'effect_achieved')
                self.assertTrue(achieved)
                self.assertEqual(achieved[0]['effect_kind'], effect)
                if effect == 'suppress':
                    self.assertTrue(kinds(audit, 'salvo_fired'))
                else:
                    self.assertEqual(kinds(audit, 'salvo_fired'), [])
                    self.assertTrue(kinds(audit, 'control_established'))
                    self.assertTrue(kinds(audit, 'handover'))


class TaskAttackEditorTests(unittest.TestCase):
    def test_editor_accepts_assault_suppress_and_seize_policy(self):
        from workbench_patrol_editor import _check_settings
        message, formation = inputs()
        task = message['tasks'][0]
        task.update(task_id='ASL', task_type='T-ASL',
                    target={'point': [30, 0]},
                    min_units=3, max_units=3)
        task['params'] = dict(
            payload_required=1,
            scout=dict(count=1, capabilities={'RCN': 1}),
            assessor=dict(count=1, capabilities={'RCN': 1}),
            target_id='ASL-1', target_type='point',
            attack_policy=dict(
                enabled=True, auto=True, target_ids=['@task'],
                weapons=['upper_missile'], max_actions=2))
        for effect in ('suppress', 'seize'):
            with self.subTest(effect=effect):
                task['params']['effect'] = effect
                parsed = parse_message(deepcopy(message), formation)
                _check_settings(parsed.tasks[0])

    def test_target_type_and_policy_survive_editor_round_trip(self):
        message, formation = inputs()
        message['tasks'][0]['params']['tracking_target'] = dict(
            target_id='RCN-1', target_type='UGV',
            start=[10, 10], goal=[50, 10], speed_mps=2,
            move_after_s=0, track_outside_s=5)
        message['tasks'][0]['params']['attack_policy'] = dict(
            enabled=True, auto=True, manual=False,
            target_ids=['RCN-1'], weapons=['upper_missile'],
            max_actions=2, delay_s=1, deadline_s=30,
            damage_threshold=0, stop_on_target_destroyed=True,
            stop_on_ammo_exhausted=True,
            stop_when_task_effect_achieved=True)
        random_external = dict(
            enabled=True, seed=2468, count=1,
            start_delay_s=12, interval_s=30, speed_mps=5,
            standoff_m=40, penetration_m=65, track_duration_s=10,
            target_type='TANK', authorized=False, compliance=False,
            kind='probe')
        message['tasks'][0]['params']['random_external_events'] = deepcopy(
            random_external)
        targets = editor_targets(message)
        tracking = next(item for item in targets if item['slot'] == 'tracking')
        self.assertEqual(tracking['target_type'], 'UGV')
        edited = apply_targets(message['tasks'], targets)
        self.assertEqual(
            edited[0]['params']['tracking_target']['target_type'], 'UGV')
        parsed = parse_message(dict(message, tasks=edited), formation)
        self.assertEqual(parsed.tasks[0].params['attack_policy']['max_actions'], 2)
        self.assertIn(
            'attack_policy',
            [item['key']
             for item in editor_task_types()['T-ASL']['params']])

    def test_original_workbench_save_and_reload_keep_policy_and_target_type(self):
        from interop.templates import decompose
        import workbench_server as backend
        from workbench_browser import configuration, edited_draft

        config = configuration(backend, 'interop_recon', map_id='residential')
        tasks = deepcopy(config['message']['tasks'])
        targets = deepcopy(config['targets'])
        task = next(item for item in tasks if item['task_id'] == 'T1')
        target_id = task['params']['tracking_target']['target_id']
        task['params']['attack_policy'] = dict(
            enabled=True, auto=True, manual=False,
            target_ids=[target_id], weapons=['upper_missile'], members=[],
            max_actions=3, ammo_budget=7, delay_s=2, deadline_s=45,
            damage_per_hit=35, damage_threshold=20,
            target_priority='closest', weapon_selection='reliable',
            engagement_order='member_first', stop_on_target_destroyed=False,
            stop_on_ammo_exhausted=True,
            stop_when_task_effect_achieved=True)
        random_external = dict(
            enabled=True, seed=2468, count=1,
            direction_mode="single", single_direction="E",
            start_delay_s=12, interval_s=30, speed_mps=5,
            standoff_m=40, penetration_m=65, track_duration_s=10,
            target_type='TANK', authorized=False, compliance=False,
            kind='probe')
        task['params']['random_external_events'] = deepcopy(random_external)
        tracking = next(item for item in targets if item['slot'] == 'tracking')
        tracking['target_type'] = 'UGV'
        edit = dict(
            source_run=None, tasks=tasks,
            units=deepcopy(config['formation']['formation']['units']),
            targets=targets)
        saved = edited_draft(backend, edit, config['request'])
        saved_task = next(
            item for item in saved['message']['tasks']
            if item['task_id'] == 'T1')
        policy = saved_task['params']['attack_policy']
        self.assertEqual(policy['target_ids'], [target_id])
        self.assertEqual(policy['weapons'], ['upper_missile'])
        self.assertEqual(policy['members'], [])
        self.assertEqual(policy['ammo_budget'], 7)
        self.assertEqual(policy['deadline_s'], 45.0)
        self.assertEqual(policy['damage_per_hit'], 35.0)
        self.assertEqual(policy['damage_threshold'], 20.0)
        self.assertEqual(policy['target_priority'], 'closest')
        self.assertEqual(policy['weapon_selection'], 'reliable')
        self.assertEqual(policy['engagement_order'], 'member_first')
        self.assertFalse(policy['stop_on_target_destroyed'])
        self.assertEqual(
            saved_task['params']['tracking_target']['target_type'], 'UGV')
        self.assertEqual(
            saved_task['params']['random_external_events'], random_external)

        message, formation = backend.edited_inputs(
            edit, preset='interop_recon')
        scenario = parse_message(message, formation)
        decompose(scenario)
        data = to_v2_dict(scenario, message, formation)
        reloaded = data['jobs'][0]['_attack_policy']
        self.assertEqual(reloaded, policy)
        behavior = data['jobs'][0]['_behavior']
        self.assertTrue(
            behavior['tracking_target']['external_generated'])
        self.assertEqual(
            behavior['tracking_target']['target_type'], 'TANK')
        self.assertEqual(
            behavior['tracking_target']['speed_mps'], 5.0)
        self.assertEqual(
            behavior['tracking_target']['start_delay_s'], 12.0)
        self.assertEqual(
            next(item for item in scenario.tasks
                 if item.task_id == 'T1').params[
                     'tracking_target']['target_type'], 'UGV')

    def test_assault_workbench_save_and_reload_keep_external_policy(self):
        import workbench_server as backend
        from workbench_browser import configuration, edited_draft

        config = configuration(
            backend, 'interop_asl', map_id='residential')
        tasks = deepcopy(config['message']['tasks'])
        task = tasks[0]
        task_id = task['task_id']
        task['params']['attack_policy'] = dict(
            task['params']['attack_policy'],
            enabled=True, auto=True,
            target_ids=['@external'], weapons=['missile'],
            max_actions=6, ammo_budget=4, delay_s=5, deadline_s=90,
            damage_per_hit=40, damage_threshold=60,
            target_priority='closest', weapon_selection='reliable',
            engagement_order='target_first',
            stop_on_target_destroyed=True,
            stop_on_ammo_exhausted=False,
            stop_when_task_effect_achieved=False)
        edit = dict(
            source_run=None, tasks=tasks,
            units=deepcopy(config['formation']['formation']['units']),
            targets=deepcopy(config['targets']))
        saved = edited_draft(backend, edit, config['request'])
        saved_task = next(
            item for item in saved['message']['tasks']
            if item['task_id'] == task_id)
        self.assertEqual(
            saved_task['params']['attack_policy']['target_ids'],
            ['@external'])
        self.assertEqual(
            saved_task['params']['attack_policy']['max_actions'], 6)
        self.assertEqual(
            saved_task['params']['attack_policy']['ammo_budget'], 4)
        self.assertEqual(
            saved_task['params']['attack_policy']['deadline_s'], 90.0)
        self.assertEqual(saved_task['params']['target_type'], 'building')

        message, formation = backend.edited_inputs(
            edit, preset='interop_asl')
        scenario = parse_message(message, formation)
        data = to_v2_dict(scenario, message, formation)
        job = next(item for item in data['jobs']
                   if item['job_id'] == task_id)
        self.assertEqual(
            job['_attack_policy']['target_ids'], ['@external'])
        self.assertEqual(job['_attack_policy']['max_actions'], 6)
        self.assertEqual(
            job['_behavior']['external_targets'][0]['target_type'], 'UGV')


if __name__ == '__main__':
    unittest.main()
