"""Independent contact directions and per-member sensing/response contracts."""
import math
from types import SimpleNamespace
import unittest

from attack_runtime import RuntimeAttacks
from attack_simulation import AttackSimulation, defaults
from behaviors import Behavior
from city_nav import NavMap
from external_events import generate_external_specs
from interop.message import parse_message
from interop.runtime import to_v2_dict
from target_registry import TargetRegistry
from task_attack_policy import normalize_attack_policy, policy_state
from workbench_server import interop_inputs_for


class ExternalResponseTests(unittest.TestCase):
    def test_task_sensor_override_reaches_shared_attack_observations(self):
        runtime, behavior, core, fleet = self.runtime(distance=450)
        behavior.params.update(
            sensor_radius_mode='override',
            sensor_radius_by_class_m=dict(UGV=120, QUAV=500))
        runtime.sim.add_entity(dict(
            id='C', kind='QUAV', team='blue', position=[0, 0, 75], inventory={}))
        runtime.managed.add('C')
        behavior.pids.append('C')
        behavior.set_platform_caps({
            pid: dict(kind='QUAV' if pid == 'C' else 'UGV',
                      can_climb=pid == 'C', sensor_range_m=1000)
            for pid in behavior.pids})
        runtime.scripted = []
        runtime.registry = SimpleNamespace(publish=lambda states, now: None)
        fleet.return_state = {}
        core.platforms = {
            pid: SimpleNamespace(pos=entity['position'][:2], alive=True)
            for pid, entity in runtime.sim.entities.items() if pid in runtime.managed}
        fleet.platforms = {
            pid: dict(pos=entity['position'][:2], z=entity['position'][2])
            for pid, entity in runtime.sim.entities.items() if pid in runtime.managed}
        observer = runtime.sim.entities['C']
        target = runtime.sim.entities['EXT-T1-01']
        self.assertFalse(runtime.sim.visible(observer, target))
        runtime._sync(core, fleet, 0)
        self.assertTrue(runtime.sim.visible(observer, target))
        self.assertIn(('C', target['id']), runtime.sim.observations)
        self.assertEqual(runtime.sim.config['platforms']['QUAV']['sensor_range_m'], 260)
        runtime._tick_policies(core, fleet, 0)
        self.assertEqual(set(behavior._attack_approach_targets), {'A', 'B'})
        self.assertFalse(any(e['kind'] == 'attack_fired' for e in runtime.sim.events))
        self.assertIsNotNone(runtime.sim.check('A', target['id'], 'upper_missile'))
        self.assertEqual(runtime.sim.profile(runtime.sim.entities['A'])['range_m'], 40)
        runtime.sim.obstacles = [dict(
            id='wall', bounds=[200, -20, 210, 20], height_m=100)]
        runtime.sim.observations.clear()
        runtime._sync(core, fleet, 1)
        self.assertFalse(runtime.sim.visible(observer, target))
        self.assertNotIn(('C', target['id']), runtime.sim.observations)
        fleet.jobs.clear()
        runtime._sync(core, fleet, 2)
        self.assertEqual(runtime.sim.profile(observer)['sensor_range_m'], 260)

    def test_external_platform_needs_two_default_hits(self):
        config = defaults()
        for profile in config['platforms'].values():
            for weapon in profile.get('weapons', {}).values():
                if weapon.get('effect') != 'smoke':
                    weapon['probability'] = 1.0
        sim = AttackSimulation([
            dict(id='A', kind='UGV', team='blue', position=[0, 0, 0],
                 inventory={'upper_missile': 5}),
        ], config=config, seed=17)
        registry = TargetRegistry(sim, {}, {'A'})
        registry.publish([dict(
            id='EXT-T1-01', target_type='UGV', team='red',
            position=[20, 0, 0], present=True, writer='test',
            create=True)], 0)
        target = sim.entities['EXT-T1-01']
        self.assertEqual(target['durability'], 200.0)
        sim.submit(dict(
            id='hit-1', attacker='A', target='EXT-T1-01',
            weapon='upper_missile', source='task'))
        sim.advance(1)
        self.assertEqual((target['state'], target['durability']),
                         ('normal', 100.0))
        sim.submit(dict(
            id='hit-2', attacker='A', target='EXT-T1-01',
            weapon='upper_missile', source='task'))
        sim.advance(2)
        self.assertEqual((target['state'], target['durability']),
                         ('destroyed', 0.0))

    def test_four_contacts_keep_standoff_and_distinct_directions(self):
        cfg = dict(enabled=True, seed=17, count=4, standoff_m=320)
        args = dict(job_id='T1', task_type='T-SEC', center=[0, 0],
                    region_radius_m=200, bounds=[-1000, -1000, 1000, 1000],
                    focus_points=[[200, 0], [-200, 0]], focus_radius_m=180)
        specs = generate_external_specs(cfg, **args)
        self.assertEqual(specs, generate_external_specs(cfg, **args))
        self.assertEqual(len({tuple(spec['start']) for spec in specs}), 4)
        for spec in specs:
            self.assertAlmostEqual(math.dist(spec['start'], [0, 0]), 520, places=2)
            self.assertLess(math.dist(spec['goal'], [0, 0]), 200)
            self.assertTrue(all(math.dist(spec['start'], point) > 180
                                for point in args['focus_points']))
        angles = sorted(math.atan2(s['start'][1], s['start'][0]) for s in specs)
        self.assertGreater(angles[-1] - angles[0], math.pi)

    def test_containment_contacts_balance_four_directions_across_seeds(self):
        for seed in (1, 17, 354625322, 609412825):
            for count in (4, 8, 12):
                specs = generate_external_specs(
                    dict(enabled=True, seed=seed, count=count, standoff_m=100),
                    job_id='T1', task_type='T-SEC', center=[0, 0],
                    polygon=[[-200,-200],[200,-200],[200,200],[-200,200]],
                    bounds=[-1000,-1000,1000,1000])
                for direction in ('E', 'N', 'W', 'S'):
                    self.assertEqual(sum(s['direction'] == direction for s in specs),
                                     count // 4)

    def test_single_direction_keeps_all_contacts_on_the_selected_side(self):
        for direction in ('E', 'N', 'W', 'S'):
            for seed in (17, 354625322):
                cfg = dict(enabled=True, seed=seed, count=4, standoff_m=100,
                           direction_mode='single', single_direction=direction)
                args = dict(job_id='T1', task_type='T-SEC', center=[0, 0],
                            polygon=[[-200,-200],[200,-200],[200,200],[-200,200]],
                            bounds=[-1000,-1000,1000,1000])
                specs = generate_external_specs(cfg, **args)
                self.assertEqual(specs, generate_external_specs(cfg, **args))
                self.assertEqual({s['direction'] for s in specs}, {direction})
                self.assertEqual(len({tuple(s['start']) for s in specs}), 4)

    def test_refined_ingress_keeps_the_selected_side(self):
        for direction in ('E', 'N', 'W', 'S'):
            runtime, behavior, core, fleet = self.runtime()
            behavior.params.update(
                random_external_events=dict(enabled=True, seed=17, standoff_m=100,
                                            direction_mode='single', single_direction=direction),
                external_ingress_geometry=dict(center=[0,0],
                    polygon=[[-100,-100],[100,-100],[100,100],[-100,100]],
                    region_radius_m=0, bounds=[-500,-500,500,500]))
            path = behavior._certified_external_ingress('test', [0,0])
            self.assertIsNotNone(path)
            x,y = path['start']
            actual = ('E' if abs(x)>=abs(y) and x>0 else
                      'W' if abs(x)>=abs(y) else 'N' if y>0 else 'S')
            self.assertEqual(actual, direction)

    def test_single_direction_never_falls_back_to_the_opposite_side(self):
        with self.assertRaises(ValueError):
            generate_external_specs(
                dict(enabled=True, seed=17, count=4, standoff_m=100,
                     direction_mode='single', single_direction='W'),
                job_id='T1', task_type='T-SEC', center=[0, 0],
                region_radius_m=200, bounds=[-1000,-1000,1000,1000],
                path_planner=lambda start, goal, kind: None if start[0]<0 else [start,goal])

    def test_direction_mode_survives_message_conversion_for_all_five_tasks(self):
        for preset in ('interop_recon', 'interop_patrol', 'interop_containment',
                       'interop_hold', 'interop_asl'):
            message, formation = interop_inputs_for(preset)
            cfg = message['tasks'][0]['params']['random_external_events']
            cfg.update(seed=17, direction_mode='single', single_direction='E')
            parsed = parse_message(message, formation)
            self.assertEqual(parsed.tasks[0].params['random_external_events']['direction_mode'], 'single')
            data = to_v2_dict(parsed, message, formation)
            behavior = data['jobs'][0]['_behavior']
            specs = behavior.get('external_targets') or behavior.get('intruders') or behavior.get('enemy_events')
            self.assertEqual({s['direction'] for s in specs}, {'E'})

    def test_insufficient_map_space_does_not_shorten_standoff(self):
        with self.assertRaises(ValueError):
            generate_external_specs(dict(enabled=True, standoff_m=320),
                job_id='T1', task_type='T-SEC', center=[0, 0],
                region_radius_m=200, bounds=[-300, -300, 300, 300])

    def test_all_five_tasks_accept_four_and_twelve_contacts(self):
        for preset in ('interop_recon', 'interop_patrol', 'interop_containment',
                       'interop_hold', 'interop_asl'):
            for count in (4, 12):
                with self.subTest(preset=preset, count=count):
                    message, formation = interop_inputs_for(preset)
                    cfg = message['tasks'][0]['params']['random_external_events']
                    cfg.update(seed=17, count=count)
                    parsed = parse_message(message, formation)
                    data = to_v2_dict(parsed, message, formation)
                    behavior = data['jobs'][0]['_behavior']
                    specs = (behavior.get('external_targets') or
                             behavior.get('intruders') or behavior.get('enemy_events'))
                    self.assertEqual(len(specs), count)
                    self.assertEqual(len({s['target_id'] for s in specs}), count)

    def runtime(self, distance=25, contacts=None, **policy_values):
        config = defaults()
        specs = contacts or [dict(
            target_id='EXT-T1-01', target_type='UGV',
            start=[distance, 0], goal=[distance, 0],
            speed_mps=1, t_start_s=0, external_generated=True)]
        behavior = Behavior(dict(job_id='T1', pos=[0, 0]),
                            NavMap((-500, -500, 500, 500), []), ['A', 'B'],
                            dict(external_targets=specs))
        for contact in behavior._external_contacts:
            contact.update(started=True, detected=True, detected_at=0)
        entities = [dict(id=pid, kind='UGV', team='blue', position=[0, y, 0],
                         inventory={'upper_missile': 5}) for pid, y in [('A', -8), ('B', 8)]]
        for contact in behavior._external_contacts:
            entities.append(dict(
                id=contact['target_id'], kind='UGV', team='red',
                position=[contact['pos'][0], contact['pos'][1], 0],
                inventory={}))
        runtime = RuntimeAttacks.__new__(RuntimeAttacks)
        runtime.sim = AttackSimulation(entities, config=config, seed=17)
        runtime.managed = {'A', 'B'}
        runtime.aliases = {}
        runtime.policies = {'T1': normalize_attack_policy(dict(
            enabled=True, weapons=['upper_missile'], stop_on_target_destroyed=False,
            **policy_values))}
        runtime.policy_runs = {'T1': policy_state()}
        runtime.policy_wait_reasons = {}
        runtime.action_jobs = {}
        core = SimpleNamespace(run_id='test', jobs={'T1': SimpleNamespace(status='running')},
            active={pid: SimpleNamespace(worker_id=pid, job_id='T1') for pid in ['A', 'B']})
        fleet = SimpleNamespace(jobs={'T1': dict(bh_runner=SimpleNamespace(behavior=behavior))})
        return runtime, behavior, core, fleet

    def test_each_visible_member_fires_in_the_same_tick(self):
        runtime, behavior, core, fleet = self.runtime()
        runtime._tick_policies(core, fleet, 0)
        fired = [e for e in runtime.sim.events if e['kind'] == 'attack_fired']
        self.assertEqual({e['attacker'] for e in fired}, {'A', 'B'})
        self.assertEqual(len(fired), 2)
        self.assertEqual(len({e['action_id'] for e in fired}), 2)
        runtime._tick_policies(core, fleet, 0)
        self.assertEqual(runtime.policy_runs['T1']['actions'], 2)

    def test_default_policy_fires_as_soon_as_the_first_member_is_ready(self):
        runtime, behavior, core, fleet = self.runtime(distance=60)
        runtime._tick_policies(core, fleet, 0)
        runtime.sim.entities['A']['position'] = [20, 0, 0]
        runtime._tick_policies(core, fleet, 1)
        fired = [e for e in runtime.sim.events if e['kind'] == 'attack_fired']
        self.assertEqual({e['attacker'] for e in fired}, {'A'})
        self.assertEqual(runtime.policy_runs['T1']['actions'], 1)

    def test_external_policy_keeps_servicing_after_first_effect(self):
        runtime, behavior, core, fleet = self.runtime(
            contacts=[
                dict(target_id='EXT-T1-01', target_type='UGV',
                     start=[25, 0], goal=[25, 0], speed_mps=1,
                     t_start_s=0, external_generated=True),
                dict(target_id='EXT-T1-02', target_type='UGV',
                     start=[25, 0], goal=[25, 0], speed_mps=1,
                     t_start_s=0, external_generated=True),
            ],
            target_ids=['@external'],
            stop_when_task_effect_achieved=True)
        behavior.mark_attack_target_destroyed('EXT-T1-01')
        behavior.effect_achieved_t = 1.0

        runtime._tick_policies(core, fleet, 2.0)

        self.assertFalse(runtime.policy_runs['T1']['stopped'])
        fired = [e for e in runtime.sim.events if e['kind'] == 'attack_fired']
        self.assertEqual({e['attacker'] for e in fired}, {'A', 'B'})
        self.assertTrue(all(e['target'] == 'EXT-T1-02' for e in fired))

    def test_containment_keeps_other_members_available_for_a_second_direction(self):
        runtime, behavior, core, fleet = self.runtime(distance=100)
        behavior.kind = 'blockade'
        behavior.coordinate_external_salvo = True
        for pid,x in [('C', -90), ('D', -100)]:
            runtime.sim.entities[pid] = runtime.sim._normalize_entity(dict(
                id=pid, kind='UGV', team='blue', position=[x,0,0],
                inventory={'upper_missile':5}))
            runtime.managed.add(pid)
            behavior.pids.append(pid)
            core.active[pid] = SimpleNamespace(worker_id=pid,job_id='T1')
        runtime._tick_policies(core,fleet,0)
        self.assertEqual(set(behavior._attack_approach_targets), {'A','B'})
        spec=dict(target_id='EXT-T1-02',target_type='UGV',start=[-120,0],
                  goal=[-120,0],speed_mps=1,t_start_s=0,external_generated=True)
        behavior.params['external_targets'].append(spec)
        behavior._external_contacts.append(dict(spec,pos=[-120,0],
            started=True,detected=True,detected_at=1,stopped=False))
        runtime.sim.entities[spec['target_id']]=runtime.sim._normalize_entity(dict(
            id=spec['target_id'],kind='UGV',team='red',position=[-120,0,0],
            inventory={},durability=10000))
        runtime._tick_policies(core,fleet,1)
        actions=[e for e in runtime.sim.events if e['kind']=='attack_fired']
        self.assertTrue(actions)
        self.assertTrue(all(e['target']=='EXT-T1-02' for e in actions))
        self.assertEqual({e['attacker'] for e in actions},{'C','D'})
        self.assertEqual(set(behavior._attack_approach_targets), {'A','B'})

    def test_shared_action_and_ammo_budgets_bound_simultaneous_fire(self):
        for limits in (dict(max_actions=1), dict(ammo_budget=1)):
            runtime, behavior, core, fleet = self.runtime(**limits)
            runtime._tick_policies(core, fleet, 0)
            self.assertEqual(runtime.policy_runs['T1']['actions'], 1)
            self.assertEqual(runtime.policy_runs['T1']['ammo_used'], 1)

    def test_current_sensing_limits_fire_and_lost_contact_uses_known_position(self):
        runtime, behavior, core, fleet = self.runtime(distance=100)
        runtime._tick_policies(core, fleet, 0)
        self.assertEqual(runtime.policy_runs['T1']['actions'], 0)
        self.assertEqual(set(behavior._attack_approach_targets), {'A', 'B'})
        self.assertTrue(all(
            abs(math.dist([*point, 0], [100, 0, 0]) - 36.0) < 1e-6
            for point in behavior._attack_approach_targets.values()))
        runtime.sim.entities['EXT-T1-01']['position'] = [200, 0, 0]
        runtime._tick_policies(core, fleet, 1)
        self.assertEqual(behavior._attack_approach_targets, {'A':[100,0], 'B':[100,0]})
        self.assertEqual(runtime.policy_runs['T1']['ammo_used'], 0)

    def test_lost_contact_approach_uses_recorded_position_without_remote_fire(self):
        runtime,behavior,core,fleet=self.runtime(distance=100)
        runtime.sim.observe()
        runtime.sim.entities['EXT-T1-01']['position']=[300,0,0]
        runtime._tick_policies(core,fleet,1)
        self.assertEqual(behavior._attack_approach_targets,{'A':[100,0],'B':[100,0]})
        self.assertEqual(runtime.policy_runs['T1']['actions'],0)
        self.assertEqual(runtime.policy_runs['T1']['ammo_used'],0)

    def test_destroyed_contact_freezes_and_undetected_contact_blocks_completion(self):
        runtime, behavior, core, fleet = self.runtime()
        behavior._external_contacts[0].update(detected=False, detected_at=None)
        self.assertFalse(behavior.external_contacts_complete())
        behavior.mark_attack_target_destroyed('EXT-T1-01')
        position = list(behavior._external_contacts[0]['pos'])
        behavior._step_external_contacts({'A': [0, 0], 'B': [0, 0]}, 100, 0)
        self.assertEqual(position, behavior._external_contacts[0]['pos'])
        self.assertTrue(behavior.external_contacts_complete())

    def test_shared_current_contact_allows_approach_but_not_remote_fire(self):
        runtime, behavior, core, fleet = self.runtime(distance=200)
        runtime.sim.entities['C'] = runtime.sim._normalize_entity(dict(
            id='C', kind='QUAV', team='blue', position=[150, 0, 60], inventory={}))
        behavior.pids.append('C')
        runtime._tick_policies(core, fleet, 0)
        self.assertEqual(set(behavior._attack_approach_targets), {'A', 'B'})
        self.assertEqual(runtime.policy_runs['T1']['actions'], 0)
        behavior.t = 100
        self.assertFalse(behavior.external_contacts_complete())
        runtime.sim.entities['C']['position'] = [1000, 0, 60]
        runtime._tick_policies(core, fleet, 1)
        self.assertEqual(behavior._attack_approach_targets, {})

    def test_ready_member_fires_before_salvo_wait_enters_the_standoff(self):
        runtime, behavior, core, fleet = self.runtime(distance=60)
        runtime.sim.entities['EXT-T1-01']['durability'] = 10000.0
        runtime._tick_policies(core, fleet, 0)
        self.assertEqual(behavior._attack_approach_ids,
                         {'A': 'EXT-T1-01', 'B': 'EXT-T1-01'})
        runtime.sim.entities['A']['position'] = [25, 0, 0]
        runtime._tick_policies(core, fleet, 1)
        fired = [e for e in runtime.sim.events if e['kind'] == 'attack_fired']
        self.assertEqual({e['attacker'] for e in fired}, {'A'})
        self.assertEqual(runtime.policy_runs['T1']['actions'], 1)
        runtime.sim.entities['B']['position'] = [25, 10, 0]
        runtime._tick_policies(core, fleet, 2)
        fired = [e for e in runtime.sim.events if e['kind'] == 'attack_fired']
        self.assertEqual({e['attacker'] for e in fired}, {'A', 'B'})
        self.assertEqual(runtime.policy_runs['T1']['actions'], 2)

    def test_moving_contact_bounds_salvo_wait_by_the_weapon_standoff(self):
        runtime, behavior, core, fleet = self.runtime(distance=60)
        behavior.external_salvo_wait_s = 30.0
        runtime.sim.entities['EXT-T1-01']['durability'] = 10000.0
        behavior._external_contacts[0].update(
            start=[60, 0], goal=[0, 0], speed_mps=1)
        runtime.sim.advance(0)
        runtime._tick_policies(core, fleet, 0)
        runtime.sim.entities['A']['position'] = [20, 0, 0]
        runtime.sim.advance(1.0)
        runtime._tick_policies(core, fleet, 1.0)
        runtime.sim.advance(4.9)
        runtime._tick_policies(core, fleet, 4.9)
        self.assertEqual(runtime.policy_runs['T1']['actions'], 0)
        runtime.sim.advance(5.0)
        runtime._tick_policies(core, fleet, 5.0)
        self.assertEqual(runtime.policy_runs['T1']['actions'], 1)

    def test_ready_pair_does_not_wait_for_farther_third_member(self):
        runtime, behavior, core, fleet = self.runtime(distance=60)
        runtime.sim.entities['EXT-T1-01']['durability'] = 10000.0
        runtime.sim.entities['C'] = runtime.sim._normalize_entity(dict(
            id='C', kind='UGV', team='blue', position=[-60, 0, 0],
            inventory={'upper_missile': 5}))
        runtime.managed.add('C')
        behavior.pids.append('C')
        core.active['C'] = SimpleNamespace(worker_id='C', job_id='T1')
        runtime._tick_policies(core, fleet, 0)
        runtime.sim.entities['A']['position'] = [25, 0, 0]
        runtime.sim.entities['B']['position'] = [25, 10, 0]
        runtime._tick_policies(core, fleet, 1)
        fired = [e for e in runtime.sim.events if e['kind'] == 'attack_fired']
        self.assertEqual({e['attacker'] for e in fired}, {'A', 'B'})
        self.assertEqual(runtime.policy_runs['T1']['actions'], 2)

    def test_salvo_wait_cap_does_not_restart_after_timeout(self):
        runtime, behavior, core, fleet = self.runtime(distance=60)
        behavior.external_salvo_wait_s = 30.0
        runtime.sim.entities['EXT-T1-01']['durability'] = 10000.0
        runtime.sim.advance(0)
        runtime._tick_policies(core, fleet, 0)
        runtime.sim.entities['A']['position'] = [20, 0, 0]
        runtime.sim.advance(1)
        runtime._tick_policies(core, fleet, 1)
        runtime.sim.advance(30.9)
        runtime._tick_policies(core, fleet, 30.9)
        self.assertEqual(runtime.policy_runs['T1']['actions'], 0)
        runtime.sim.advance(31.0)
        runtime._tick_policies(core, fleet, 31.0)
        self.assertEqual(runtime.policy_runs['T1']['actions'], 1)
        runtime.sim.advance(32.0)
        runtime._tick_policies(core, fleet, 32.0)
        self.assertEqual(runtime.policy_runs['T1']['actions'], 2)

    def test_blockade_does_not_wait_for_salvo_members(self):
        runtime, behavior, core, fleet = self.runtime(distance=60)
        behavior.kind = 'blockade'
        runtime._tick_policies(core, fleet, 0)
        runtime.sim.entities['A']['position'] = [25, 0, 0]
        runtime._tick_policies(core, fleet, 1)
        fired = [e for e in runtime.sim.events if e['kind'] == 'attack_fired']
        self.assertEqual({e['attacker'] for e in fired}, {'A'})
        self.assertEqual(runtime.policy_runs['T1']['actions'], 1)

    def test_containment_kind_can_wait_for_salvo_members(self):
        runtime, behavior, core, fleet = self.runtime(distance=60)
        behavior.kind = 'blockade'
        behavior.coordinate_external_salvo = True
        behavior.external_salvo_wait_s = 30.0
        runtime._tick_policies(core, fleet, 0)
        runtime.sim.entities['A']['position'] = [20, 0, 0]
        runtime._tick_policies(core, fleet, 1)
        self.assertEqual(runtime.policy_runs['T1']['actions'], 0)
        self.assertEqual(runtime.policy_runs['T1']['last_reason'],
                         'salvo_awaiting_members')
        runtime.sim.entities['B']['position'] = [25, 10, 0]
        runtime._tick_policies(core, fleet, 2)
        fired = [e for e in runtime.sim.events if e['kind'] == 'attack_fired']
        self.assertEqual({e['attacker'] for e in fired}, {'A', 'B'})
        self.assertEqual(runtime.policy_runs['T1']['actions'], 2)

    def test_containment_observer_handoff_uses_shared_records_and_keeps_one_patrolling(self):
        runtime,behavior,core,fleet=self.runtime(distance=200)
        behavior.kind='blockade'
        behavior.coordinate_external_salvo=True
        for pid,position in [('C',[500,500,90]),('D',[150,0,90])]:
            runtime.sim.entities[pid]=runtime.sim._normalize_entity(dict(
                id=pid,kind='QUAV',team='blue',position=position,inventory={}))
            behavior.pids.append(pid)
        runtime.sim.observe()
        runtime._tick_policies(core,fleet,0)
        self.assertEqual(behavior._external_observer_targets,{'C':[200,0]})
        self.assertEqual(runtime.policy_runs['T1']['actions'],0)
        runtime.sim.entities['EXT-T1-01']['position']=[3000,0,0]
        runtime._tick_policies(core,fleet,1)
        self.assertEqual(behavior._external_observer_targets,{'C':[200,0]})
        self.assertEqual(runtime.policy_runs['T1']['actions'],0)

    def test_sensing_member_tracks_last_observation_without_future_position(self):
        runtime, behavior, core, fleet = self.runtime(distance=200)
        behavior.kind = 'patrol'
        runtime.sim.entities['C'] = runtime.sim._normalize_entity(dict(
            id='C', kind='QUAV', team='blue', position=[150,0,60], inventory={}))
        behavior.pids.append('C')
        runtime.sim.observe()
        runtime._tick_policies(core, fleet, 0)
        self.assertEqual(behavior._external_observer_targets['C'], [200,0])
        runtime.sim.entities['EXT-T1-01']['position'] = [600,0,0]
        runtime._tick_policies(core, fleet, 1)
        self.assertEqual(behavior._external_observer_targets['C'], [200,0])
        self.assertEqual(runtime.policy_runs['T1']['actions'], 0)


if __name__ == '__main__':
    unittest.main()
