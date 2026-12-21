"""Actions in the main simulation and coordinator member replacement."""
from copy import deepcopy
import unittest

from attack_simulation import defaults
from interop.message import parse_message
from interop.runtime import InteropPlanner, to_v2_dict
from run_demo_v2 import simulate
from tests.test_subtask_reassignment import _message, _formation, _ugv


def inputs(probability=1):
    msg = _message(duration=40, end_s=140)
    formation = _formation([_ugv(1), _ugv(2), _ugv(3), _ugv(4)])
    config = defaults()
    for p in config['platforms'].values():
        for w in p['weapons'].values():
            if 'probability' in w:
                w['probability'] = probability
    formation['meta']['attack_simulation'] = dict(config=config, seed=18,
        entities=[dict(id='RED-01', category='platform', kind='UGV', team='red',
                       position=[5, 0, 0], inventory={'upper_missile': 5})])
    return msg, formation


def run(msg, formation, before_tick=None, ticks=130):
    parsed = parse_message(msg, formation)
    data = to_v2_dict(parsed, msg, formation)
    planner = InteropPlanner(parsed, data=data)
    return simulate(data, motion='teleport', behavior=False, max_ticks=ticks,
                    planner=planner, before_tick=before_tick)


def attacks(audit, kind):
    return [r['event'] for r in audit if (r.get('event') or {}).get('kind') == kind]


class RuntimeAttackTests(unittest.TestCase):
    def test_tank_and_fixed_wing_actions_in_real_motion(self):
        from interop.runtime import nav_from_scenario
        from interop.platform_profiles import motion_spec_for
        for kind, no, key, altitude in [('TANK', 21, 'missile', 0), ('PLANE', 31, 'tracking_right', 60)]:
            with self.subTest(kind=kind):
                msg, formation = inputs()
                task = msg['tasks'][0]
                task.update(min_units=1, max_units=1, target={'target_list': [[100, 0]]})
                task['window']['end_s'] = 500
                task['params']['altitude_m'] = altitude
                task['params']['attack_actions'] = [dict(id='air-or-ground', attacker='assigned',
                    target='RED-01', weapon=key, earliest_s=5)]
                unit = dict(_ugv(no), platform_class=kind, unit_id='ONE', altitude_m=altitude,
                            speed_mps=motion_spec_for(kind)['planning_speed_mps'])
                formation['formation']['units'] = [unit]
                formation['meta'].update(enforce_platform_profiles=True,
                    scene_bounds=[-1000, -1000, 1000, 1000], grid_bounds_m=[-1000, -1000, 1000, 1000])
                formation['meta']['attack_simulation']['entities'][0]['position'] = [30, 0, 0]
                parsed = parse_message(msg, formation)
                data = to_v2_dict(parsed, msg, formation)
                report, audit = simulate(data, motion='real', behavior=False, max_ticks=200,
                    planner=InteropPlanner(parsed, data=data), nav=nav_from_scenario(parsed))
                fired = attacks(audit, 'attack_fired')
                self.assertEqual(len(fired), 1)
                self.assertEqual(fired[0]['weapon'], key)
                self.assertEqual(fired[0]['remaining'], 1 if kind == 'PLANE' else 9)

    def test_behavior_runner_never_moves_disabled_agent(self):
        from tests.test_effect_adjudication import scenario, make, assault_job
        from city_nav import build_nav
        from behavior_runtime import BehaviorRunner
        nav, _ = build_nav(scenario())
        behavior, starts = make(nav, assault_job())
        runner = BehaviorRunner(nav, behavior, starts, speeds={pid: 2.0 for pid in starts})
        agent = runner.agents['rover_21']
        agent.disabled = True
        before = (agent.x, agent.y, agent.z, agent.yaw)
        behavior.report_loss(agent.pid, 0)
        for _ in range(5):
            runner.step()
        self.assertEqual((agent.x, agent.y, agent.z, agent.yaw), before)

    def test_recorded_view_does_not_reveal_lost_targets_current_position(self):
        from attack_runtime import recorded_view
        from attack_simulation import AttackSimulation
        s = AttackSimulation([dict(id='A', kind='UGV', team='blue', position=[0, 0, 0]),
                              dict(id='B', kind='UGV', team='red', position=[10, 0, 0])])
        s.set_position('B', [200, 0, 0]); s.advance(2)
        report = dict(s.snapshot(), config=s.config, observations=[dict(observer=a, target=b, **r)
                      for (a, b), r in s.observations.items()])
        view = recorded_view(report, 'platform', observer='A')
        enemy = next(e for e in view if e['id'] == 'B')
        self.assertEqual(enemy['position'], [10, 0, 0])
        self.assertEqual(enemy['visibility'], 'lost')
        self.assertNotIn('inventory', enemy)
        self.assertFalse(s.events)

    def test_real_motion_member_freezes_and_survivors_return(self):
        from interop.runtime import nav_from_scenario
        msg, formation = inputs()
        msg['tasks'][0]['window']['end_s'] = 500
        for i, unit in enumerate(formation['formation']['units']):
            unit['position'] = dict(x=-30, y=i*15)
        formation['meta'].update(enforce_platform_profiles=True,
            scene_bounds=[-100, -100, 100, 100], grid_bounds_m=[-100, -100, 100, 100])
        spec = formation['meta']['attack_simulation']
        spec['entities'][0]['position'] = [-10, 0, 0]
        spec['schedule'] = [dict(time=5, request=dict(id='red', attacker='RED-01',
            target='U1', weapon='upper_missile', source='task'))]
        parsed = parse_message(msg, formation)
        data = to_v2_dict(parsed, msg, formation)
        frozen = []
        def after(core, fleet, now):
            if now >= 6:
                frozen.append(tuple(fleet.platforms['rover_01']['pos']))
        report, audit = simulate(data, motion='real', behavior=False, max_ticks=400,
            planner=InteropPlanner(parsed, data=data), nav=nav_from_scenario(parsed), after_tick=after)
        self.assertTrue(report['all_succeeded'])
        self.assertTrue(report['return_complete'])
        self.assertEqual(report['termination_reason'], 'tasks_succeeded')
        self.assertEqual(report['subtask_reassignments'], 1)
        self.assertEqual(len(set(frozen)), 1)

    def test_real_assault_uses_probability_and_waits_for_execution_window(self):
        from interop.runtime import nav_from_scenario
        for probability in (0, 1):
            with self.subTest(probability=probability):
                msg, formation = inputs(probability)
                task = msg['tasks'][0]
                task.update(task_type='T-ASL', target={'point': [30, 0]}, min_units=3,
                            max_units=3, required_capabilities={})
                task['window']['end_s'] = 500
                task['params'] = dict(duration_s=120, payload_required=1,
                    scout=dict(count=1, capabilities={'RCN': 1}),
                    assessor=dict(count=1, capabilities={'RCN': 1}),
                    staging_center=[-30, 0], staging_radius=15, objective_radius=14,
                    arrive_tol=4, attack_window=[80, 450], timeout_s=480,
                    execute_deadline=200, confirmation_deadline=100, required_level=1,
                    attack_actions=[dict(id='ONE', attacker='assigned', target='RED-01', weapon='upper_missile')])
                for i, unit in enumerate(formation['formation']['units']):
                    unit['position'] = dict(x=-50, y=i*15)
                formation['meta'].update(enforce_platform_profiles=True,
                    scene_bounds=[-200, -200, 200, 200], grid_bounds_m=[-200, -200, 200, 200])
                formation['meta']['attack_simulation']['entities'][0]['position'] = [30, 0, 0]
                parsed = parse_message(msg, formation)
                data = to_v2_dict(parsed, msg, formation)
                report, audit = simulate(data, motion='real', behavior=True, max_ticks=500,
                    planner=InteropPlanner(parsed, data=data), nav=nav_from_scenario(parsed))
                fired = attacks(audit, 'attack_fired')
                self.assertEqual(len(fired), 1)
                self.assertGreaterEqual(fired[0]['time'], 80)
                self.assertEqual(report['all_succeeded'], bool(probability))
                self.assertFalse(attacks(audit, 'salvo_fired'))
                stocks = {p['pid']: p['ammo_inventory'] for p in report['platforms']}
                self.assertEqual(sum(v['upper_missile'] for v in stocks.values()), 19)

    def test_effect_past_tick_limit_is_reported_as_pending(self):
        msg, formation = inputs()
        formation['meta']['attack_simulation']['config']['effect_delay_s'] = 1000
        msg['tasks'][0]['params']['attack_actions'] = [dict(id='late', attacker='U1',
            target='RED-01', weapon='upper_missile')]
        report, _ = run(msg, formation, ticks=100)
        self.assertTrue(report['limit_reached'])
        self.assertEqual(report['termination_reason'], 'tick_limit')

    def test_task_smoke_needs_no_target(self):
        msg, formation = inputs()
        # Smoke is available on a tank roster entry.
        unit = formation['formation']['units'][0]
        unit.update(platform_class='TANK', robot_id=21)
        msg['tasks'][0]['params']['attack_actions'] = [dict(id='smoke', attacker='U1',
            target=None, weapon='smoke_left')]
        report, audit = run(msg, formation)
        self.assertEqual(len(attacks(audit, 'smoke_deployed')), 1)
        self.assertFalse(attacks(audit, 'attack_resolved'))

    def test_task_automatically_fires_once_and_consumes_one_inventory(self):
        msg, formation = inputs()
        formation['meta']['attack_simulation']['config'][
            'platform_durability'] = 100
        msg['tasks'][0]['params']['attack_actions'] = [dict(
            id='TASK-A1', attacker='U1', target='RED-01', weapon='upper_missile', earliest_s=5)]
        report, audit = run(msg, formation)
        self.assertEqual(len(attacks(audit, 'attack_fired')), 1)
        self.assertEqual(len(attacks(audit, 'entity_destroyed')), 1)
        entities = {e['id']: e for e in report['attacks']['entities']}
        self.assertEqual(entities['RED-01']['state'], 'destroyed')
        self.assertEqual(entities['rover_01']['inventory']['upper_missile'], 4)
        self.assertTrue(report['all_succeeded'])

    def test_script_hit_disables_active_member_and_replaces_only_its_slot(self):
        msg, formation = inputs()
        formation['meta']['attack_simulation']['schedule'] = [dict(time=19, request=dict(
            id='RED-A1', attacker='RED-01', target='U1', weapon='upper_missile', source='task'))]
        report, audit = run(msg, formation)
        p = next(p for p in report['platforms'] if p['pid'] == 'rover_01')
        self.assertFalse(p['alive'])
        self.assertEqual(p['lifecycle'], 'destroyed')
        failed = [r for r in audit if r['kind'] == 'subtask_failed' and r['pid'] == 'rover_01']
        self.assertEqual(failed[0]['reason'], 'destroyed')
        replaced = [r for r in audit if r['kind'] == 'subtask_reassigned']
        self.assertEqual(len(replaced), 1)
        self.assertEqual(replaced[0]['old_pid'], 'rover_01')
        self.assertTrue(report['all_succeeded'])
        self.assertEqual(p['return_status'], 'destroyed')

    def test_manual_queue_uses_same_engine_and_task_runs_normally(self):
        msg, formation = inputs()
        def before(core, fleet, now):
            if now == 5:
                fleet.attack_runtime.enqueue(dict(id='MAN-1', attacker='U1', target='RED-01', weapon='upper_missile'))
        report, audit = run(msg, formation, before)
        self.assertTrue(report['all_succeeded'])
        self.assertEqual(attacks(audit, 'attack_fired')[0]['source'], 'manual')

    def test_missing_contact_waits_without_spending_until_target_moves_in(self):
        msg, formation = inputs()
        red = formation['meta']['attack_simulation']['entities'][0]
        red.update(position=[200, 0, 0], trajectory=[dict(time=10, position=[10, 0, 0])])
        msg['tasks'][0]['params']['attack_actions'] = [dict(id='wait', attacker='assigned',
            target='RED-01', weapon='upper_missile')]
        report, audit = run(msg, formation)
        self.assertTrue(attacks(audit, 'attack_waiting'))
        self.assertEqual(len(attacks(audit, 'attack_fired')), 1)
        self.assertGreater(attacks(audit, 'attack_fired')[0]['time'], 1)

    def test_rejected_manual_action_does_not_spend_or_prevent_tasks(self):
        msg, formation = inputs()
        def before(core, fleet, now):
            if now == 5:
                for _ in range(2):
                    fleet.attack_runtime.enqueue(dict(id='reject', attacker='U1', target='U2', weapon='upper_missile'))
        report, audit = run(msg, formation, before)
        self.assertEqual(len(attacks(audit, 'attack_rejected')), 1)
        self.assertTrue(report['all_succeeded'])

    def test_effects_finish_after_tasks_settle(self):
        msg, formation = inputs()
        formation['meta']['attack_simulation']['config']['effect_delay_s'] = 60
        msg['tasks'][0]['params']['attack_actions'] = [dict(id='long', attacker='U1',
            target='RED-01', weapon='upper_missile')]
        report, audit = run(msg, formation, ticks=180)
        self.assertEqual(len(attacks(audit, 'attack_resolved')), 1)
        self.assertFalse(report['attacks']['pending'])

    def test_unconfigured_scenario_keeps_existing_results(self):
        msg, formation = inputs()
        del formation['meta']['attack_simulation']
        report, audit = run(msg, formation)
        self.assertNotIn('attacks', report)
        self.assertTrue(report['all_succeeded'])

    def test_duplicate_action_ids_rejected_before_running(self):
        msg, formation = inputs()
        a = dict(id='same', attacker='U1', target='RED-01', weapon='upper_missile')
        msg['tasks'][0]['params']['attack_actions'] = [a, deepcopy(a)]
        with self.assertRaises(ValueError): run(msg, formation)


if __name__ == '__main__':
    unittest.main()
