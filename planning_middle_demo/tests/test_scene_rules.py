"""Regression checks for local task configuration, events and replay."""

import unittest
from types import SimpleNamespace

from interop.dual_team import Scene
from tests.test_scene_activity import area_case
from tests.test_scene_tasks import execute, scenario
from workbench_task_editor import editor_task_types


def automatic(typ, target):
    msg, formation, spec = scenario(typ)
    spec.pop('events')
    spec.update(version=2, task_roster=True, red_units=[target])
    spec['bindings'][typ]['targets'] = [target['car_id']]
    return msg, formation, spec


def approach(positions):
    msg, formation, _ = automatic('ASL', dict(car_id=201, platform_class='UGV', position=[0,0]))
    units = formation['formation']['units'] = formation['formation']['units'][2:]
    for unit, pos in zip(units, positions):
        unit['position'] = pos
    msg['tasks'][0]['target']['point'] = [0,0]
    return execute(msg, formation)


class SceneRulesTests(unittest.TestCase):
    def test_matrix_at_settlement_and_in_editor(self):
        expected = {'UGV':['UGV','TANK'], 'TANK':['UGV','TANK'],
                    'PLANE':['UGV','TANK','PLANE'], 'QUAV':[]}
        self.assertEqual(editor_task_types()['T-ASL']['scene_damage_targets'], expected)
        for own, targets in expected.items():
            for other in expected:
                with self.subTest(own=own, other=other):
                    scene = Scene.__new__(Scene)
                    scene.models = {101:dict(kind=own, team_id=1),201:dict(kind=other, team_id=2)}
                    scene._available = lambda cid: True
                    scene.health = {101:2, 201:2}
                    scene.events = []
                    scene.core = SimpleNamespace(audit=[])
                    event = dict(source_car_id=101, target_car_id=201, effect='hit', automatic=True)
                    self.assertEqual(scene._settle(event, 1), other in targets)
                    self.assertEqual(scene.health[201], 1 if other in targets else 2)
                    self.assertEqual(any(e['kind']=='virtual_fire' for e in scene.events), other in targets)
                    self.assertFalse(scene.can_damage(101,101))

    def test_quad_visible_but_never_followed_or_damaged(self):
        for typ in ('PTL','RCN','SEC','HLD','ASL'):
            with self.subTest(typ=typ):
                quad = dict(car_id=241, platform_class='QUAV', position=[12,0], altitude_m=55)
                if typ in ('HLD','SEC'):
                    msg, formation, spec = area_case(typ, 1, None, True, 32)
                    spec['red_units'] = [quad]
                else:
                    msg, formation, spec = automatic(typ, quad)
                if typ == 'ASL':
                    with self.assertRaisesRegex(ValueError,'四旋翼'):
                        execute(msg,formation)
                    continue
                msg['tasks'][0]['params']['sensor_radius_m'] = 150
                state, _ = execute(msg, formation)
                events = {e['kind'] for e in state['events']}
                self.assertIn('virtual_discovered', events)
                self.assertFalse(events & {'virtual_fire','virtual_damaged','virtual_tracking',
                                           'virtual_interaction_start','virtual_disabled'})
                self.assertFalse(state['tracking_subtasks'])
                self.assertEqual(next(p['health'] for p in state['platforms'] if p['car_id']==241),2)

    def test_ground_cannot_select_aircraft(self):
        msg, formation, spec = automatic('ASL',dict(car_id=231, platform_class='PLANE',
                                                     position=[0,0], altitude_m=100))
        with self.assertRaisesRegex(ValueError,'不兼容'):
            execute(msg,formation)

    def test_early_contact_does_not_wait_for_others(self):
        state, replay = approach([[-7,0],[0,-70],[60,30]])
        self.assertEqual(state['tasks']['ASL']['status'],'succeeded')
        shots = [e for e in state['events'] if e['kind']=='virtual_fire' and e['target_car_id']==201]
        self.assertEqual({e['source_car_id'] for e in shots},{103})
        self.assertEqual(shots[0]['sim_s'], replay['behaviors'][0]['sim_s'])
        self.assertEqual(next(w['distance'] for w in replay['workers'] if w['car_id']==103), 0)

    def test_simultaneous_contacts_have_one_terminal_state(self):
        state, _ = approach([[-7,0],[0,-7],[7,0]])
        shots = [e for e in state['events'] if e['kind']=='virtual_fire']
        self.assertEqual({e['source_car_id'] for e in shots},{103,104,105})
        self.assertEqual(len({e['sim_s'] for e in shots}),1)
        self.assertEqual([e['health'] for e in state['events'] if e['kind']=='virtual_damaged'],[1,0])
        for kind, count in [('virtual_disabled',1),('virtual_disappeared',1),('virtual_interaction_end',3)]:
            self.assertEqual(sum(e['kind']==kind for e in state['events']),count)
