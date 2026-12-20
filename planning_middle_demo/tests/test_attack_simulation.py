"""Scene interaction, probability and replay invariants."""
from copy import deepcopy
from http.server import ThreadingHTTPServer
import json
import threading
import unittest
from urllib.request import Request, urlopen
from urllib.error import HTTPError

from attack_simulation import AttackSimulation, defaults, blocked
from workbench_attack import initial_scene, evaluate


def entity(eid, kind='TANK', team='blue', pos=(0, 0, 2)):
    return dict(id=eid, kind=kind, team=team, position=list(pos), category='platform', state='normal', phase='mission',
                inventory={k: w['initial_count'] for k, w in defaults()['platforms'][kind]['weapons'].items()})


def request(eid='A', target='B', weapon='missile', rid='one', source='manual'):
    return dict(id=rid, attacker=eid, target=target, weapon=weapon, source=source)


class AttackTests(unittest.TestCase):
    def sim(self, probability=1, obstacles=(), distance=30):
        c = defaults()
        c['platforms']['TANK']['weapons']['missile']['probability'] = probability
        return AttackSimulation([entity('A'), entity('B', team='red', pos=(distance, 0, 2))], obstacles, c, seed=18)

    def test_hit_disables_and_prevents_movement_or_new_actions(self):
        s = self.sim()
        s.submit(request()); s.advance(1)
        self.assertEqual(s.entities['B']['state'], 'destroyed')
        self.assertEqual(s.check('B', 'A', 'missile'), 'attacker_unavailable')
        with self.assertRaises(ValueError): s.set_position('B', [0, 0, 0])
        self.assertEqual(len([e for e in s.events if e['kind'] == 'entity_destroyed']), 1)

    def test_zero_probability_never_hits(self):
        s = self.sim(0); s.submit(request()); s.advance(20)
        self.assertEqual(s.entities['B']['state'], 'normal')

    def test_independent_simulations_reproduce_exact_results(self):
        a, b = self.sim(.6), self.sim(.6)
        for s in (a, b): s.submit(request()); s.advance(1)
        self.assertEqual(a.snapshot(), b.snapshot())

    def test_rejection_does_not_change_future_random_result(self):
        a, b = self.sim(.6), self.sim(.6)
        a.submit(request(target='missing', rid='bad'))
        for s in (a, b): s.submit(request()); s.advance(1)
        self.assertEqual(a.events[-1], b.events[-1])

    def test_idempotent_retry_and_conflicting_id(self):
        s = self.sim(); r = request()
        self.assertEqual(s.submit(r), s.submit(r))
        self.assertEqual(s.entities['A']['inventory']['missile'], 9)
        with self.assertRaises(ValueError): s.submit(request(target='A'))
        s.advance(1); s.submit(r)
        self.assertEqual(s.entities['A']['inventory']['missile'], 9)

    def test_range_boundary_and_distance_including_height(self):
        s = self.sim(distance=60)
        self.assertIsNone(s.check('A', 'B', 'missile'))
        s.set_position('B', [60, 0, 3])
        self.assertEqual(s.check('A', 'B', 'missile'), 'out_of_range')

    def test_equipment_range_overrides_platform(self):
        s = self.sim()
        s.config['platforms']['TANK']['weapons']['missile']['range_m'] = 20
        self.assertEqual(s.check('A', 'B', 'missile'), 'out_of_range')

    def test_blocked_and_above_building(self):
        o = dict(id='wall', bounds=[10, -5, 20, 5], height_m=10)
        s = self.sim(obstacles=[o])
        self.assertEqual(s.check('A', 'B', 'missile'), 'not_visible')
        s.set_position('A', [0, 0, 12]); s.set_position('B', [30, 0, 12])
        self.assertIsNone(s.check('A', 'B', 'missile'))

    def test_unknown_height_and_non_occluding_zone(self):
        o = dict(id='wall', bounds=[10, -5, 20, 5])
        self.assertTrue(blocked([0, 0, 100], [30, 0, 100], o))
        o['blocks_visibility'] = False
        self.assertIsNone(self.sim(obstacles=[o]).check('A', 'B', 'missile'))

    def test_target_building_does_not_occlude_itself(self):
        s = self.sim(obstacles=[dict(id='B', bounds=[25, -5, 35, 5], height_m=10)])
        self.assertIsNone(s.check('A', 'B', 'missile'))

    def test_current_visibility_required_even_with_old_observation(self):
        s = self.sim()
        s.obstacles = [dict(id='wall', bounds=[10, -5, 20, 5], height_m=10)]
        self.assertEqual(s.check('A', 'B', 'missile'), 'not_visible')
        view = s.view('platform', observer_id='A')
        self.assertEqual(next(e for e in view if e['id'] == 'B')['visibility'], 'lost')

    def test_lost_contact_keeps_old_position_then_expires(self):
        s = self.sim(); s.set_position('B', [200, 0, 2]); s.advance(10)
        old = next(e for e in s.view('team', team='blue') if e['id'] == 'B')
        self.assertEqual(old['position'], [30, 0, 2])
        s.advance(10.1)
        self.assertNotIn('B', [e['id'] for e in s.view('team', team='blue')])

    def test_enemy_inventory_not_exposed(self):
        s = self.sim()
        self.assertNotIn('inventory', s.view('team', team='blue')[1])

    def test_permissions_and_friendly_fire(self):
        s = self.sim(); s.entities['B']['team'] = 'blue'
        self.assertEqual(s.check('A', 'B', 'missile'), 'same_team')
        s.config['friendly_fire'] = True
        s.config['permissions']['TANK'] = []
        self.assertEqual(s.check('A', 'B', 'missile'), 'permission_denied')

    def test_machine_gun_final_partial_burst_one_draw(self):
        s = self.sim(); s.entities['A']['inventory']['machine_gun'] = 3
        s.submit(request(weapon='machine_gun')); s.advance(1)
        self.assertEqual(s.entities['A']['inventory']['machine_gun'], 0)
        self.assertEqual(len([e for e in s.events if e['kind'] == 'attack_resolved']), 1)

    def test_smoke_no_target_no_draw_no_damage(self):
        s = self.sim(); s.submit(request(target=None, weapon='smoke_left')); s.advance(10)
        self.assertEqual(s.entities['A']['inventory']['smoke_left'], 3)
        self.assertEqual([e['kind'] for e in s.events], ['smoke_deployed'])

    def test_cooldown_uses_only_simulation_time(self):
        s = self.sim(0); s.submit(request())
        self.assertEqual(s.check('A', 'B', 'missile'), 'cooldown')
        s.advance(1); self.assertIsNone(s.check('A', 'B', 'missile'))

    def test_mutual_destruction_and_shot_survives_attacker_loss(self):
        s = self.sim(); s.submit(request()); s.submit(request('B', 'A', rid='two')); s.advance(1)
        self.assertEqual([e['state'] for e in s.entities.values()], ['destroyed', 'destroyed'])

    def test_multiple_hits_destroy_target_once(self):
        s = self.sim(); s.entities['C'] = entity('C')
        s.submit(request()); s.submit(request('C', rid='two')); s.advance(1)
        self.assertEqual(sum(e['kind'] == 'entity_destroyed' for e in s.events), 1)
        self.assertEqual(sum(e['kind'] == 'attack_resolved' for e in s.events), 2)

    def test_building_requires_multiple_hits(self):
        s = self.sim(); s.entities['B'].update(category='building', durability=100)
        for i in range(4):
            s.submit(request(rid=str(i))); s.advance(i+1)
        self.assertEqual(s.entities['B']['durability'], 0)
        self.assertEqual(sum(e['kind'] == 'entity_destroyed' for e in s.events), 1)

    def test_plane_independent_mounts_and_phase(self):
        s = AttackSimulation([entity('A', 'PLANE'), entity('B', team='red', pos=(30, 0, 2))])
        s.entities['A']['inventory']['tracking_left'] = 0
        self.assertEqual(s.check('A', 'B', 'tracking_left'), 'no_ammo')
        self.assertIsNone(s.check('A', 'B', 'tracking_right'))
        s.entities['A']['phase'] = 'return'
        self.assertEqual(s.check('A', 'B', 'tracking_right'), 'flight_phase')

    def test_all_platforms_and_task_source(self):
        for kind, key in [('TANK', 'missile'), ('UGV', 'upper_missile'), ('PLANE', 'tracking_right')]:
            with self.subTest(kind=kind):
                s = AttackSimulation([entity('A', kind), entity('B', team='red', pos=(20, 0, 2))])
                self.assertEqual(s.submit(request(weapon=key, source='task'))['kind'], 'attack_fired')

    def test_invalid_probability_and_time(self):
        with self.assertRaises(ValueError): self.sim(1.1)
        s = self.sim(); s.advance(2)
        for value in (1, float('nan'), True):
            with self.assertRaises(ValueError): s.advance(value)

    def test_snapshot_cannot_mutate_engine(self):
        s = self.sim(); snap = s.snapshot(); snap['entities'][0]['state'] = 'destroyed'
        self.assertEqual(s.entities['A']['state'], 'normal')

    def test_evaluate_replays_exported_input(self):
        scene = initial_scene()
        scene['steps'] = [dict(time=0, request=request('TANK-01', 'RED-01'))]
        scene['time'] = 1
        self.assertEqual(evaluate(scene), evaluate(json.loads(json.dumps(scene))))


class AttackHttpTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        from workbench_server import make_handler
        cls.server = ThreadingHTTPServer(('127.0.0.1', 0), make_handler(None))
        cls.thread = threading.Thread(target=cls.server.serve_forever, daemon=True)
        cls.thread.start()
        cls.url = 'http://127.0.0.1:' + str(cls.server.server_port)

    @classmethod
    def tearDownClass(cls):
        cls.server.shutdown(); cls.server.server_close(); cls.thread.join()

    def test_real_http_scene_and_page(self):
        with urlopen(self.url+'/api/attack-demo') as r: data = json.load(r)
        req = Request(self.url+'/api/attack-demo', data=json.dumps(data).encode(), headers={'Content-Type':'application/json'})
        with urlopen(req) as r: self.assertEqual(json.load(r)['time'], 0)
        with urlopen(self.url+'/attack_demo.html') as r: self.assertIn('平台动作验证', r.read().decode())

    def test_cross_origin_rejected(self):
        req = Request(self.url+'/api/attack-demo', data=b'{}', headers={'Origin':'http://elsewhere'})
        with self.assertRaises(HTTPError) as exc: urlopen(req)
        self.assertEqual(exc.exception.code, 403)
        exc.exception.close()

    def test_invalid_scene_returns_400(self):
        req = Request(self.url+'/api/attack-demo', data=b'{}')
        with self.assertRaises(HTTPError) as exc: urlopen(req)
        self.assertEqual(exc.exception.code, 400)
        exc.exception.close()


if __name__ == '__main__':
    unittest.main()
