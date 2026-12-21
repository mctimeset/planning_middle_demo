import math
import unittest

from interop.scene_activity import parallel_ring
from tests.test_scene_tasks import scenario, execute


def area_case(typ='HLD', count=3, air='QUAV', red=True, duration=50):
    msg, f, spec = scenario('PTL')
    spec['version'] = 2
    spec.pop('events')
    units = f['formation']['units']
    units[:] = units[:count]
    for i, u in enumerate(units):
        u.update(position=[-30+12*i, -25])
    ids = list(range(101, 101+count))
    if air:
        n = 41 if air == 'QUAV' else 31
        units.append(dict(units[0], robot_id=n, unit_id='AIR', platform_class=air,
                          altitude_m=70, speed_mps=8 if n==41 else 20, position=[15,25]))
        ids.append(100+n)
    spec['red_units'] = [dict(car_id=201, platform_class='UGV', behavior='hold',
                              position=[18,0] if typ=='HLD' else [-45,-30])] if red else []
    spec['bindings'] = {typ: dict(members=ids, targets=[])}
    target = ({'key_point':[0,0]} if typ=='HLD' else
              {'defense_area':[[-50,-40],[50,-40],[50,40],[-50,40]]})
    msg['tasks'][0].update(task_type='T-'+typ, task_id=typ,
        params=dict(hold_duration_s=duration, _workbench_task=True, sensor_radius_m=40),
        target=target, min_units=len(ids), max_units=len(ids), required_capabilities={},
        window=dict(start_s=0, end_s=duration+24))
    return msg, f, spec


def positions(replay, cid, start, end):
    samples = next(w['samples'] for w in replay['workers'] if w['car_id']==cid)
    return [(p['x'], p['y'], p['yaw']) for p in samples if start<=p['t']<=end]


class ActivityTests(unittest.TestCase):
    def test_joint_tasks_share_clock_and_keep_rosters_separate(self):
        msg, f, spec = area_case('HLD', 1, None, True, 30)
        spec['task_roster'] = True
        spec['bindings']['HLD']['team_id'] = 1
        msg['tasks'][0]['target'] = {'key_point': [-45, -25]}
        msg['tasks'].append(dict(msg['tasks'][0], task_id='R2', target={'key_point':[42, 0]}))
        spec['bindings']['R2'] = dict(team_id=2, members=[201], targets=[])
        state, replay = execute(msg, f)
        for jid, target in [('R2', 101), ('HLD', 201)]:
            self.assertEqual(state['bindings'][jid]['targets'], [target])
            self.assertEqual(state['tasks'][jid]['status'], 'succeeded')
        self.assertEqual({w['car_id'] for w in replay['workers'] if w['distance'] > 0}, {101, 201})
        for key, invalid in [('members', 101), ('targets', 201), ('team_id', 3)]:
            link = spec['bindings']['R2']
            saved = link[key]
            link[key] = [invalid] if isinstance(saved, list) else invalid
            with self.assertRaisesRegex(ValueError, '阵营'):
                execute(msg, f)
            link[key] = saved

    def test_red_task_cards_execute_all_templates(self):
        from workbench_recon_starts import prepare_recon_starts
        for typ in ('HLD', 'SEC', 'PTL', 'RCN', 'ASL'):
            with self.subTest(task=typ):
                if typ in ('HLD', 'SEC'):
                    msg, f, spec = area_case(typ, 1, None, True, 45)
                else:
                    msg, f, spec = scenario(typ)
                    spec.pop('events')
                    spec['version'] = 2
                    msg['tasks'][0].update(min_units=1, max_units=1)
                spec['task_roster'] = True
                red = dict(car_id=201, platform_class='UGV',
                           position=[-19,-49] if typ == 'ASL' else [18,0])
                if typ == 'RCN':
                    red.update(car_id=241, platform_class='QUAV', altitude_m=50, position=[23,10])
                    msg['tasks'][0]['params']['search_points'] = [[1,-46]]
                spec['red_units'] = [red]
                spec['bindings'][typ] = dict(team_id=2, members=[red['car_id']],
                                             targets=[101] if typ == 'ASL' else [])
                msg = prepare_recon_starts(msg, f, 'source')
                state, replay = execute(msg, f)
                self.assertEqual(state['tasks'][typ]['status'], 'succeeded')
                worker = next(w for w in replay['workers'] if w['team_id'] == 2)
                if typ == 'ASL':
                    # This scene starts in contact. No detour to a staging position.
                    self.assertEqual(worker['distance'], 0)
                    self.assertTrue(any(e['kind']=='virtual_fire' and e['source_car_id']==201
                                        for e in state['events']))
                else:
                    self.assertGreater(worker['distance'], 0)

    def test_ground_posts_and_rotation(self):
        for n in (1, 2, 4):
            with self.subTest(count=n):
                msg, f, _ = area_case(count=n, air=None, red=False)
                state, replay = execute(msg, f)
                self.assertEqual(state['tasks']['HLD']['status'], 'succeeded')
                info = replay['behaviors'][0]
                self.assertFalse(info['air_pids'])
                posts = set(info['scene_posts'].values())
                self.assertEqual(len(posts), n)
                for x,y in posts:
                    self.assertAlmostEqual(math.hypot(x,y), 5)
                for cid in range(101, 101+n):
                    seq = positions(replay, cid, 35, 45)
                    self.assertGreater(len(seq), 1)
                    self.assertEqual(len({p[:2] for p in seq}), 1)
                    self.assertNotEqual(seq[0][2], seq[-1][2])
                self.assertFalse(any(e['kind']=='virtual_fire' for e in state['events']))

    def test_orbit_and_return_to_post(self):
        msg, f, _ = area_case()
        s, replay = execute(msg, f)
        kinds = [e['kind'] for e in s['events']]
        for name in ('discovered','interaction_start','interaction_active','fire','hit',
                     'damaged','disabled','disappeared','interaction_end','resume','restored'):
            self.assertIn('virtual_'+name, kinds)
        self.assertLess(kinds.index('virtual_resume'), kinds.index('virtual_restored'))
        self.assertEqual({e['source_car_id'] for e in s['events'] if e['kind']=='virtual_fire'}, {103,201})
        self.assertLess(math.dist(positions(replay,103,45,46)[0][:2], (5,0)), .46)
        orbit = positions(replay,141,16,48)
        self.assertTrue(all(4.8<math.hypot(x,y)<5.2 for x,y,_ in orbit))
        self.assertEqual(len({(x>0,y>0) for x,y,_ in orbit}), 4)

    def test_outside_limit_no_repeated_departure(self):
        msg, f, spec = area_case(count=1, air=None)
        spec['red_units'][0]['position'] = [29,0]
        s, replay = execute(msg, f)
        self.assertEqual(sum(e.get('reason')=='offset_limit' for e in s['events']), 1)
        self.assertFalse(any(e['kind']=='virtual_fire' for e in s['events']))
        self.assertLessEqual(max(math.dist(p[:2], (5,0)) for p in positions(replay,101,17,48)), 10.01)

    def test_perimeter_recovery(self):
        msg, f, spec = area_case('SEC', count=2, duration=70)
        s, replay = execute(msg, f)
        layout = replay['behaviors'][0]['scene_layout']
        self.assertEqual(layout['inner'][0], (-45,-35))
        self.assertEqual(layout['outer'][0], (-70,-60))
        self.assertIn('virtual_restored', [e['kind'] for e in s['events']])
        self.assertTrue(all(e['source_car_id']//100 != e['target_car_id']//100
                            for e in s['events'] if e['kind']=='virtual_hit'))
        self.assertEqual(s['tasks']['SEC']['active_s'], 70)
        with self.assertRaises(ValueError):
            parallel_ring(layout['area'], 40)

    def test_perimeter_boundary_and_resume(self):
        msg, f, spec = area_case('SEC', 1, None, True, 72)
        spec['red_units'][0]['position'] = [-45,-72]
        state, replay = execute(msg, f)
        seq = positions(replay, 101, 12, 69)
        outside = max(-y-40 for x,y,_ in seq)
        self.assertTrue(19 < outside <= 20)
        self.assertTrue(any(e['kind']=='virtual_restored' for e in state['events']))
        self.assertGreater(seq[-1][0], -10)

    def test_closed_loops_continue(self):
        msg, f, _ = area_case('SEC', 1, 'QUAV', False, 142)
        msg['tasks'][0]['target'] = {'defense_area':[[-20,-20],[20,-20],[20,20],[-20,20]]}
        s, replay = execute(msg, f, 195)
        self.assertEqual(s['tasks']['SEC']['status'], 'succeeded')
        for cid, radius in [(101,15),(141,40)]:
            seq = positions(replay,cid,20,140)
            self.assertTrue(all(abs(max(abs(x),abs(y))-radius)<4 for x,y,_ in seq))
            self.assertGreater(sum(math.dist(a[:2],b[:2]) for a,b in zip(seq,seq[1:])), 8*radius)

    def test_plane_perimeter(self):
        msg, f, spec = area_case('SEC', 1, 'PLANE', True, 175)
        msg['tasks'][0]['target'] = {'defense_area':[[-300,-300],[300,-300],[300,300],[-300,300]]}
        f['meta']['map_scene_bounds'] = [-1200,-1200,1200,1200]
        f['formation']['units'][1].update(position=[-320,-320],heading_rad=0)
        spec['red_units'][0]['position'] = [-275,-320]
        s, replay = execute(msg, f, 230)
        self.assertEqual(s['tasks']['SEC']['status'], 'succeeded')
        self.assertTrue(any(e['kind']=='virtual_fire' and e['source_car_id']==131 for e in s['events']))
        for start in (0,90):
            seq = positions(replay,131,start,start+84)
            self.assertEqual(len({(x>0,y>0) for x,y,_ in seq}), 4)

    def test_automatic_tasks(self):
        for typ in ['PTL','RCN','ASL']:
            with self.subTest(typ=typ):
                msg, f, spec = scenario(typ)
                spec.update(version=2)
                spec.pop('events')
                msg['tasks'][0]['params']['sensor_radius_by_class_m'] = {'UGV':100}
                msg['tasks'][0]['window']['end_s'] = 75
                s, _ = execute(msg, f)
                self.assertEqual(s['tasks'][typ]['status'], 'succeeded')
                kinds = [e['kind'] for e in s['events']]
                self.assertIn('virtual_discovered', kinds)
                self.assertIn('virtual_interaction_start', kinds)
                self.assertIn('virtual_interaction_end', kinds)
                self.assertIn('virtual_disabled' if typ=='ASL' else 'virtual_tracking', kinds)
