import unittest

from tests.test_dual_team import inputs, point_task, parse_message, to_v2_dict, simulate, InteropPlanner, nav_from_scenario, build_replay_data


def scenario(*types):
    msg, f = inputs()
    m = f["meta"]["dual_team"]
    m['red_units'] = m['red_units'][:1]
    base = f['formation']['units'][0]
    f['formation']['units'] = [dict(base, robot_id=i, unit_id=f'U{i}', position=[-12*i,-50])
                                for i in range(1,6)]
    m['bindings'] = {}
    msg['tasks'] = []
    for typ in types:
        members = {'PTL':[101,102,103], 'RCN':[102,104,105], 'ASL':[103,104,105]}[typ]
        m['bindings'][typ] = dict(members=members, targets=[201])
        assault = typ == 'ASL'
        area_key = 'area' if typ == 'RCN' else 'patrol_area'
        target = {'point':[-48,30]} if assault else {area_key:[[-80,-85],[60,-85],[60,-10],[-80,-10]]}
        params = dict(duration_s=23, _workbench_task=True)
        if assault:
            params.update(scout=dict(count=0), assessor=dict(count=0))
        msg['tasks'].append(point_task(task_id=typ, task_type='T-'+typ, min_units=3,
            max_units=3, priority=1 if assault else 3, target=target,
            window=dict(start_s=6 if assault else 0, end_s=50), params=params, required_capabilities={typ:1}))
    m['events'] = [dict(source_car_id=103, target_car_id=201, effect=k, at_s=t)
                   for t,k in [(2,'discover'),(9,'hit'),(13,'hit')]]
    return msg, f, m


def execute(msg, f, max_ticks=105):
    ps = parse_message(msg, f)
    data = to_v2_dict(ps, msg, f)
    rep, tr = simulate(data, motion='real', avoid=True, behavior=True, planner=InteropPlanner(ps,data=data),
                       nav=nav_from_scenario(ps), max_ticks=max_ticks)
    return rep['dual_team'], build_replay_data(data,rep,tr)


class SceneTaskTests(unittest.TestCase):
    def test_transfer_quorum_and_resume(self):
        msg, f, _ = scenario('PTL','RCN','ASL')
        state, replay = execute(msg, f)
        self.assertTrue(all(task['status']=='succeeded' for task in state['tasks'].values()))
        self.assertEqual([state['tasks'][k]['active_s'] for k in ['PTL','RCN']], [23,23])
        track, = state['tracking_subtasks']
        self.assertEqual((track['source_car_id'],track['next_job_id'],track['end_s']), (101,'ASL',6))
        waiting = [e['job_id'] for e in state['events'] if e['kind']=='virtual_waiting']
        self.assertEqual(set(waiting), {'PTL','RCN'})
        self.assertTrue(any(e.get('members')==[103,104,105,101] for e in state['events']))
        self.assertTrue(any(e.get('members')==[101,102,103] and e['sim_s']==13 for e in state['events']))
        self.assertTrue(any(b.get('scene_targets')==[201] and b['type']=='assault' for b in replay['behaviors']))

    def test_observer_stays_until_disabled(self):
        msg, f, m = scenario('PTL','ASL')
        f['formation']['units'][0].update(robot_id=41,platform_class='QUAV',altitude_m=50)
        m['bindings']['PTL']['members'] = [141,102,103]
        m['bindings']['ASL']['members'] = [104,105]
        for e in m['events']:
            e['source_car_id'] = 104
        state, _ = execute(msg, f)
        track, = state['tracking_subtasks']
        self.assertEqual((track['source_car_id'],track['end_s'],track['reason']), (141,13,'target_unavailable'))
        self.assertEqual(state['tasks']['PTL']['active_s'],23)
        m['bindings']['ASL']['members'].append(141)
        with self.assertRaisesRegex(ValueError, '四旋翼'):
            execute(msg, f)

    def test_quad_recon_detaches_outside_search_area(self):
        msg, f, m = scenario('RCN')
        link = m['bindings']['RCN']
        for i, cid in enumerate(link['members']):
            f['formation']['units'][cid-101].update(robot_id=41+i,platform_class='QUAV',
                                                  altitude_m=50+i*10,speed_mps=7)
        link['members'] = [141,142,143]
        m['events'] = [dict(m['events'][0],source_car_id=141)]
        state, replay = execute(msg,f)
        self.assertEqual(state['tasks']['RCN']['status'],'succeeded')
        track, = state['tracking_subtasks']
        self.assertEqual(track['reason'],'task_finished')
        observer = next(w for w in replay['workers'] if w['car_id']==141)
        self.assertGreater(observer['distance'],0)

    def test_multi_target_cap_and_end_of_activity(self):
        msg, f, m = scenario('RCN')
        m['bindings']['RCN'].update(members=list(range(101,106)),targets=[201,202,203])
        msg['tasks'][0].update(min_units=5,max_units=5)
        m['events'] = m['events'][:1]
        for i in (1,2):
            m['red_units'].append(dict(m['red_units'][0],car_id=201+i,position=[-48,30+i*25],
                                       waypoints=[[-28,30+i*25]]))
            m['events'].append(dict(m['events'][0],target_car_id=201+i))
        state, _ = execute(msg, f)
        tracks = state['tracking_subtasks']
        self.assertEqual(len(tracks), 2)
        self.assertEqual(len({t['source_car_id'] for t in tracks}), 2)
        self.assertEqual(len({t['target_car_id'] for t in tracks}), 2)
        self.assertTrue(all(t['reason']=='task_finished' for t in tracks))

    def test_dependency_and_reuse(self):
        msg, f, m = scenario('RCN','PTL')
        msg['tasks'][1].update(priority=1,depends_on=['RCN'])
        m['bindings']['PTL']['members'] = m['bindings']['RCN']['members'][:]
        state, _ = execute(msg, f)
        starts = [e['sim_s'] for e in state['events'] if e.get('job_id')=='PTL' and e['kind']=='virtual_regroup']
        self.assertEqual(min(starts), 23)
        self.assertEqual(state['tasks']['PTL']['status'],'succeeded')

    def test_bound_event_waits_for_task(self):
        msg, f, m = scenario('ASL')
        m['events'][1].update(at_s=1,job_id='ASL')
        state, _ = execute(msg, f)
        first = next(e for e in state['events'] if e['kind']=='virtual_hit')
        self.assertGreaterEqual(first['sim_s'],6)
        self.assertEqual(state['tasks']['ASL']['status'],'succeeded')

    def test_sixteen_red_entities_in_replay(self):
        msg, f, m = scenario('PTL')
        m['red_units'] = [dict(car_id=201+i,platform_class='UGV',position=[-175+i*21,65],
                               behavior='hold') for i in range(16)]
        m['events'] = []
        m['bindings']['PTL']['targets'] = list(range(201,217))
        state, replay = execute(msg,f)
        self.assertEqual(state['tasks']['PTL']['status'],'succeeded')
        self.assertEqual({w['car_id'] for w in replay['workers'] if w['team_id']==2}, set(range(201,217)))

    def test_other_action_classes_and_infeasible_turn(self):
        for kind, robot, size in [('PLANE',31,600),('TANK',21,600),('PLANE',31,220)]:
            with self.subTest(kind=kind, size=size):
                msg, f, m = scenario('PTL','ASL')
                f['meta']['map_scene_bounds'] = [-size,-size,size,size]
                f['formation']['units'][0].update(robot_id=robot,platform_class=kind,
                    altitude_m=100 if kind=='PLANE' else 0,speed_mps=20 if kind=='PLANE' else 3)
                m['bindings']['PTL']['members'] = [100+robot,102,103]
                state, _ = execute(msg,f)
                self.assertEqual(state['tasks']['ASL']['status'],'succeeded')
                if size == 220:
                    self.assertEqual(state['tasks']['PTL']['status'],'failed')
                else:
                    track, = state['tracking_subtasks']
                    self.assertEqual(track['source_car_id'],100+robot)
                    self.assertEqual(track['next_job_id'],'ASL')

    def test_incomplete_group_cannot_start(self):
        msg, f, m = scenario('PTL')
        for u in f['formation']['units'][:2]:
            u['status']='OFFLINE'
        m['events'] = []
        state, _ = execute(msg,f)
        self.assertEqual(state['tasks']['PTL']['active_s'],0)
        self.assertEqual(state['tasks']['PTL']['status'],'failed')

    def test_loss_during_execution(self):
        msg, f, m = scenario('PTL')
        m['events'] = [dict(source_car_id=201,target_car_id=101,effect='hit',at_s=t) for t in (4,6)]
        state, _ = execute(msg,f)
        self.assertEqual(state['tasks']['PTL']['status'],'succeeded')
        self.assertTrue(any(e.get('members')==[102,103] for e in state['events']))
