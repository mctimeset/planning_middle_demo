import unittest

from fleet import pid_of
from tests.test_scene_activity import area_case
from tests.test_scene_tasks import (
    InteropPlanner, build_replay_data, nav_from_scenario, parse_message,
    scenario, simulate, to_v2_dict,
)


def run(msg, formation, losses):
    parsed = parse_message(msg, formation)
    data = to_v2_dict(parsed, msg, formation)

    def disable(core, fleet, now):
        for pid in losses.get(now, ()):
            fleet.deactivate(pid)
            core.notify_member_lost(pid, now)

    report, trace = simulate(data, motion='real', behavior=True, avoid=True,
        planner=InteropPlanner(parsed, data=data), nav=nav_from_scenario(parsed),
        before_tick=disable, max_ticks=92)
    return report['dual_team'], build_replay_data(data, report, trace)


def case(typ):
    if typ in ('HLD', 'SEC'):
        msg, f, spec = area_case(typ, 1, None, False, 25)
        unit = f['formation']['units'][0]
        f['formation']['units'].append(dict(unit, unit_id='U2', robot_id=2,
                                                position=[-14,-25]))
    else:
        msg, f, spec = scenario(typ)
        spec.update(version=2, task_roster=True)
        spec.pop('events')
        if typ == 'ASL':
            spec['bindings'][typ]['members'] = [103]
            msg['tasks'][0].update(min_units=1,max_units=1)
    msg['tasks'][0]['params']['platform_replacement'] = True
    return msg, f, spec


class ReserveTests(unittest.TestCase):
    def test_all_five_tasks_continue_with_replacement(self):
        for typ in ('PTL', 'RCN', 'ASL', 'HLD', 'SEC'):
            with self.subTest(typ=typ):
                msg, f, spec = case(typ)
                units = f['formation']['units']
                cid = spec['bindings'][typ]['members'][0]
                state, replay = run(msg, f, {8:[pid_of(cid-100)]})
                exchange, = [e for e in state['events'] if e['kind']=='virtual_replaced']
                spare = next(100+u['robot_id'] for u in units if 100+u['robot_id']
                             not in spec['bindings'][typ]['members'])
                self.assertEqual((exchange['source_car_id'], exchange['target_car_id'], exchange['slot']),
                                 (cid, spare, 1))
                worker = next(w for w in replay['workers'] if w['car_id']==spare)
                self.assertTrue(any(p['job']==typ for p in worker['samples']))
                self.assertEqual(state['tasks'][typ]['status'],'succeeded')
                if typ != 'ASL':
                    self.assertEqual(state['tasks'][typ]['active_s'],
                                     25 if typ in ('HLD','SEC') else 23)
                versions = replay['behavior_history']
                if typ == 'HLD':
                    self.assertEqual(versions[0]['scene_posts'][pid_of(cid-100)],
                                     versions[-1]['scene_posts'][pid_of(spare-100)])
                if typ == 'ASL':
                    self.assertTrue(any(e['kind']=='virtual_interaction_start'
                                    and e['source_car_id']==spare for e in state['events']))

    def test_red_side_and_disabled_switch(self):
        msg, f, spec = case('HLD')
        spec.update(task_roster=True, red_units=[
            dict(car_id=201, platform_class='UGV', position=[25,30]),
            dict(car_id=202, platform_class='UGV', position=[12,30]),
        ])
        spec['bindings']['HLD'].update(members=[201],team_id=2)
        result,_ = run(msg,f,{8:['red:201']})
        reserve, = [e for e in result['events'] if e['kind']=='virtual_replaced']
        self.assertEqual(reserve['target_car_id'],202)
        msg['tasks'][0]['params']['platform_replacement'] = False
        result,_ = run(msg,f,{8:['red:201']})
        self.assertFalse(any('replace' in e['kind'] for e in result['events']))

    def test_shared_pool_claimed_once_and_unavailable_logged_once(self):
        msg, f, spec = case('HLD')
        spec['red_units'] = []
        unit = f['formation']['units'][0]
        f['formation']['units'].append(dict(unit, unit_id='U3', robot_id=3, position=[-42,-25]))
        msg['tasks'].append(dict(msg['tasks'][0], task_id='H2', target={'key_point':[26,0]}))
        spec['bindings']['H2'] = dict(members=[102],targets=[])
        state,_ = run(msg,f,{8:[pid_of(1),pid_of(2)]})
        assigned, = [e for e in state['events'] if e['kind']=='virtual_replaced']
        missing, = [e for e in state['events'] if e['kind']=='virtual_replacement_unavailable']
        self.assertEqual(assigned['target_car_id'],103)
        self.assertEqual(missing['reason'],'no_available_reserve')
        self.assertNotEqual(assigned['job_id'],missing['job_id'])
