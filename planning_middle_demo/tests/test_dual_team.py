"""Double-sided local runs use shared motion with separate platform identities."""
from copy import deepcopy
import unittest

from interop.dual_team import prepare, check_deployment
from interop.message import parse_message
from interop.runtime import InteropPlanner, nav_from_scenario, to_v2_dict
from run_demo_v2 import simulate
from tests.test_interop import formation, message, point_task
from trajectory_v2 import build_replay_data


def inputs():
    frm = formation(constraints=[])
    frm['meta'].update(enforce_platform_profiles=True, enforce_air_turns=True,
                       map_scene_bounds=[-220, -220, 220, 220])
    frm['formation']['units'] = frm['formation']['units'][:1]
    frm['meta']['dual_team'] = dict(version=1, red_units=[
        dict(car_id=201, platform_class='UGV', position=[-48, 30], speed_mps=3,
             behavior='route', waypoints=[[-28, 30]]),
        dict(car_id=221, platform_class='TANK', position=[-48, 70], speed_mps=3,
             behavior='route', start_event=1, waypoints=[[-15, 70]]),
        dict(car_id=241, platform_class='QUAV', position=[-48, 115], speed_mps=5,
             altitude_m=50, behavior='route', waypoints=[[-10, 115]]),
        dict(car_id=231, platform_class='PLANE', position=[-140, -130], speed_mps=20,
             altitude_m=100, behavior='loop',
             waypoints=[[140, -130], [140, 170], [-140, 170], [-140, -130]]),
    ], events=[
        dict(source_car_id=101, target_car_id=201, effect='discover', at_s=1, job_id='T1'),
        dict(source_car_id=201, target_car_id=101, effect='miss', arrival_car_id=201, waypoint=1),
        dict(source_car_id=101, target_car_id=201, effect='hit', at_s=15),
        dict(source_car_id=101, target_car_id=201, effect='hit', at_s=17),
    ])
    return message(tasks=[point_task()]), frm


class DualTeamTests(unittest.TestCase):
    def test_identical_serials_keep_distinct_scene_ids_and_virtual_events(self):
        msg, frm = inputs()
        parsed = parse_message(msg, frm)
        spec = frm['meta']['dual_team']
        _, units, _ = prepare(spec, parsed.platforms, parsed.meta, parsed.task_map, 45)
        check_deployment(parsed.platforms, units, parsed.meta, parsed.constraints)
        data = to_v2_dict(parsed, msg, frm)
        report, trace = simulate(data, motion='real', avoid=True, behavior=True,
            planner=InteropPlanner(parsed, data=data), nav=nav_from_scenario(parsed), max_ticks=45)
        self.assertEqual([p['robot_no'] for p in report['platforms']], [1])
        dual = report['dual_team']
        self.assertEqual({p['car_id'] for p in dual['platforms']}, {101,201,221,231,241})
        self.assertFalse(dual['pending_event_ids'])
        kinds = [row['kind'] for row in dual['events']]
        for kind in ('virtual_discovered','virtual_miss','virtual_route_started','virtual_disabled'):
            self.assertEqual(kinds.count(kind), 1)
        self.assertEqual(kinds.count('virtual_hit'), 2)
        replay = build_replay_data(data, report, trace)
        by_car = {w['car_id']:w for w in replay['workers']}
        self.assertEqual(by_car[101]['pid'], 'rover_01')
        self.assertEqual(by_car[201]['pid'], 'red:201')
        self.assertLessEqual(by_car[201]['samples'][-1]['t'], 17)
        for cid in (201, 221, 231, 241):
            self.assertGreater(by_car[cid]['distance'], 1., cid)
        self.assertTrue(any(row['kind'] == 'virtual_disabled' for row in replay['events']))

    def test_limits_and_references_are_checked_in_both_directions(self):
        msg, frm = inputs()
        parsed = parse_message(msg, frm)
        spec = frm['meta']['dual_team']
        with self.assertRaisesRegex(ValueError, '蓝方.*15'):
            prepare(spec, parsed.platforms*16, parsed.meta, parsed.task_map, 45)
        sixteen = dict(version=1, red_units=[
            dict(car_id=201+i, platform_class='UGV', position=[60, 15*(i-8)])
            for i in range(16)])
        self.assertEqual(len(prepare(sixteen, parsed.platforms, parsed.meta, parsed.task_map, 45)[1]),16)
        for bad in (101, 221):
            wrong = deepcopy(spec)
            wrong['red_units'][0]['car_id'] = bad
            with self.assertRaisesRegex(ValueError, '红方.*编号'):
                prepare(wrong, parsed.platforms, parsed.meta, parsed.task_map, 45)
        wrong = deepcopy(spec)
        wrong['events'][0]['source_car_id'] = 221
        with self.assertRaisesRegex(ValueError, '不同阵营'):
            prepare(wrong, parsed.platforms, parsed.meta, parsed.task_map, 45)

    def test_fifteen_platforms_per_side_are_valid(self):
        msg, frm = inputs()
        base = frm['formation']['units'][0]
        frm['formation']['units'] = [
            dict(base, unit_id=f'U{i}', robot_id=i, position=[0, 15*(i-8)])
            for i in range(1, 16)]
        parsed = parse_message(msg, frm)
        spec = dict(version=1, red_units=[
            dict(car_id=200+i, platform_class='UGV', position=[60, 15*(i-8)])
            for i in range(1, 16)])
        _, red, _ = prepare(spec, parsed.platforms, parsed.meta, parsed.task_map, 45)
        check_deployment(parsed.platforms, red, parsed.meta, parsed.constraints)
        self.assertEqual(len(red), 15)
        self.assertEqual(200+red[13].robot_id, 214)

    def test_cross_team_overlap_is_rejected_before_motion(self):
        msg, frm = inputs()
        parsed = parse_message(msg, frm)
        spec = frm['meta']['dual_team']
        spec['red_units'][0]['position'] = [0, 0]
        _, red, _ = prepare(spec, parsed.platforms, parsed.meta, parsed.task_map, 45)
        with self.assertRaisesRegex(ValueError, '101 和 201.*净空'):
            check_deployment(parsed.platforms, red, parsed.meta, parsed.constraints)
