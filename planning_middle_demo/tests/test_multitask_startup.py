from copy import deepcopy
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from behavior_runtime import BehaviorRunner
from behaviors import AssaultBehavior, KeepBehavior
from city_nav import NavMap
from motion_contract import envelope
from interop.benchmark_scenarios import _complex_tasks
from interop.message import parse_message
from interop.random_tasks import task_reachability
from interop.routing import Router, _BLOCKED_CACHE, _GRID_CACHE, _mark_edge_row
from interop.scheduler import Planner
from interop.platform_profiles import motion_spec_for
from tests.test_interop import formation, message, point_task
from traffic_contract import Traffic, TrafficConflict


class MultitaskStartupTests(unittest.TestCase):
    def test_single_task_presets_reserve_ground_turn_clearance(self):
        import workbench_server as server
        for key in ('interop_hold', 'interop_containment', 'interop_asl', 'interop_patrol'):
            with self.subTest(preset=key):
                raw, units = server.interop_inputs_for(key)
                scene = parse_message(raw, units)
                self.assertTrue(scene.meta['ground_turn_clearance'])
                actor = next(p for p in scene.platforms if p.platform_class=='TANK')
                self.assertGreaterEqual(Router(scene, []).profile_router(actor).margin_m,
                                        envelope(actor)['footprint_radius_m'])

    def test_small_distant_station_update_skips_discarded_global_plan(self):
        from behavior_runtime import AgentState
        runner = BehaviorRunner.__new__(BehaviorRunner)
        runner.enforce_profiles = True
        runner.continuous = False
        runner.time = 20
        runner.dynamic_replan_interval_s = 1
        runner.behavior = SimpleNamespace(kind='keep', set_effective_target=lambda *args: None)
        runner.nav = SimpleNamespace(route_router=SimpleNamespace(
            profile_segment_free=lambda *args: True))
        actor = AgentState('a', 0, 0, kind='UGV', speed=5,
            path=[[0,0],[1000,0]], target=[1000,0])
        actor.follow = SimpleNamespace(done=False)
        actor.arrive_tol = 3
        actor.last_route_plan_t = 0
        with patch.object(runner, '_safe_air_target', side_effect=lambda a,t: t), \
             patch.object(runner, '_safe_motion_target', side_effect=lambda a,t: t), \
             patch.object(runner, '_reuse_ground_route', side_effect=AssertionError('replanned')), \
             patch.object(runner, '_plan_leg', side_effect=AssertionError('replanned')):
            runner._set_target(actor, [1001,0])
        self.assertEqual(actor.target, [1001,0])
        self.assertEqual(actor.path, [[0,0],[1000,0]])

    def test_workbench_turn_clearance_reserves_the_rotating_body(self):
        import workbench_server as server
        raw, units = server.interop_inputs_for('interop_bench_multitask')
        scene = parse_message(raw, units)
        self.assertTrue(scene.meta['ground_turn_clearance'])
        actor = next(p for p in scene.platforms if p.platform_class == 'UGV')
        free = Router(scene, []).profile_router(actor)
        self.assertGreaterEqual(free.margin_m, envelope(actor)['footprint_radius_m'])
        scene.meta.pop('ground_turn_clearance')
        legacy = Router(scene, []).profile_router(actor)
        self.assertGreater(free.margin_m, legacy.margin_m)
        self.assertNotIn('ground_turn_clearance',
                         server._BENCHMARK_SUITE['interop_bench_multitask'].formation['meta'])

    def test_hold_withdrawal_spacing_uses_tank_envelopes(self):
        behavior=KeepBehavior(dict(job_id='hold',pos=[0,0]),
            NavMap((-200,-200,200,200),[]), ['a','b'],
            dict(positions=[dict(id='post',point=[0,0],min_units=1)]))
        behavior.withdraw_target=[0,0]
        first=behavior._withdraw_ground_slot('a','TANK',(0,0),[0,0],[],55)
        second=behavior._withdraw_ground_slot('b','TANK',(12,0),[0,0],[(first,'TANK')],55)
        import math
        self.assertGreater(math.dist(first,second),2*envelope('TANK')['footprint_radius_m']+.7)

    def test_assault_withdrawal_seats_fit_tank_bodies_after_caps_arrive(self):
        behavior=AssaultBehavior(dict(job_id='assault',pos=[0,0]),
            NavMap((-200,-200,200,200),[]), ['scout','a','b','c','d','assessor'],
            dict(scout_pid='scout',assessor_pid='assessor',withdraw=True,
                 withdraw_point=[50,50],withdraw_ring=7))
        behavior.set_platform_caps({pid:dict(kind='TANK',can_climb=False)
                                    for pid in behavior.pids})
        radius=envelope('TANK')['footprint_radius_m']
        targets=behavior.withdraw_targets
        import math
        self.assertTrue(all(math.dist(first,second)>2*radius+.7
                            for index,first in enumerate(targets)
                            for second in targets[:index]))

    def test_candidate_pool_does_not_lock_out_idle_platforms_for_busy_neighbours(self):
        units = formation(constraints=[])
        prototype = units['formation']['units'][0]
        units['formation']['units'] = [dict(deepcopy(prototype), unit_id='U%d'%index,
            robot_id=index, position=[index*10,0]) for index in range(1,9)]
        task = point_task(target=dict(point=[0,0]), min_units=2,max_units=2,
                          params=dict(slots=2,duration_s=10))
        planner = Planner(parse_message(message([task]), units))
        for platform in planner.scenario.platforms[:2]:
            planner.states[platform.unit_id].free_s = 1000
        pools = planner._group_candidate_columns(planner.subtasks, planner.scenario.platforms)
        self.assertTrue(all(0 not in row and 1 not in row for row in pools))

    def test_hold_withdrawal_moves_with_benchmark_key_point(self):
        hold = next(task for task in _complex_tasks() if task['task_type'] == 'T-HLD')
        self.assertEqual(hold['params']['withdraw']['route'], [[140.0, 10.0], [140.0, 95.0]])
        self.assertEqual(hold['params']['withdraw']['deadline_s'], 45)

    def test_threat_changes_reuse_obstacles_but_recompute_risk(self):
        scene = parse_message(message(), formation())
        scene.meta['grid_bounds_m'] = [-60, -60, 60, 60]
        _BLOCKED_CACHE.clear()
        _GRID_CACHE.clear()
        with patch('interop.map_cache.read', return_value=None):
            first = Router(scene, [])
            original = bytes(first._scope_grid(False, None)[0])
            changed = deepcopy(scene)
            changed.constraints.append(dict(type='threat', applies_to='ground',
                intensity=2, area=dict(polygon=[[-40,-40],[-30,-40],[-30,-30],[-40,-30]])))
            with patch('interop.routing._mark_edge_row', wraps=_mark_edge_row) as mark:
                mark.__code__ = _mark_edge_row.__code__
                second = Router(changed, [], risk_weight=1)
                actual, risk, _ = second._scope_grid(False, None)
                self.assertEqual(mark.call_count, 0)
            self.assertEqual(original, bytes(actual))
            self.assertTrue(risk)
            polygon = changed.constraints[0]['area']['polygon']
            polygon[0] = (polygon[0][0] + 2, polygon[0][1])
            third = Router(changed, [])
            self.assertNotEqual(bytes(third._scope_grid(False, None)[0]), original)

    def test_loop_connectivity_rejects_a_wall_between_clear_patrol_seats(self):
        units = formation(constraints=[])
        units['formation']['units'] = units['formation']['units'][:1]
        units['formation']['units'][0]['position'] = [-40, 0]
        units['meta']['grid_bounds_m'] = [-100, -100, 100, 100]
        task = point_task(target=dict(patrol_area=[[-60,-40],[60,-40],[60,40],[-60,40]]),
                          params=dict(duration_s=20, follow_boundary=True))
        scene = parse_message(message([task]), units)
        self.assertTrue(task_reachability(scene)(task))
        units['constraints'] = [dict(type='no_go', area=dict(
            polygon=[[-4,-110],[4,-110],[4,110],[-4,110]]))]
        scene = parse_message(message([task]), units)
        self.assertFalse(task_reachability(scene)(task))

    def test_placement_reachability_ignores_task_level_cross_area_gate(self):
        units = formation(constraints=[])
        units['formation']['units'] = units['formation']['units'][:1]
        units['formation']['units'][0]['position'] = [-40, 0]
        units['meta']['grid_bounds_m'] = [-100, -100, 100, 100]
        source = point_task(
            task_id='SOURCE', target=dict(point=[-60, 0]),
            params=dict(duration_s=5))
        patrol = point_task(
            task_id='PATROL',
            target=dict(patrol_area=[[-20, -20], [20, -20], [20, 20], [-20, 20]]),
            depends_on=['SOURCE'],
            params=dict(duration_s=20, follow_boundary=True))
        scene = parse_message(message([source, patrol]), units)
        self.assertTrue(task_reachability(scene)(patrol))

    def test_traffic_snapshots_reuse_profiles_and_keep_positions_independent(self):
        fleet = SimpleNamespace(platforms=dict(peer=dict(pos=(0,0), z=0, yaw=0,
            return_profile=dict(kind='UGV', speed=3, enforce_profiles=True,
                                motion=motion_spec_for('UGV')))))
        traffic = Traffic(fleet)
        first = traffic.subjects(0)
        fleet.platforms['peer']['pos'] = (10,0)
        with patch('interop.profile_configuration.json.dumps', side_effect=AssertionError('serialized profile')):
            second = traffic.subjects(1)
        self.assertEqual(first[0].x, 0)
        self.assertEqual(second[0].x, 10)

    def test_route_failure_deduplication_is_per_platform(self):
        runner = BehaviorRunner.__new__(BehaviorRunner)
        runner.time, runner._job, runner.events = 0, 'patrol', []
        for _ in range(10):
            for pid in ('first', 'second'):
                runner._log_route_failed(SimpleNamespace(pid=pid), (1,2), 'unreachable')
        self.assertEqual(len(runner.events), 2)

    def test_far_peer_filter_retains_already_committed_future_crossing(self):
        fleet = SimpleNamespace(platforms=dict(peer=dict(pos=(100,100), z=0, yaw=0,
            return_profile=dict(kind='UGV', speed=3, enforce_profiles=True))))
        traffic = Traffic(fleet)
        pose = (0,0,0,0)
        with patch('traffic_contract.separated', side_effect=AssertionError('distant check')):
            traffic.check('own', 'UGV', 0, .1, pose, pose)
        traffic.commit('peer', 0, 1, (0,-50,0,0), (0,50,0,0))
        with self.assertRaises(TrafficConflict):
            traffic.check('own', 'UGV', 0, .1, pose, pose)

    def test_map_bounds_stay_fixed_when_platform_positions_change(self):
        scene = parse_message(message(), formation())
        scene.meta['map_scene_bounds'] = [-100,-100,100,100]
        first = Router(scene, [])
        scene.platforms[0].position = (30,40)
        second = Router(scene, [])
        self.assertEqual((first.x0, first.y0, first.x1, first.y1),
                         (second.x0, second.y0, second.x1, second.y1))
        scene.meta['grid_bounds_m'] = [-50,-50,50,50]
        third = Router(scene, [])
        self.assertEqual(third.x0, -50)


if __name__ == '__main__':
    unittest.main()
