"""Placement excludes parked platforms; local routes match movement geometry."""
from copy import deepcopy
import math
import unittest
from unittest.mock import patch

import workbench_server as backend
from desktop_workflow import validate_draft
from interop.random_tasks import (_task_box, _box_gap, initial_position_box,
                                  randomize_message)
from interop.message import parse_message
from interop.runtime import nav_from_scenario
from tests.test_interop import message, formation, point_task
from behavior_runtime import BehaviorRunner
from behaviors import Behavior


class SpawnPlacementTests(unittest.TestCase):
    def test_random_areas_and_threats_exclude_entire_parked_fleet(self):
        for map_id in ('residential', 'downtown', 'mixed'):
            for seed in (1, 12345, 98765):
                with self.subTest(map=map_id, seed=seed):
                    msg, units = backend.interop_inputs_for('interop_recon')
                    original = deepcopy((msg, units))
                    draft, _ = validate_draft(backend, dict(
                        request=dict(scenario='interop_recon',map_id=map_id,
                                     task_seed=seed,reseed_on_run=False),
                        message=msg,formation=units))
                    points = [u['position'] for u in draft['formation']['formation']['units']]
                    points = [(p['x'], p['y']) if isinstance(p,dict) else p for p in points]
                    box = initial_position_box(points)
                    for task in draft['message']['tasks']:
                        self.assertGreaterEqual(_box_gap(_task_box(task), box), 20)
                    from interop.random_tasks import _box
                    for zone in draft['formation']['constraints']:
                        if zone['type']=='threat':
                            self.assertGreaterEqual(_box_gap(_box(zone['area']['polygon']),box),20)
                    self.assertEqual((msg, units), original)

    def test_editor_recommendation_also_excludes_initial_footprint(self):
        from workbench_patrol_editor import _recommendations, _obstacles
        msg,units=backend.interop_inputs_for('interop_containment')
        from interop.urban_maps import apply_map_to_formation
        units,_=apply_map_to_formation(units,'mixed')
        scene=parse_message(msg,units);task=scene.tasks[0]
        choices=_recommendations(task,scene,scene.tasks,_obstacles(scene))
        self.assertTrue(choices)
        initial=initial_position_box([p.position for p in scene.platforms])
        for _,candidate,*_ in choices:
            self.assertGreaterEqual(_box_gap(_task_box(dict(task_type=candidate.task_type,
                target=candidate.target,params=candidate.params)),initial),20)

    def test_no_valid_candidate_must_not_fall_back_into_spawn(self):
        task=dict(task_id='region',task_type='T-RCN',target={'area':[[0,0],[4,0],[4,4],[0,4]]})
        with patch('interop.random_tasks._candidate_nodes',return_value=([(0,0)],[],[-200,-200,200,200])):
            with self.assertRaisesRegex(ValueError,'无法'):
                randomize_message({'tasks':[task]},'residential',1,start_positions=[(0,0)])


class AirBoundaryConsistencyTests(unittest.TestCase):
    def make_runner(self, applies='all', height=20, kind='QUAV', speed=6,
                    target_x=25):
        hazard=dict(constraint_id='REGION',type='threat',applies_to=applies,
                    intensity=.7,area={'polygon':[[5,-8],[15,-8],[15,8],[5,8]]})
        scene=parse_message(message(tasks=[point_task(target={'point':[target_x,0]})]),
                            formation(constraints=[hazard]))
        # Wide enough for the fixed-wing holding orbit used below.
        nav=nav_from_scenario(scene,avoid_threats=False,margin=200)
        class Idle(Behavior):
            def step(self,poses,t,dt):return dict(targets={},done=False,phase='navigation')
        behavior=Idle(dict(job_id='nav',pos=[target_x,0]),nav,['air'])
        runner=BehaviorRunner(nav,behavior,{'air':(0,0,0)},speeds={'air':speed},
            caps={'air':dict(kind=kind,can_climb=True,start_z=height)})
        return runner,scene

    def test_zero_risk_global_leg_does_not_deadlock_at_boundary(self):
        runner,scene=self.make_runner();agent=runner.agents['air']
        runner._set_target(agent,[25,0],planned_route=dict(path=[[0,0],[25,0]],
            length=25,straight_length=25,straight_line_ok=True,min_clearance=0))
        self.assertGreater(len(agent.path),2)
        boundary=runner.nav.air_threat_map
        self.assertTrue(all(boundary.segment_free(a,b) for a,b in zip(agent.path,agent.path[1:])))
        still=0;longest=0
        for i in range(1000):
            previous=(agent.x,agent.y);runner._advance_air(agent)
            still=still+1 if math.dist(previous,(agent.x,agent.y))<1e-7 else 0
            longest=max(longest,still)
            self.assertTrue(boundary.segment_free(previous,(agent.x,agent.y)))
            if agent.follow.done:break
        self.assertTrue(agent.follow.done)
        self.assertLess(longest,100)
        self.assertLess(math.dist((agent.x,agent.y),(25,0)),.5)
        self.assertEqual(scene.constraints[0]['type'],'threat')

    def test_ground_only_region_does_not_block_high_aircraft(self):
        runner,_=self.make_runner(applies='ground',height=60)
        plan=runner._plan_air_leg(runner.agents['air'],[25,0])
        self.assertEqual(len(plan['path']),2)

    def test_distant_holding_circle_uses_an_approach_before_orbit(self):
        runner,_=self.make_runner(height=300,kind='PLANE',speed=45)
        agent=runner.agents['air']
        # This case exercises the approach geometry, not altitude/turn
        # certification; keep the pre-profile behaviour explicit.
        runner.enforce_profiles=False
        runner.strict_flight=False
        runner.behavior.step=lambda poses,t,dt:dict(targets={'air':[25,0]},
            loiter_radius={'air':3},done=False,phase='station')
        runner._set_air_loiter(agent,[25,0],3)
        self.assertIsNone(agent.loiter)
        self.assertGreater(len(agent.path),2)
        positions=[]
        for _ in range(100):
            runner.step();positions.append((agent.x,agent.y))
        self.assertIsNotNone(agent.loiter)
        self.assertGreater(max(p[0] for p in positions),20)
        boundary=runner.nav.air_threat_map
        self.assertTrue(all(boundary.segment_free(a,b) for a,b in zip(positions,positions[1:])))

    def test_safety_route_keeps_altitude_scoped_buildings(self):
        from dataclasses import replace
        runner,scene=self.make_runner()
        building=dict(constraint_id='BUILDING',type='no_go',applies_to='all',height_m=9,
            area={'polygon':[[-35,-4],[-25,-4],[-25,4],[-35,4]]})
        # A separate leg crosses only a low building, away from the air region.
        nav=nav_from_scenario(replace(scene,constraints=scene.constraints+[building]))
        route=nav.air_motion_router.route((-40,0),(-20,0),is_air=True,altitude_m=60)
        self.assertEqual(len(route.path),2)

    def test_height_aware_motion_guard_blocks_low_building_crossing(self):
        building=dict(constraint_id='BUILDING',type='no_go',applies_to='all',
            height_m=12,area={'polygon':[[-55,-4],[-45,-4],[-45,4],[-55,4]]})
        scene=parse_message(message(tasks=[point_task(target={'point':[25,0]})]),
                            formation(constraints=[building]))
        nav=nav_from_scenario(scene,avoid_threats=False)
        class Idle(Behavior):
            def step(self,poses,t,dt):
                return dict(targets={},done=False,phase='navigation')
        low=BehaviorRunner(nav,Idle(dict(job_id='nav',pos=[0,0]),nav,['air']),
            {'air':(-60,0,0)},speeds={'air':6},
            caps={'air':dict(kind='QUAV',can_climb=True,start_z=10)})
        high=BehaviorRunner(nav,Idle(dict(job_id='nav',pos=[0,0]),nav,['air']),
            {'air':(-60,0,0)},speeds={'air':6},
            caps={'air':dict(kind='QUAV',can_climb=True,start_z=20)})
        segment=((-60,0),(-40,0))
        self.assertFalse(low._air_segment_clear(low.agents['air'],*segment))
        self.assertTrue(high._air_segment_clear(high.agents['air'],*segment))

if __name__=='__main__':unittest.main()
