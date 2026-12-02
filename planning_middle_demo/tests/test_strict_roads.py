import copy
import math
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from interop.geometry import point_in_polygon
from interop.message import parse_message
from interop.model import Subtask
from interop.road_surface import RoadSurface,road_surface
from interop.routing import Router,NoRouteError


def rectangle(left,bottom,right,top):
    return [[left,bottom],[right,bottom],[right,top],[left,top]]


def inputs(mode='strict'):
    roads=[rectangle(-90,-20,20,20),rectangle(-20,-20,20,90)]
    formation=dict(formation=dict(units=[dict(unit_id='ground',robot_id=1,platform_class='UGV',
        position=[-60,0],speed_mps=3,endurance_s=1800,capabilities={'PTL':2},status='READY')]),
        constraints=[],meta=dict(enforce_platform_profiles=True,enforce_air_turns=True,
            motion_model='acceleration_limited',ground_road_mode=mode,ground_road_polygons=roads,
            cell_size_m=1,grid_cell_m=1,grid_bounds_m=[-100,-100,100,100],map_scene_bounds=[-100,-100,100,100]))
    message=dict(schema_version='0.3',message_id='roads',source='UPPER',issued_at='2026-11-23T00:00:00Z',
        tasks=[dict(task_id='patrol',task_type='T-PTL',target=dict(patrol_area=rectangle(-5,35,5,55)),
            priority=1,window=dict(start_s=0,end_s=600),required_capabilities={'PTL':1},min_units=1,max_units=1,
            params=dict(duration_s=60,cycles=1,follow_boundary=True))])
    return message,formation


class StrictRoadTests(unittest.TestCase):
    def scene(self,mode='strict'):
        return parse_message(*inputs(mode))

    def test_union_is_eroded_after_triangle_seams_are_removed(self):
        triangle_surface=RoadSurface([[[-30,-20],[30,-20],[30,20]],[[-30,-20],[30,20],[-30,20]]])
        rectangle_surface=RoadSurface([rectangle(-30,-20,30,20)])
        first=triangle_surface.blocked([-40,-30,40,30],1,81,61,3)
        second=rectangle_surface.blocked([-40,-30,40,30],1,81,61,3)
        self.assertEqual(first,second)
        self.assertEqual(first[30*81+40],0)

    def test_routes_detour_inside_roads_and_offroad_endpoints_are_rejected(self):
        scene=self.scene();platform=scene.platforms[0];router=Router(scene,[])
        route=router.route((-60,0),(0,55),platform=platform)
        self.assertGreater(len(route.path),2)
        self.assertGreater(route.length_m,math.dist((-60,0),(0,55)))
        for start,end in zip(route.path,route.path[1:]):
            self.assertTrue(router.profile_segment_free(start,end,platform))
        self.assertFalse(router.profile_segment_free((-60,0),(0,55),platform))
        with self.assertRaisesRegex(NoRouteError,'ground_road_only'):
            router.route((-60,0),(-60,60),platform=platform)
        with self.assertRaisesRegex(NoRouteError,'ground_road_only'):
            router.route((-60,60),(0,55),platform=platform)

    def test_air_and_free_mode_do_not_inherit_the_road_mask(self):
        scene=self.scene();router=Router(scene,[])
        self.assertFalse(router.point_free((-60,60)))
        self.assertTrue(router.point_free((-60,60),is_air=True,altitude_m=60))
        free=Router(self.scene('free'),[])
        self.assertTrue(free.point_free((-60,60)))
        self.assertEqual(len(free.route((-60,0),(0,55),platform=scene.platforms[0]).path),2)
        self.assertFalse(router.point_free((-60,60)))

    def test_vehicle_clearance_and_disconnected_roads_fail_closed(self):
        message,formation=inputs()
        formation['meta']['ground_road_polygons']=[rectangle(-90,-5,90,5)]
        scene=parse_message(message,formation);router=Router(scene,[])
        self.assertTrue(router.profile_segment_free((-50,0),(50,0),'UGV'))
        self.assertFalse(router.profile_segment_free((-50,0),(50,0),'TANK'))
        formation['meta']['obstacle_inflation_m']={'UGV':2.133,'TANK':6.772}
        inflated=Router(parse_message(message,formation),[])
        self.assertTrue(inflated.profile_segment_free((-50,0),(50,0),'UGV'))
        self.assertFalse(inflated.profile_segment_free((-50,0),(50,0),'TANK'))
        formation['meta']['ground_road_polygons']=[rectangle(-90,-20,-20,20),rectangle(20,-20,90,20)]
        scene=parse_message(message,formation);router=Router(scene,[])
        with self.assertRaises(NoRouteError):router.route((-50,0),(50,0),platform=scene.platforms[0])
        with self.assertRaises(ValueError):road_surface(dict(ground_road_mode='strict'))

    def test_new_ground_deployment_is_explicit_and_repeat_validation_does_not_move(self):
        from interop.road_deployment import deploy_ground_roads
        _,formation=inputs();formation['formation']['units'][0]['position']=[-60,60]
        original=copy.deepcopy(formation)
        geometry=dict(bounds=[-100,-100,100,100],roads=[dict(polygon=polygon) for polygon in formation['meta']['ground_road_polygons']])
        with self.assertRaisesRegex(ValueError,'初始位置'):
            deploy_ground_roads(copy.deepcopy(formation),geometry,reposition=False)
        deployed=deploy_ground_roads(copy.deepcopy(formation),geometry,reposition=True)
        self.assertTrue(deployed['meta']['ground_road_deployment']['changes'])
        self.assertEqual(deployed,deploy_ground_roads(copy.deepcopy(deployed),geometry,reposition=False))
        self.assertEqual(formation,original)

    def test_ground_seats_are_projected_to_distinct_clear_road_points(self):
        from interop.ground_targets import project_ground_targets
        narrow=rectangle(-20,-3,20,3)
        wide=rectangle(-60,8,60,32)
        meta=dict(
            ground_road_mode='strict',
            ground_road_polygons=[narrow,wide],
            map_id='synthetic',
            grid_cell_m=1,
            grid_bounds_m=[-100,-100,100,100],
            ground_target_search_radius_m=100,
        )
        scenario=SimpleNamespace(meta=meta,constraints=[],platform_map={})
        slots=[]
        for index in range(2):
            slots.append(Subtask(
                subtask_id='H-S%d' % index,
                parent_task_id='H',
                index=index,
                task_type='T-HLD',
                target={'point':[0.0,0.0]},
                required_capabilities={'HLD':2},
                duration_s=60.0,
                window_start_s=0.0,
                window_end_s=300.0,
                priority=1,
                pinned_class='TANK',
            ))
        nodes=[(-20.0,20.0),(0.0,20.0),(20.0,20.0),(-40.0,20.0)]
        with patch(
            'interop.random_tasks._candidate_nodes',
            return_value=(nodes,[],[-100.0,-100.0,100.0,100.0]),
        ):
            project_ground_targets(scenario,slots)
        targets=[tuple(slot.target['point']) for slot in slots]
        self.assertGreaterEqual(math.dist(*targets),13.5)
        self.assertTrue(all(point_in_polygon(point,wide) for point in targets))
        self.assertTrue(all(not point_in_polygon(point,narrow) for point in targets))
        projection=scenario.meta["ground_target_projection"]
        self.assertEqual(projection["H-S0"]["parent_task_id"],"H")
        self.assertIn("role",projection["H-S0"])

    def test_ground_seat_projection_rejects_a_disconnected_road_component(self):
        message,formation=inputs()
        formation["formation"]["units"][0]["position"]=[-60,0]
        formation["meta"]["ground_road_polygons"]=[
            rectangle(-90,-20,-30,20),
            rectangle(30,-20,90,20),
        ]
        formation["meta"]["map_id"]="disconnected-road-test"
        formation["meta"]["ground_target_search_radius_m"]=100
        message["tasks"]=[dict(
            task_id="H",
            task_type="T-HLD",
            priority=1,
            target=dict(key_point=[60,0]),
            window=dict(start_s=0,end_s=300),
            required_capabilities={"HLD":2},
            min_units=1,
            max_units=1,
            params=dict(
                positions=[dict(
                    id="P1",
                    point=[60,0],
                    facing_deg=90,
                    min_units=1,
                )],
                roles={"post":1,"reserve":0,"support":0,"relay":0,"air":0},
                hold_duration_s=10,
                platform_mix={"mode":"balanced","classes":["UGV"]},
            ),
        )]
        scene=parse_message(message,formation)
        nodes=[
            (60.0,0.0),(30.0,0.0),
            (-30.0,0.0),(-40.0,0.0),(-50.0,0.0),(-60.0,0.0),
        ]
        with patch(
            "interop.random_tasks._candidate_nodes",
            return_value=(nodes,[],[-100.0,-100.0,100.0,100.0]),
        ):
            from interop.templates import decompose
            slots=decompose(scene)
        target=tuple(slots[0].target["point"])
        self.assertLess(target[0],0.0)
        router=Router(scene,slots)
        platform=scene.platforms[0]
        self.assertTrue(router.connected_points(
            (-60.0,0.0),
            target,
            platform,
        ))
        record=scene.meta["ground_target_projection"]["H-S1"]
        self.assertEqual(record["reachability"],["ground"])

    def test_ground_seat_projection_honors_the_pinned_platform(self):
        message,formation=inputs()
        left=formation["formation"]["units"][0]
        left.update(unit_id="left",robot_id=1,position=[-60,0])
        right=copy.deepcopy(left)
        right.update(unit_id="right",robot_id=2,position=[60,0])
        formation["formation"]["units"]=[left,right]
        formation["meta"]["map_id"]="pinned-road-component-test"
        formation["meta"]["ground_road_polygons"]=[
            rectangle(-90,-20,-30,20),
            rectangle(30,-20,90,20),
        ]
        formation["meta"]["ground_target_search_radius_m"]=200
        message["tasks"]=[dict(
            task_id="H",
            task_type="T-HLD",
            priority=1,
            target=dict(key_point=[-60,0]),
            window=dict(start_s=0,end_s=300),
            required_capabilities={"HLD":2},
            min_units=1,
            max_units=1,
            params=dict(
                positions=[dict(
                    id="P1",
                    point=[-60,0],
                    facing_deg=90,
                    min_units=1,
                )],
                roles={"post":1,"reserve":0,"support":0,"relay":0,"air":0},
                hold_duration_s=10,
                platform_mix={"mode":"balanced","classes":["UGV"]},
                _slot_units={"post:P1/1":"right"},
            ),
        )]
        scene=parse_message(message,formation)
        nodes=[(-60.0,0.0),(-30.0,0.0),(30.0,0.0),(60.0,0.0)]
        with patch(
            "interop.random_tasks._candidate_nodes",
            return_value=(nodes,[],[-100.0,-100.0,100.0,100.0]),
        ):
            from interop.templates import decompose
            slots=decompose(scene)
        target=tuple(slots[0].target["point"])
        record=scene.meta["ground_target_projection"]["H-S1"]
        platform=scene.platform_map["right"]
        self.assertEqual(slots[0].pinned_unit,"right")
        self.assertEqual(record["pinned_unit"],"right")
        self.assertEqual(record["reachability"],["right"])
        self.assertGreater(target[0],0.0)
        router=Router(scene,slots)
        self.assertTrue(router.connected_points(
            tuple(platform.position),
            target,
            platform,
        ))

    def test_runtime_ground_target_keeps_body_and_traffic_margin(self):
        from interop.ground_targets import (
            TRAFFIC_SEPARATION_MARGIN_M,
            project_runtime_ground_target,
        )
        from interop.platform_profiles import envelope_for
        message,formation=inputs()
        formation['meta']['map_id']='synthetic-runtime'
        scene=parse_message(message,formation)
        router=Router(scene,[])
        nodes=[(0.0,0.0),(0.0,20.0),(0.0,40.0),(0.0,55.0)]
        with patch(
            'interop.random_tasks._candidate_nodes',
            return_value=(nodes,[],[-100.0,-100.0,100.0,100.0]),
        ):
            target=project_runtime_ground_target(
                router,
                'TANK',
                [0.0,5.0],
                used=[([0.0,20.0],'TANK')],
            )
        self.assertTrue(router.profile_segment_free(
            target,target,'TANK',0.0,0.0
        ))
        self.assertGreaterEqual(
            math.dist(target,[0.0,20.0]),
            2*envelope_for('TANK')['footprint_radius_m']
            +TRAFFIC_SEPARATION_MARGIN_M,
        )

    def test_hld_withdrawal_generates_distinct_road_queue_slots(self):
        from behaviors import KeepBehavior
        from interop.runtime import nav_from_scenario
        message,formation=inputs()
        formation['meta']['map_id']='synthetic-withdraw'
        scene=parse_message(message,formation)
        nav=nav_from_scenario(scene)
        behavior=object.__new__(KeepBehavior)
        behavior.nav=nav
        behavior.platform_caps={
            'g1':{'kind':'UGV'},'g2':{'kind':'UGV'}
        }
        behavior.params={}
        behavior.metrics={}
        behavior.withdraw_points={}
        behavior.withdraw_kinds={}
        behavior.withdraw_target=[0.0,55.0]
        behavior._latest_poses={
            'g1':(-60.0,0.0),'g2':(-55.0,0.0)
        }
        nodes=[
            (-40.0,0.0),(-20.0,0.0),(0.0,0.0),
            (0.0,20.0),(0.0,40.0),(0.0,55.0),
        ]
        with patch(
            'interop.random_tasks._candidate_nodes',
            return_value=(nodes,[],[-100.0,-100.0,100.0,100.0]),
        ):
            first=behavior._withdraw_point('g1')
            second=behavior._withdraw_point('g2')
        self.assertTrue(all(nav.route_router.profile_segment_free(
            point,point,'UGV',0.0,0.0
        ) for point in (first,second)))
        self.assertGreaterEqual(math.dist(first,second),6.0)
        self.assertEqual(
            behavior.metrics['runtime_ground_projection']['g1'][
                'platform_class'
            ],
            'UGV',
        )

    def test_assault_runtime_queue_projects_ground_platforms_to_road(self):
        from behaviors import AssaultBehavior
        from interop.runtime import nav_from_scenario
        from interop.platform_profiles import envelope_for
        message,formation=inputs()
        formation['meta']['map_id']='synthetic-assault-queue'
        scene=parse_message(message,formation)
        nav=nav_from_scenario(scene)
        behavior=AssaultBehavior(
            dict(job_id='A',type='assault',pos=[0.0,55.0]),
            nav,
            ['g1','g2'],
            dict(
                staging_center=[0.0,35.0],
                staging_radius=6.0,
                objective_radius=12.0,
                scout_pid=None,
                assessor_pid=None,
            ),
        )
        behavior.set_platform_caps({
            'g1':{'kind':'UGV'},'g2':{'kind':'UGV'}
        })
        behavior._poses={
            'g1':(-60.0,0.0,0.0),
            'g2':(-50.0,0.0,0.0),
        }
        behavior._latest_poses={
            'g1':(-60.0,0.0),'g2':(-50.0,0.0)
        }
        nodes=[(0.0,0.0),(0.0,20.0),(0.0,40.0),(0.0,55.0)]
        with patch(
            'interop.random_tasks._candidate_nodes',
            return_value=(nodes,[],[-100.0,-100.0,100.0,100.0]),
        ):
            targets=behavior._assault_ground_targets(
                behavior.staging,'staging'
            )
        self.assertEqual(set(targets),{'g1','g2'})
        self.assertTrue(all(nav.route_router.profile_segment_free(
            point,point,'UGV',0.0,0.0
        ) for point in targets.values()))
        self.assertGreaterEqual(
            math.dist(targets['g1'],targets['g2']),
            2*envelope_for('UGV')['footprint_radius_m']+2.5,
        )
        self.assertEqual(
            targets,
            behavior._assault_ground_targets(behavior.staging,'staging'),
        )

    def test_assault_release_order_uses_route_depth_not_eta(self):
        from behaviors import AssaultBehavior
        from interop.runtime import nav_from_scenario

        message, formation = inputs()
        formation['meta']['map_id'] = 'synthetic-assault-release'
        scene = parse_message(message, formation)
        behavior = AssaultBehavior(
            dict(job_id='A', type='assault', pos=[0.0, 55.0]),
            nav_from_scenario(scene),
            ['slow', 'fast'],
            dict(
                staging_center=[0.0, 35.0],
                objective_radius=12.0,
                scout_pid=None,
                assessor_pid=None,
            ),
        )
        behavior.set_platform_caps({
            'slow': {'kind': 'UGV'},
            'fast': {'kind': 'TANK'},
        })
        behavior.speeds = {'slow': 3.0, 'fast': 10.0}
        behavior._assault_target = lambda pid, points, phase: (
            [0.0, 20.0] if phase == 'staging'
            else ([10.0, 55.0] if pid == 'fast' else [0.0, 55.0])
        )

        with patch.object(
            behavior.nav,
            'plan',
            side_effect=lambda start, goal: {
                'length': 100.0 if tuple(start) == (0.0, 20.0)
                and tuple(goal) == (0.0, 55.0) else 200.0
            },
        ):
            behavior._schedule_release(50.0)

        self.assertEqual(
            behavior.metrics['ground_release_order'],
            ['fast', 'slow'],
        )
        self.assertEqual(behavior.release_at, {'fast': 50.0, 'slow': 62.0})
        self.assertEqual(
            behavior.metrics['release_route_length_m'],
            {'slow': 100.0, 'fast': 200.0},
        )

    def test_assault_withdrawal_projects_ground_platforms_to_road(self):
        from behaviors import AssaultBehavior
        from interop.platform_profiles import envelope_for
        from interop.runtime import nav_from_scenario

        message, formation = inputs()
        formation['meta']['map_id'] = 'synthetic-assault-withdraw'
        scene = parse_message(message, formation)
        nav = nav_from_scenario(scene)
        behavior = AssaultBehavior(
            dict(job_id='A', type='assault', pos=[0.0, 55.0]),
            nav,
            ['g1', 'g2'],
            dict(
                staging_center=[0.0, 35.0],
                objective_radius=12.0,
                scout_pid=None,
                assessor_pid=None,
                withdraw=True,
                withdraw_point=[0.0, 55.0],
                withdraw_ring=8.0,
            ),
        )
        behavior.set_platform_caps({
            'g1': {'kind': 'UGV'},
            'g2': {'kind': 'UGV'},
        })
        behavior._poses = {
            'g1': (0.0, 35.0, 0.0),
            'g2': (0.0, 40.0, 0.0),
        }
        behavior._latest_poses = {
            'g1': (0.0, 35.0),
            'g2': (0.0, 40.0),
        }
        nodes = [
            (0.0, 0.0), (0.0, 20.0), (0.0, 40.0),
            (0.0, 55.0), (0.0, 70.0),
        ]
        with patch(
            'interop.random_tasks._candidate_nodes',
            return_value=(nodes, [], [-100.0, -100.0, 100.0, 100.0]),
        ):
            targets = behavior._assault_ground_targets(
                behavior.withdraw_targets,
                'withdraw',
            )
        self.assertEqual(set(targets), {'g1', 'g2'})
        self.assertTrue(all(nav.route_router.profile_segment_free(
            point, point, 'UGV', 0.0, 0.0
        ) for point in targets.values()))
        self.assertGreaterEqual(
            math.dist(targets['g1'], targets['g2']),
            2 * envelope_for('UGV')['footprint_radius_m'] + 2.5,
        )

    def test_dense_ground_staging_completes_from_a_road_safe_zone(self):
        from behaviors import AssaultBehavior
        from interop.runtime import nav_from_scenario

        message,formation=inputs()
        formation['meta']['map_id']='synthetic-assault-zone'
        scene=parse_message(message,formation)
        nav=nav_from_scenario(scene)
        behavior=AssaultBehavior(
            dict(job_id='A',type='assault',pos=[0.0,55.0]),
            nav,
            ['g1','g2'],
            dict(
                staging_center=[0.0,35.0],
                staging_radius=6.0,
                staging_zone_margin_m=8.0,
                objective_radius=12.0,
                scout_pid=None,
                assessor_pid=None,
            ),
        )
        behavior.set_platform_caps({
            'g1':{'kind':'UGV'},'g2':{'kind':'UGV'}
        })
        targets={
            'g1':[0.0,15.0],
            'g2':[0.0,55.0],
        }
        self.assertFalse(behavior._staging_ready(
            {
                'g1':(-60.0,0.0,0.0),
                'g2':(0.0,15.0,0.0),
            },
            targets,
        ))
        self.assertIn('g2',behavior.staging_zone_arrivals)
        self.assertNotIn('g1',behavior.staging_zone_arrivals)

        self.assertTrue(behavior._staging_ready(
            {
                'g1':(0.0,10.0,0.0),
                'g2':(0.0,15.0,0.0),
            },
            targets,
        ))
        self.assertEqual(behavior.metrics['staging_zone_radius_m'],28.0)
        self.assertIn('g1',behavior.staging_zone_arrivals)
        self.assertEqual(behavior.waiting_pids,())

    def test_hld_behavior_uses_projected_ground_targets(self):
        from interop.runtime import _apply_hld_ground_projection
        task=SimpleNamespace(task_id="H")
        scenario=SimpleNamespace(meta={
            "ground_road_mode":"strict",
            "ground_target_projection":{
                "H-S1":dict(
                    parent_task_id="H",role="post:P2",
                    after=[12.0,8.0],
                ),
                "H-S2":dict(
                    parent_task_id="H",role="reserve:R1",
                    after=[-12.0,8.0],
                ),
            },
        })
        behavior={
            "positions":[
                dict(id="P1",point=[0.0,0.0]),
                dict(id="P2",point=[1.0,0.0]),
            ],
            "stations":{
                "reserve":[2.0,0.0],
                "reserve_slots":[[2.0,0.0]],
                "support":[],
                "relay":[0.0,0.0],
            },
        }
        _apply_hld_ground_projection(scenario,task,behavior)
        self.assertEqual(behavior["positions"][1]["point"],[12.0,8.0])
        self.assertEqual(behavior["stations"]["reserve_slots"][0],[-12.0,8.0])
        self.assertEqual(behavior["stations"]["reserve"],[-12.0,8.0])
        self.assertFalse(behavior["patrol_enabled"])

    def test_strict_asl_behavior_keeps_the_exact_ground_target(self):
        from interop.runtime import _asl_job
        task=SimpleNamespace(
            task_id="A",
            task_type="T-ASL",
            target={"point":[0.0,0.0]},
            params={},
            window_start_s=0.0,
            window_end_s=600.0,
            min_units=4,
        )
        scenario=SimpleNamespace(
            meta={"ground_road_mode":"strict"},
            platforms=[],
        )
        behavior=_asl_job(task,scenario)["_behavior"]
        self.assertEqual(behavior["loiter_radius_m"],0.0)

    def test_rejection_summary_keeps_the_pinned_class_failure(self):
        from interop.scheduler import Planner
        planner=object.__new__(Planner)
        planner.scenario=SimpleNamespace(platform_map={
            'plane':SimpleNamespace(platform_class='PLANE'),
            'tank':SimpleNamespace(platform_class='TANK'),
        })
        subtask=Subtask(
            subtask_id='H-S2',
            parent_task_id='H',
            index=2,
            task_type='T-HLD',
            target={'point':[0.0,0.0]},
            required_capabilities={'HLD':2},
            duration_s=60.0,
            window_start_s=0.0,
            window_end_s=300.0,
            priority=1,
            pinned_class='TANK',
        )
        reason,detail=planner._aggregate_rejections({
            'plane':('NO_CAPABILITY','能力不满足'),
            'tank':('NO_ROUTE','道路不可达'),
        },subtask)
        self.assertEqual(reason,'NO_ROUTE')
        self.assertIn('tank',detail)
        self.assertNotIn('plane',detail)

    def test_actual_patrol_and_return_stay_on_road_surfaces(self):
        from interop.runtime import InteropPlanner,to_v2_dict,nav_from_scenario
        from run_demo_v2 import simulate
        from interop.platform_profiles import envelope_for
        scene=self.scene();samples=[]
        def record(pid,now,dt,phase,before,after,command):samples.append((before,after))
        report,_=simulate(to_v2_dict(scene),'normal',600,behavior=True,
            planner=InteropPlanner(scene),nav=nav_from_scenario(scene),motion='real',
            before_tick=lambda core,fleet,now:setattr(fleet,'motion_recorder',record))
        self.assertTrue(report['all_succeeded'],report.get('jobs'))
        self.assertTrue(report['return_complete'],report.get('returns'))
        self.assertTrue(samples)
        radius=envelope_for('UGV')['footprint_radius_m']
        for _,after in samples:
            for index in range(16):
                angle=index*math.tau/16
                point=(after[0]+radius*math.cos(angle),after[1]+radius*math.sin(angle))
                self.assertTrue(any(point_in_polygon(point,polygon) for polygon in scene.meta['ground_road_polygons']),point)

    def test_request_validates_mode_and_legacy_default_stays_free(self):
        import workbench_server as server
        self.assertEqual(server.validate_config({})['ground_road_mode'],'free')
        self.assertEqual(server.validate_config(dict(ground_road_mode='strict'))['ground_road_mode'],'strict')
        with self.assertRaises(ValueError):server.validate_config(dict(ground_road_mode=True))
        with self.assertRaises(ValueError):server.validate_config(dict(ground_road_mode='prefer'))

    def test_frozen_snapshot_integrity_is_checked_even_after_a_cache_hit(self):
        from interop.urban_maps import _geometry_hash
        geometry=dict(bounds=[-100,-100,100,100],roads=[dict(polygon=rectangle(-90,-20,90,20))])
        meta=dict(ground_road_mode='strict',map_geometry_snapshot=geometry,map_geometry_sha256=_geometry_hash(geometry))
        self.assertIsNotNone(road_surface(meta))
        invalid=dict(meta,map_geometry_sha256='invalid')
        with self.assertRaisesRegex(ValueError,'快照校验失败'):road_surface(invalid)

    def test_objective_comparison_preserves_strict_mode(self):
        from unittest.mock import patch
        import workbench_server as server
        message,formation=inputs()
        with patch.object(server,'interop_inputs_for',return_value=(message,formation)),patch('desktop_workflow.validate_draft') as validate:
            validate.return_value=(dict(message=message,formation=formation),{})
            result=server.compare_objectives('interop_patrol','overture_local',False,1,'strict')
        self.assertEqual(validate.call_args.args[1]['request']['ground_road_mode'],'strict')
        self.assertEqual(result['ground_road_mode'],'strict')
        self.assertEqual(len(result['results']),4)


if __name__=='__main__':unittest.main()
