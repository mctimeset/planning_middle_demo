"""Reject unreachable generated seats and unexecutable aircraft patrols."""
from copy import deepcopy
import unittest
from unittest.mock import patch

from behaviors import AssaultBehavior, ContainmentBehavior, PatrolBehavior
from city_nav import NavMap
from interop.gate import gate_platform
from interop.message import parse_message
from interop.random_tasks import randomize_message, task_reachability
from interop.scheduler import Planner
from interop.templates import decompose
from tests.test_interop import formation, message, point_task


class MultitaskCompletionTests(unittest.TestCase):
    def patrol_scene(self, width=120, height=90):
        units = formation(constraints=[])
        units['formation']['units'][1].update(
            unit_id='plane', platform_class='PLANE', robot_id=31,
            altitude_m=300, speed_mps=46.3, endurance_s=57600)
        units['meta'].update(enforce_platform_profiles=True,
                             grid_bounds_m=[-1000,-1000,1000,1000])
        area = [[0,0],[width,0],[width,height],[0,height]]
        task = point_task(target={'patrol_area':area},
                          params={'duration_s':180, 'cycles':2, 'follow_boundary':True,
                                  'air_patrol_speed_mps':20},
                          window={'start_s':0,'end_s':3600})
        return parse_message(message(tasks=[task]), units)

    def test_tight_patrol_excludes_fixed_wing_but_assigns_ground(self):
        scene = self.patrol_scene()
        slot = decompose(scene)[0]
        plane = scene.platform_map['plane']
        ok, reason, detail = gate_platform(plane, slot, scene)
        self.assertFalse(ok)
        self.assertEqual(reason, 'TURN_RADIUS')
        self.assertIn('175.1', detail)
        plan = Planner(scene).plan()
        self.assertFalse(plan.unassigned)
        self.assertEqual(plan.assignments[0].unit_id, 'U1')

    def test_large_patrol_retains_fixed_wing_eligibility(self):
        scene = self.patrol_scene(700, 600)
        self.assertTrue(gate_platform(scene.platform_map['plane'],
                                     decompose(scene)[0],scene)[0])

    def test_frozen_infeasible_patrol_fails_without_clamping_radius(self):
        nav = NavMap((-1000,-1000,1000,1000), [])
        nav.enforce_platform_profiles = True
        behavior = PatrolBehavior(dict(job_id='P',pos=[0,0]),nav,['air'],
            dict(waypoints=[[0,0],[120,0],[120,90],[0,90]],
                 air_patrol_speed_mps=20))
        behavior.set_platform_caps({'air':dict(can_climb=True,kind='PLANE',start_z=300)})
        self.assertTrue(behavior.done)
        self.assertTrue(behavior.result['constraint_failure'])
        self.assertEqual(behavior.result['termination'],'air_patrol_turn_infeasible')
        self.assertFalse(behavior.air_routes)

    def test_clear_but_disconnected_containment_is_rejected(self):
        units = formation()
        units['formation']['units'][0].update(position=[-40,0],capabilities={'HLD':2})
        units['constraints'] = [dict(type='no_go',area={'polygon':
            [[-3,-65],[3,-65],[3,65],[-3,65]]})]
        units['meta'].update(enforce_platform_profiles=True,
                             grid_bounds_m=[-60,-60,60,60],scene_bounds=[-60,-60,60,60])
        task = point_task(task_type='T-SEC',required_capabilities={'HLD':1},
            target={'defense_area':[[10,-20],[50,-20],[50,20],[10,20]]},
            params=dict(roles={'intercept':1},intercept_post=[30,0],duration_s=20))
        scene = parse_message(message(tasks=[task]),units)
        reachable = task_reachability(scene)
        self.assertFalse(reachable(task))
        moved = deepcopy(task)
        moved['target']['defense_area'] = [[-50,-20],[-10,-20],[-10,20],[-50,20]]
        moved['params']['intercept_post'] = [-30,0]
        self.assertTrue(reachable(moved))

    def test_capability_mismatch_does_not_mask_ground_route_failure(self):
        planner = Planner(self.patrol_scene())
        reason, _ = planner._aggregate_rejections({
            'plane':('NO_CAPABILITY','no ground capability'),
            'U1':('NO_ROUTE','disconnected courtyard')})
        self.assertEqual(reason,'NO_ROUTE')

    def test_random_placement_skips_clear_but_unreachable_site(self):
        task = point_task(task_type='T-SEC', required_capabilities={'HLD':1},
            target={'defense_area':[[8,8],[12,8],[12,12],[8,12]]},
            params=dict(roles={'intercept':1},intercept_post=[10,10],duration_s=20,
                        air_orbit_radius_m=1))
        before = deepcopy(task)
        def reachable(candidate):
            return candidate['params']['intercept_post'][0] > 50
        with patch('interop.random_tasks._candidate_nodes',
                   return_value=([(20,20),(80,80)],[],[0,0,100,100])), \
             patch('interop.random_tasks._frame',return_value={'doc':{'runtime':{}}}):
            result, _ = randomize_message(message(tasks=[task]),'test',1,
                                           task_reachable=reachable)
        self.assertEqual(result['tasks'][0]['params']['intercept_post'],[80,80])
        self.assertEqual(task,before)

    def test_multitask_templates_separate_aircraft_before_departure(self):
        from interop.demo_defaults import platform_runtime_inputs
        units = formation()
        plane = dict(unit_id='P1',platform_class='PLANE',robot_id=31,
                     position=[0,0],altitude_m=300,speed_mps=46.3,endurance_s=57600)
        units['formation']['units'] += [plane,dict(plane,unit_id='P2',robot_id=32)]
        before = deepcopy(units)
        _, changed = platform_runtime_inputs(message(tasks=[point_task(),point_task(task_id='T2')]),units)
        heights = {unit['unit_id']:unit.get('altitude_m')
                   for unit in changed['formation']['units']}
        self.assertEqual((heights['P1'],heights['P2']),(300,320))
        self.assertEqual(units,before)

    def test_showcase_intruder_clock_starts_after_control_and_keeps_window_guard(self):
        from interop.benchmark_scenarios import _complex_tasks
        from interop.runtime import to_v2_dict
        task = next(t for t in _complex_tasks() if t['task_type']=='T-SEC')
        scene = parse_message(message(tasks=[task]),formation())
        params = to_v2_dict(scene)['jobs'][0]['_behavior']
        self.assertEqual(params['target_start_mode'],'after_control')
        self.assertEqual(params['max_steps'],1800)

    def test_containment_keeps_ingress_destinations_fixed_until_on_station(self):
        nav = NavMap((-500,-500,500,500),[])
        behavior = ContainmentBehavior(dict(job_id='C',pos=[45,45]),nav,['a','b','c'],
            dict(area=[[0,0],[90,0],[90,90],[0,90]],
                 roles=dict(boundary=1,gate=1,intercept=1),
                 gates=[dict(gate_id='N',point=[45,90],width=18,direction=[0,-1])],
                 target_start_mode='after_control'))
        poses = {pid:[-300,-300,0] for pid in behavior.pids}
        for time in (0,5,20):
            result = behavior.step(poses,time,.1)
            self.assertEqual(result['targets'],behavior.posts)

    def test_moving_interceptor_eta_includes_braking_before_turn(self):
        behavior = ContainmentBehavior(dict(job_id='C',pos=[0,0]),
            NavMap((-200,-200,200,200),[]),['mobile'],
            dict(area=[[-50,-50],[50,-50],[50,50],[-50,50]],roles={'intercept':1}))
        behavior.speeds = {'mobile':10}
        behavior.platform_caps = {'mobile':{'kind':'UGV'}}
        pose = [0,0,-1.3759]
        stopped = behavior._intercept_eta('mobile',pose,[22,4])
        behavior.current_speeds = {'mobile':5.55}
        moving = behavior._intercept_eta('mobile',pose,[22,4])
        self.assertGreater(moving,stopped+2)

    def test_containment_leak_is_not_reported_as_success(self):
        from interop.runtime import InteropPlanner, to_v2_dict
        from run_demo_v2 import simulate
        units = formation(constraints=[])
        units['formation']['units'] = [dict(units['formation']['units'][0],
            capabilities={'HLD':2},position=[0,8])]
        task = point_task(task_type='T-SEC',required_capabilities={'HLD':1},
            target={'defense_area':[[-10,-10],[10,-10],[10,10],[-10,10]]},
            params=dict(roles={'gate':1},duration_s=10,control_level='warn',
                gates=[dict(gate_id='N',point=[0,10],direction=[0,-1],width=10)],
                sensor_radius_m=50,intruders=[dict(target_id='X',start=[0,25],
                    goal=[0,0],speed_mps=5,t_start_s=1,authorized=False,compliance=False)]),
            window={'start_s':0,'end_s':80})
        scene = parse_message(message(tasks=[task]),units)
        data = to_v2_dict(scene)
        report, audit = simulate(data,motion='real',behavior=True,max_ticks=100,
            nav=NavMap((-100,-100,100,100),[]),planner=InteropPlanner(scene,data=data))
        verdicts = [r['event']['verdict'] for r in audit
                    if r.get('event',{}).get('kind')=='containment_result']
        self.assertIn('failed',verdicts)
        self.assertFalse(report['all_succeeded'])
        self.assertEqual(report['jobs'][0]['status'],'failed')

    def test_tank_queue_staging_zone_includes_its_traffic_envelope(self):
        nav = NavMap((400,600,800,900),[])
        nav.enforce_platform_profiles = True
        seats = {'t1':[558.332,784.340], 't2':[512.993,792.257],
                 't3':[536.766,788.559], 'u':[598.457,691.027]}
        b = AssaultBehavior(dict(job_id='A',pos=[626.303,773.347]),nav,list(seats),
            dict(staging_center=[659.303,794.347],staging_radius=6,
                 staging_by_pid=seats,scout_pid=None,assessor_pid=None))
        b.set_platform_caps({pid:dict(kind='UGV' if pid=='u' else 'TANK') for pid in seats})
        poses = {pid:[*point,0] for pid,point in seats.items()}
        poses['t3'] = [500.311,793.366,0]
        self.assertTrue(b._staging_ready(poses,seats))
        self.assertGreater(b.metrics['staging_zone_radius_m'],160)
        poses['t3'] = [400,600,0]
        self.assertFalse(b._staging_ready(poses,seats))

    def test_compact_synchronized_recon_does_not_wait_on_fixed_wing(self):
        from dataclasses import replace
        scene = self.patrol_scene()
        task = replace(scene.tasks[0],task_type='T-RCN',
            required_capabilities={'RCN':1},target={'area':[[0,0],[120,0],[120,90],[0,90]]},
            params=dict(search_points=[[20,20]],wait_for_all_arrivals=True,
                        duration_s=120,air_search_speed_mps=20))
        scene = replace(scene,tasks=[task])
        slot = decompose(scene)[0]
        self.assertEqual(gate_platform(scene.platform_map['plane'],slot,scene)[1],'TURN_RADIUS')
        plan = Planner(scene).plan()
        self.assertFalse(plan.unassigned)
        self.assertTrue(all(a.unit_id!='plane' for a in plan.assignments))

    def test_intercept_estimate_rejects_body_blocked_destination(self):
        from types import SimpleNamespace
        from unittest.mock import Mock
        from interop.routing import NoRouteError
        nav = NavMap((-100,-100,100,100),[])
        nav.enforce_platform_profiles = True
        nav.route_router = SimpleNamespace(route=Mock(side_effect=NoRouteError('endpoint clearance')))
        b = ContainmentBehavior(dict(job_id='C',pos=[0,0]),nav,['p'],
            dict(area=[[-40,-40],[40,-40],[40,40],[-40,40]],roles={'intercept':1}))
        b.platform_caps = {'p':dict(kind='TANK')}
        b.speeds = {'p':15}
        self.assertEqual(b._intercept_eta('p',[0,0,0],[20,0]),float('inf'))

    def test_interceptor_tries_clear_point_before_blocked_boundary(self):
        from types import SimpleNamespace
        b = ContainmentBehavior(dict(job_id='C',pos=[50,50]),
            NavMap((-100,-100,200,200),[]),['p'],
            dict(area=[[0,0],[100,0],[100,100],[0,100]],roles={'intercept':1}))
        target = SimpleNamespace(pos=[50,130],goal=[50,90],speed=2.5,
                                 velocity=lambda:((0,-2.5),40))
        b._intercept_eta = lambda pid,pose,point: float('inf') if point[1]<=105 else 2
        pid, point, _, _ = b._pick_interceptor({'p':[50,110,0]},target)
        self.assertEqual(pid,'p')
        self.assertGreater(point[1],105)

    def test_faster_gate_interceptor_is_not_overridden_by_slower_mobile_role(self):
        from types import SimpleNamespace
        b = ContainmentBehavior(dict(job_id='C',pos=[50,50]),
            NavMap((-100,-100,200,200),[]),['gate','mobile'],
            dict(area=[[0,0],[100,0],[100,100],[0,100]],
                 roles={'gate':'gate:N','mobile':'intercept:standby'},
                 gates=[dict(gate_id='N',point=[50,100],direction=[0,-1],width=18)]))
        target = SimpleNamespace(pos=[50,130],goal=[50,90],speed=2.5,
                                 velocity=lambda:((0,-2.5),40))
        b._intercept_eta = lambda pid,pose,point: 7.8 if pid=='gate' else 8.8
        self.assertEqual(b._pick_interceptor({'gate':[50,94,0],'mobile':[50,50,0]},target)[0],'gate')
        b._intercept_eta = lambda pid,pose,point: 7.8
        self.assertEqual(b._pick_interceptor({'gate':[50,94,0],'mobile':[50,50,0]},target)[0],'mobile')

    def test_fixed_intercept_station_is_not_extrapolated_as_moving_target(self):
        from behaviors import CN_STATE_INTERCEPT
        b = ContainmentBehavior(dict(job_id='C',pos=[0,0]),
            NavMap((-100,-100,100,100),[]),['p'],
            dict(area=[[-40,-40],[40,-40],[40,40],[-40,40]],roles={'intercept':1},
                 intruders=[dict(target_id='X',start=[0,60],goal=[0,20],speed_mps=1)]))
        target = b.targets[0]
        target.state = CN_STATE_INTERCEPT
        target.appeared = True
        target.interceptor = 'p'
        target.intercept_point = [0,45]
        b.intercept_tasks = {'p':'X'}
        out = b.step({'p':[0,0,0]},1,.1)
        self.assertNotIn('p',out['pursuit_pids'])
        self.assertEqual(out['targets']['p'],[0,45])

    def test_gate_plan_and_execution_share_the_same_standoff(self):
        from interop.runtime import to_v2_dict
        for inset in (0,6,9):
            task = point_task(task_type='T-SEC',required_capabilities={'HLD':1},
                target={'defense_area':[[-50,-50],[50,-50],[50,50],[-50,50]]},
                params=dict(roles={'gate':1},duration_s=20,gate_standoff_m=inset,
                    gates=[dict(gate_id='N',point=[0,50],direction=[0,-1],width=18)]))
            scene = parse_message(message(tasks=[task]),formation(constraints=[]))
            slot = decompose(scene)[0]
            job = to_v2_dict(scene)['jobs'][0]
            params = dict(job['_behavior'],roles={'p':'gate:N'})
            b = ContainmentBehavior(job,NavMap((-100,-100,100,100),[]),['p'],params)
            self.assertEqual(slot.target['point'],b.posts['p'])
            self.assertEqual(slot.target['point'],[0,50-inset])

    def test_generated_gate_checks_actual_inward_post_not_only_boundary(self):
        from interop.random_tasks import _valid_placement
        task = point_task(task_type='T-SEC',required_capabilities={'HLD':1},
            target={'defense_area':[[-50,-50],[50,-50],[50,50],[-50,50]]},
            params=dict(roles={'gate':1},duration_s=20,
                gates=[dict(gate_id='N',point=[0,50],direction=[0,-1],width=18)]))
        wall = [[-2,42],[2,42],[2,46],[-2,46]]
        self.assertFalse(_valid_placement([task],[wall],[-100,-100,100,100]))

    def test_gate_guard_must_fit_the_preentry_interception_corridor(self):
        walls = [dict(constraint_id=str(i),type='no_go',area={'polygon':wall})
                 for i,wall in enumerate((
                     [[-100,55],[-5,55],[-5,100],[-100,100]],
                     [[5,55],[100,55],[100,100],[5,100]]))]
        units = formation(constraints=walls)
        for unit,kind in zip(units['formation']['units'],('UGV','TANK')):
            unit.update(platform_class=kind,altitude_m=0,capabilities={'HLD':2})
        units['formation']['units'][1].update(robot_id=21,speed_mps=3)
        units['meta'].update(enforce_platform_profiles=True,
                             grid_bounds_m=[-150,-150,150,150])
        task = point_task(task_type='T-SEC',required_capabilities={'HLD':1},
            target={'defense_area':[[-50,-50],[50,-50],[50,50],[-50,50]]},
            params=dict(roles={'gate':1},duration_s=20,
                gates=[dict(gate_id='N',point=[0,50],direction=[0,-1],width=18)],
                intruders=[dict(target_id='X',start=[0,90],goal=[0,0],
                               speed_mps=2.5,authorized=False,compliance=False)]))
        planner = Planner(parse_message(message(tasks=[task]),units))
        slot = planner.subtasks[0]
        for unit in planner.scenario.platforms:
            self.assertTrue(planner.router.profile_segment_free([0,44],[0,44],unit))
            self.assertEqual(planner._gate_interception_clear(slot,unit),
                             unit.platform_class=='UGV')
        plan = planner.plan()
        self.assertFalse(plan.unassigned)
        self.assertEqual([a.unit_id for a in plan.assignments],['U1'])


if __name__ == '__main__':
    unittest.main()
