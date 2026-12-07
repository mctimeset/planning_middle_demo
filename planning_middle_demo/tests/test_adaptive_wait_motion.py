"""Adaptive corridor and reusable holding-loop acceptance contracts."""
from copy import deepcopy
import math
import unittest
from types import SimpleNamespace as NS
from unittest.mock import patch
from behavior_runtime import AgentState
from formation_motion import build_plan,clear
from waiting_motion import build_wait_loop
from adaptive_formation import slots
from motion_contract import advance_stoppable,advance_fixed_wing
from vehicle_kinematics import limits_for,approach
try:
    from .test_formation_motion import agents,scene
except ImportError:
    from test_formation_motion import agents,scene


class AdaptiveFormationTests(unittest.TestCase):
    def test_slots_use_the_report_geometry(self):
        self.assertEqual(slots('wedge',3,10,8),[(0,0,0),(-10,8,0),(-10,-8,0)])
        self.assertEqual(slots('fingertip',4,10,8),[(0,0,0),(-10,8,0),(-10,-8,0),(-20,-16,0)])

    def test_open_corridor_expands_without_additional_search(self):
        crew=agents();nav=scene()
        with patch.object(nav.route_router,'route',wraps=nav.route_router.route) as call:
            plan=build_plan(crew,{p:(1000,0) for p in crew},nav.route_router,'open')
        self.assertEqual(call.call_count,1)
        self.assertTrue(plan.shape_schedule)
        self.assertIn(plan.shape_schedule[-1]['to_shape'],('line','wedge'))
        self.assertLess(len(plan.shape_schedule),4)

    def test_moderate_width_selects_wedge(self):
        crew=agents();nav=scene();router=nav.route_router
        free=router.profile_segment_free
        def width(a,b,agent,*args,**kw):
            return max(abs(a[1]),abs(b[1]))<=13 and free(a,b,agent,*args,**kw)
        with patch.object(router,'profile_segment_free',side_effect=width):
            plan=build_plan(crew,{p:(1000,0) for p in crew},router,'moderate')
        self.assertTrue(any(s['to_shape']=='wedge' for s in plan.shape_schedule))

    def test_narrow_corridor_compresses_then_recovers(self):
        crew=agents();nav=scene();router=nav.route_router
        original=router.profile_segment_free
        def corridor(a,b,agent,*args,**kw):
            # Dense obstacles reserve a central channel over this route section.
            for p in (a,b,((a[0]+b[0])/2,(a[1]+b[1])/2)):
                if -200<=p[0]<=200 and abs(p[1])>5:return False
            return original(a,b,agent,*args,**kw)
        with patch.object(router,'profile_segment_free',side_effect=corridor):
            plan=build_plan(crew,{p:(1000,0) for p in crew},router,'narrow',reference=[(-800,0),(1000,0)])
            self.assertIsNotNone(plan)
            changes=[c['to_shape'] for c in plan.shape_schedule]
            self.assertIn('column',changes)
            column=changes.index('column');self.assertTrue(any(s!='column' for s in changes[column+1:]),changes)
            self.assertTrue(all(clear(router,crew[p],a,b) for p,path in plan.paths.items() for a,b in zip(path,path[1:])))
        self.assertLessEqual(len(changes),5)
        self.assertEqual(plan.searches,0)

    def test_actual_members_cross_body_inflated_walls_and_restore(self):
        from interop.routing import Router
        from motion_contract import envelope
        scenario=deepcopy(scene().route_router._scenario)
        scenario.constraints=[dict(type='no_go',applies_to='ground',area={'polygon':polygon}) for polygon in
            ([[-200,5],[200,5],[200,200],[-200,200]],
             [[-200,-200],[200,-200],[200,-5],[-200,-5]])]
        router=Router(scenario,[]);crew=agents()
        plan=build_plan(crew,{p:(1000,0) for p in crew},router,'walls',reference=[(-800,0),(1000,0)])
        self.assertIsNotNone(plan)
        for p,a in crew.items():a.path=plan.paths[p];a.follow=NS(index=1,done=False);a.continuous_patrol=True
        maximum_error=0;separation=float('inf')
        for tick in range(6000):
            speeds={p:plan.speed_for(a,crew,tick) for p,a in crew.items()}
            for p,a in crew.items():
                before=(a.x,a.y)
                advance_stoppable(a,.1,speeds[p],segment_free=lambda x,y,a=a:clear(router,a,x,y),context='walls')
                self.assertTrue(clear(router,a,before,(a.x,a.y)),(tick,p))
                maximum_error=max(maximum_error,plan.project(p,(a.x,a.y))[1])
            separation=min(separation,min(math.dist((a.x,a.y),(b.x,b.y)) for p,a in crew.items() for q,b in crew.items() if p<q))
            if all(math.dist((a.x,a.y),plan.paths[p][-1])<1 for p,a in crew.items()):break
        self.assertLess(tick,5999)
        self.assertLess(maximum_error,2.0)
        self.assertGreater(separation,2*envelope('UGV')['footprint_radius_m'])
        self.assertEqual(plan._shape_cursor,3)

    def test_four_aircraft_select_fingertip_and_no_tick_inspection(self):
        crew=agents('QUAV');crew['3']=deepcopy(crew['2']);crew['3'].pid='3';crew['3'].x-=10
        nav=scene();plan=build_plan(crew,{p:(1000,0) for p in crew},nav.route_router,'air')
        self.assertEqual(plan.preferred_shape,'fingertip')
        self.assertTrue(any(s['to_shape']=='fingertip' for s in plan.shape_schedule))
        with (patch.object(nav.route_router,'route',side_effect=AssertionError('runtime search')),
              patch.object(nav.route_router,'profile_segment_free',side_effect=AssertionError('runtime inspection'))):
            for t in range(100):plan.observe(crew,t)


class HoldingMotionTests(unittest.TestCase):
    def test_three_patterns_reuse_controllers_for_multiple_laps(self):
        for kind in ('UGV','TANK','QUAV','PLANE'):
            with self.subTest(kind=kind):
                a=agents(kind)['0'];a.ground_v=0;a.odometer=0
                loop=build_wait_loop(a,lambda x,y:True)
                self.assertIsNotNone(loop)
                self.assertEqual(loop.path[0],loop.path[-1]);self.assertEqual(loop.path[0],(a.x,a.y))
                loop.start(a);a.path=loop.path;a.follow=NS(index=1,done=False);a.target=loop.path[-1]
                zs=[];max_jump=0;stops=0;curves=set()
                steps=math.ceil(8.0*loop.length_m/loop.speed_mps/.1)+200
                for i in range(steps):
                    loop.update(a);before=(a.x,a.y,a.z,a.yaw)
                    if kind=='PLANE':advance_fixed_wing(a,.1,loop.speed_mps)
                    else:
                        advance_stoppable(a,.1,loop.speed_mps,context='wait')
                        lim=limits_for(a,a.speed)
                        if kind=='QUAV':a.z=approach(a.z,a.altitude,lim.max_climb_rate*.1)
                        if i>50 and a.ground_v<.01:stops+=1
                    zs.append(a.z);max_jump=max(max_jump,math.dist(before[:2],(a.x,a.y)))
                    if hasattr(a,'_curve_path'):curves.add(id(a._curve_path))
                self.assertGreaterEqual(loop.laps,2)
                self.assertLessEqual(len(curves),1)
                self.assertEqual(stops,0)
                self.assertLess(max_jump,loop.speed_mps*.1+.01)
                if kind=='QUAV':
                    self.assertGreater(max(zs)-min(zs),.5)
                    self.assertLessEqual(max(zs)-min(zs),1.501)
                else:self.assertLess(max(zs)-min(zs),1e-7)
                pose=(a.x,a.y,a.z,a.yaw);loop.finish(a)
                self.assertFalse(hasattr(a,'_waiting_loop'));self.assertEqual(pose,(a.x,a.y,a.z,a.yaw))

    def test_arrival_loop_lasts_until_the_original_task_releases_it(self):
        from formation_motion import IngressFormation
        a=agents()['0'];nav=scene()
        behavior=NS(site=(0,0),params={},cooperative_waiting_pids={'0'})
        runner=NS(behavior=behavior,agents={'0':a},nav=nav,events=[],_job='wait')
        ingress=IngressFormation(runner)
        first=ingress.arrival_waits({'phase':'机动','done':False},0)
        self.assertIn('0',first);loop=ingress.waits['0']['loop']
        self.assertIn('0',ingress.arrival_waits({'phase':'机动','done':False},100))
        self.assertIs(ingress.waits['0']['loop'],loop)
        behavior.cooperative_waiting_pids.clear()
        self.assertFalse(ingress.arrival_waits({'phase':'机动','done':False},100.1))
        self.assertFalse(hasattr(a,'_waiting_loop'))
        self.assertEqual(runner.events[-1]['reason'],'task_released')
        ingress.waited.clear();behavior.cooperative_waiting_pids.add('0')
        ingress.arrival_waits({'phase':'机动','done':False},101)
        runner.agents.pop('0');behavior.cooperative_waiting_pids.clear()
        self.assertFalse(ingress.arrival_waits({'phase':'机动','done':False},102))

    def test_blocked_or_small_regions_keep_safe_fallback(self):
        for kind in ('UGV','TANK','QUAV','PLANE'):
            a=agents(kind)['0']
            self.assertIsNone(build_wait_loop(a,lambda x,y:False))
            self.assertIsNone(build_wait_loop(a,lambda x,y:True,bounds=[a.x-1,a.y-1,a.x+1,a.y+1]))

    def test_quad_height_stays_under_profile_ceiling(self):
        a=agents('QUAV')['0'];a.z=limits_for(a,a.speed).max_altitude_agl-.2
        loop=build_wait_loop(a,lambda x,y:True)
        self.assertLessEqual(loop.height_amplitude_m,.200001)


if __name__=='__main__':unittest.main()
