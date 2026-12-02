"""Common formation lifecycle with the five original task implementations."""
import math
import unittest

from behavior_runtime import BehaviorRunner
from behaviors import make_behavior
from formation_motion import build_plan, clear, IngressFormation
from interop.platform_profiles import planning_for
from mock_fleet import MockFleet
from traffic_contract import Traffic
try:
    from .test_formation_motion import scene, agents
except ImportError:  # unittest discovery loads tests as top-level modules.
    from test_formation_motion import scene, agents


def task_runner(kind, enabled=True, inside=False):
    nav=scene()
    pids=['rover_01','rover_02','rover_51','rover_52']
    area=[[-100,-100],[100,-100],[100,100],[-100,100]]
    params=dict(max_steps=1200,air_altitude={p:60+20*i for i,p in enumerate(pids[2:])})
    if kind=='patrol':
        params.update(area=area,waypoints=[[-70,-70],[70,-70],[70,70],[-70,70]],cycles=1,
                      sensor_radius_m={'ground':30,'air':40})
    elif kind=='recon':
        params.update(area=area,search_starts={p:((-60 if i%2==0 else 60),(-60 if i<2 else 60)) for i,p in enumerate(pids)},
                      sensor_radius_m={'ground':45,'air':60},cell=20,coverage_target=.6,
                      search_limit_s=1000,task_limit_s=1200)
    elif kind=='blockade':
        params.update(area=area,roles={p:('boundary:'+str(i) if i<2 else 'air:'+str(i)) for i,p in enumerate(pids)},
                      duration_s=12,sensor_radius_m=150,intruders=[],min_coverage=.1,
                      air_orbit_radius_m=55)
    elif kind=='hold':
        params.update(positions=[dict(id='P1',point=[-50,40],min_units=1),
                                 dict(id='P2',point=[50,40],min_units=1)],
                      roles={p:('post:P'+str(i+1) if i<2 else 'air:'+str(i)) for i,p in enumerate(pids)},
                      min_on_post=2,duration_s=12,sensor_radius_m=150,observation_ring_m=40,
                      air_orbit_radius_m=55)
    else:
        params.update(staging_center=[-70,0],staging_radius=25,objective_radius=30,
                      scout_pid=pids[2],assessor_pid=pids[3],assessment_post=[20,70],
                      roles={p:('assault' if i<2 else 'scout' if i==2 else 'assessor') for i,p in enumerate(pids)},
                      confirm_radius=40,observe_radius=70,required_level=1,assessment_delay=1,
                      ammo_per_platform=4,timeout_s=1000,task_limit_s=1200,ground_release_stagger_s=0)
    b=make_behavior(dict(job_id='task',type=kind,pos=[0,0]),nav,pids,params=params)
    starts={p:((-20 if inside else -800)-i*12, i*18-27,0) for i,p in enumerate(pids)}
    caps={p:dict(kind='UGV' if i<2 else 'QUAV',can_climb=i>=2,start_z=0 if i<2 else 60+20*(i-2),payload=8)
          for i,p in enumerate(pids)}
    speeds={p:planning_for(caps[p]['kind'])['planning_speed_mps'] for p in pids}
    b.set_platform_caps(caps)
    r=BehaviorRunner(nav,b,starts,speeds=speeds,caps=caps,formation=enabled,
                     planned_paths={p:[starts[p][:2],(0,starts[p][1])] for p in pids})
    return r,starts


class FormationPhaseTests(unittest.TestCase):
    def test_five_structured_tasks_depart_release_execute_and_return(self):
        for kind in ('patrol','recon','blockade','assault','hold'):
            with self.subTest(kind=kind):
                r,starts=task_runner(kind)
                for _ in range(1205):
                    if r.step():break
                self.assertEqual(len(r.ingress_formation.plans),2)
                self.assertFalse(r.ingress_formation.states)
                self.assertTrue(all(len(p.released)==len(p.paths) for p in r.ingress_formation.plans))
                self.assertTrue(r.behavior.done)
                self.assertFalse(any(e['kind']=='motion_constraint_failed' for e in r.events))
                self.assertEqual(r.behavior.phase,'完成')
                result=getattr(r.behavior,'result',{})
                if kind=='assault':self.assertEqual(result.get('overall'),'succeeded')
                self.assertTrue(any(e.get('reason')=='task_handoff' for e in r.events))
                # Every frame after handoff uses the task's own target pipeline.
                last=max(e['t'] for e in r.events if e.get('reason') in ('task_handoff','task_phase_started'))
                self.assertFalse(any(s.get('formations') for s in r.samples if s['t']>last+.2))
                phases=getattr(r.behavior,'formation_ingress_phases',())
                self.assertFalse(any(s.get('formations') for s in r.samples if s['phase'] not in phases))
                fleet=MockFleet(motion='real',nav=r.nav,formation=True)
                for p,a in r.agents.items():
                    fleet.home[p]=starts[p][:2]
                    fleet.platforms[p]=dict(pos=(a.x,a.y),yaw=a.yaw,z=a.z,battery=100,active=False,dead=False,
                        return_profile=dict(kind=a.kind,can_climb=a.can_climb,speed=a.speed,move_cost=.01,enforce_profiles=True))
                fleet.formation_returns.register('task',r.agents,r.ingress_formation);fleet.traffic=Traffic(fleet)
                for now in range(1,800):
                    fleet.motion_offsets.clear();fleet.traffic.reset();fleet.step_returns(now,set())
                    if not fleet.returns_pending():break
                self.assertEqual(fleet.formation_returns.started,2)
                self.assertEqual(fleet.formation_returns.fallbacks,0)
                self.assertEqual(sum(e['kind']=='formation_started' for e in fleet.behavior_events),2)
                self.assertFalse(fleet.returns_pending())
                self.assertTrue(all(st.get('status') in ('returned','recovered') for st in fleet.return_state.values()),fleet.return_state)

    def test_five_structured_task_area_samples_and_results_are_unchanged(self):
        for kind in ('patrol','recon','blockade','assault','hold'):
            with self.subTest(kind=kind):
                a,_=task_runner(kind,False,True);b,_=task_runner(kind,True,True)
                for _ in range(35):
                    a.step();b.step()
                    if a.behavior.done:break
                self.assertEqual(a.samples,b.samples)
                self.assertEqual(a.behavior.history,b.behavior.history)
                self.assertEqual(getattr(a.behavior,'result',None),getattr(b.behavior,'result',None))

    def test_search_starts_outside_area_do_not_expand_task_boundary(self):
        r,_=task_runner('recon')
        r.behavior.params['search_starts']={p:(-800,0) for p in r.agents}
        ingress=IngressFormation(r)
        self.assertLess(ingress.radius,200)

    def test_column_keeps_exact_corners_and_uses_one_trunk(self):
        crew=agents();nav=scene()
        reference=[(-800,0),(-500,0),(-500,200),(0,200)]
        plan=build_plan(crew,{p:(0,200) for p in crew},nav.route_router,'corner',reference=reference)
        self.assertIsNotNone(plan)
        for p,path in plan.paths.items():
            self.assertTrue(all(clear(nav.route_router,crew[p],a,b) for a,b in zip(path,path[1:])))
            self.assertLess(min(math.dist(x,(-500,0)) for x in path),.01)

    def test_done_clears_active_formation_and_preserves_original_motion(self):
        r,_=task_runner('patrol');r.step()
        self.assertTrue(r.ingress_formation.states)
        self.assertEqual(r.ingress_formation.update({},1,done=True),{})
        self.assertFalse(r.ingress_formation.states)

    def test_empty_initial_targets_defer_the_single_planning_attempt(self):
        r,_=task_runner('patrol');ingress=IngressFormation(r)
        self.assertEqual(ingress.update({},0),{})
        self.assertFalse(ingress.attempted)
        self.assertTrue(ingress.update({p:(0,0) for p in r.agents},1))

    def test_rolling_assembly_does_not_park_on_a_late_members_connector(self):
        crew=agents();plan=build_plan(crew,{p:(0,0) for p in crew},None,'join')
        plan.assembled=False;plan.join_arcs={p:100.0 for p in crew}
        crew[plan.leader].x+=120
        plan.observe(crew,1)
        self.assertGreater(plan.speed_for(crew[plan.leader],crew,1),0)


if __name__=='__main__':unittest.main()
