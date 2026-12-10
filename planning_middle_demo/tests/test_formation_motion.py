"""Transit integration: real controllers, static/peer checks and unmodified tasks."""
import math
import unittest
from types import SimpleNamespace as NS
from unittest.mock import patch

from behavior_runtime import AgentState, BehaviorRunner
from behaviors import Behavior
from city_nav import NavMap
from formation_motion import build_plan, groups, waiting_path, clear
from interop.model import Scenario
from interop.routing import Router
from mock_fleet import MockFleet
from motion_contract import MissionBudget
from traffic_contract import Traffic
from interop.platform_profiles import planning_for


def scene():
    scenario=Scenario('formation',[],[],meta=dict(grid_bounds_m=[-3500,-2000,3500,2000],
        grid_cell_m=8,enforce_platform_profiles=True,enforce_air_turns=True))
    nav=NavMap((-3500,-2000,3500,2000),[])
    nav.enforce_platform_profiles=True;nav.enforce_air_turns=True
    nav.prefer_scoped_router=True
    nav.route_router=Router(scenario,[])
    nav.air_motion_router=None
    return nav


def agents(kind='UGV', return_leg=False):
    speed=planning_for(kind)['planning_speed_mps']
    gap=80 if kind=='PLANE' else 20 if kind in ('TANK', 'QUAV') else 10
    sign=1 if return_leg else -1
    distance=2400 if kind=='PLANE' else 800
    return {str(i):AgentState(str(i),sign*(distance+i*gap),-i*gap*.65 if kind=='PLANE' else 0,
        yaw=math.pi if return_leg else 0,kind=kind,speed=speed,
        z=350+30*i if kind=='PLANE' else 60 if kind=='QUAV' else 0,
        altitude=350+30*i if kind=='PLANE' else 60 if kind=='QUAV' else 0,
        can_climb=kind in ('PLANE','QUAV'),air_v=speed if kind=='PLANE' else 0)
        for i in range(3)}


class TransitProbe(Behavior):
    """A per-member handoff probe; never waits for another member to start."""
    kind='probe'
    continuous=True

    def __init__(self,nav,crew):
        super().__init__(dict(job_id='probe',pos=[0,0]),nav,list(crew))
        self.phase='机动';self.arrivals={}

    def step(self,poses,t,dt):
        for pid,p in poses.items():
            if math.dist(p[:2],(0,0))<30:
                self.arrivals.setdefault(pid,t)
        return dict(targets={p:(0,0) for p in poses},phase='机动',done=len(self.arrivals)==len(poses))


class FormationGeometryTests(unittest.TestCase):
    def test_one_reference_and_fixed_rotating_offsets(self):
        crew=agents();nav=scene();goals={p:(0,0) for p in crew}
        with patch.object(nav.route_router,'route',wraps=nav.route_router.route) as route:
            plan=build_plan(crew,goals,nav.route_router,'out',release_m=80)
        self.assertIsNotNone(plan);self.assertEqual(plan.shape,'column')
        self.assertEqual(route.call_count,1)
        self.assertEqual(plan.searches,1)
        self.assertEqual(len(plan.paths),3)
        for pid,path in plan.paths.items():
            self.assertEqual(path[0],(crew[pid].x,crew[pid].y))
            self.assertTrue(all(clear(nav.route_router,crew[pid],a,b) for a,b in zip(path,path[1:])))

    def test_curved_reference_rotates_right_echelon(self):
        crew=agents('QUAV');nav=scene();leader='0'
        reference=[(-800,0),(-400,0),(-200,200),(0,200)]
        goals={p:(0,200) for p in crew}
        plan=build_plan(crew,goals,nav.route_router,'curve',reference=reference)
        self.assertIsNotNone(plan);self.assertEqual(plan.shape,'echelon')
        self.assertEqual(plan.searches,0)
        self.assertNotEqual(plan.paths['2'][-1][1],plan.reference[-1][1])
        for pid,path in plan.paths.items():
            self.assertEqual(path[0],(crew[pid].x,crew[pid].y))

    def test_air_ground_and_aircraft_types_are_separate(self):
        crew={}
        for kind in ('UGV','QUAV','PLANE'):
            for p,a in agents(kind).items():
                a.pid=kind+p;crew[a.pid]=a
        self.assertEqual(set(groups(crew)),{'ground','QUAV','PLANE'})
        self.assertIsNone(build_plan(crew,{p:(0,0) for p in crew},None,'mixed'))

    def test_single_short_obstructed_or_incompatible_use_original_fallback(self):
        crew=agents();goals={p:(0,0) for p in crew}
        self.assertIsNone(build_plan({'0':crew['0']},goals,None,'single'))
        self.assertIsNone(build_plan(crew,{p:(-790,0) for p in crew},None,'short'))
        blocked=NS(route=lambda *a,**k:NS(path=[(-800,0),(0,0)]),profile_segment_free=lambda *a:False)
        self.assertIsNone(build_plan(crew,goals,blocked,'blocked'))
        fixed=agents('PLANE');fixed['2'].speed=10
        self.assertIsNone(build_plan(fixed,goals,None,'speed'))

    def test_wait_types_are_closed_bounded_and_validate_entire_loop(self):
        for kind in ('UGV','QUAV','PLANE'):
            a=agents(kind)['0'];path=waiting_path(a,None,lambda x,y:True)
            self.assertEqual(path[0],path[-1])
            self.assertLess(math.dist((a.x,a.y),path[0]),1e-6)
            self.assertGreater(len(path),20 if kind=='PLANE' else 3)
            self.assertIsNone(waiting_path(a,None,lambda x,y:False))

    def test_large_jobs_form_small_stable_crews_without_singletons(self):
        for count in (5,9,16):
            a=agents()['0'];crew={}
            from copy import deepcopy
            for i in range(count):
                member=deepcopy(a);member.pid=str(i);crew[str(i)]=member
            chunks=groups(crew)
            self.assertEqual(sum(len(c) for c in chunks.values()),count)
            self.assertTrue(all(2<=len(c)<=4 for c in chunks.values()))

    def test_fixed_wing_reverse_heading_uses_original_return(self):
        crew=agents('PLANE')
        crew['1'].yaw=math.pi
        self.assertIsNone(build_plan(crew,{p:(0,0) for p in crew},scene().route_router,'reverse'))


class FormationRuntimeTests(unittest.TestCase):
    def runner(self,kind='UGV',enabled=True):
        nav=scene();crew=agents(kind);behavior=TransitProbe(nav,crew)
        runner=BehaviorRunner(nav,behavior,{p:(a.x,a.y,a.yaw) for p,a in crew.items()},
            speeds={p:a.speed for p,a in crew.items()},
            caps={p:dict(kind=a.kind,can_climb=a.can_climb,start_z=a.z,heading_initialized=True) for p,a in crew.items()},
            formation=enabled)
        return runner

    def test_departure_uses_shared_routes_and_individual_handoff(self):
        for kind in ('UGV','TANK','QUAV','PLANE'):
            with self.subTest(kind=kind):
                runner=self.runner(kind)
                max_jump=0
                for _ in range(220):
                    before={p:(a.x,a.y) for p,a in runner.agents.items()}
                    runner.step()
                    max_jump=max(max_jump,max(math.dist(before[p],(a.x,a.y)) for p,a in runner.agents.items()))
                    if runner.ingress_formation.plans and all(len(p.released)==len(p.paths) for p in runner.ingress_formation.plans):
                        break
                self.assertTrue(runner.ingress_formation.plans)
                self.assertTrue(all(len(p.released)==len(p.paths) for p in runner.ingress_formation.plans))
                self.assertLess(max_jump,max(a.speed for a in runner.agents.values())+1)
                self.assertTrue(any(e['kind']=='formation_released' for e in runner.events))

    def test_task_area_is_untouched_and_adds_no_arrival_barrier(self):
        a=self.runner();b=self.runner(enabled=False)
        for runner in (a,b):
            for i,agent in enumerate(runner.agents.values()):agent.x=-10-i
        for _ in range(4):a.step();b.step()
        self.assertFalse(a.ingress_formation.plans)
        self.assertEqual(a.behavior.arrivals,b.behavior.arrivals)
        self.assertEqual(a.samples,b.samples)

    def test_actual_ground_slots_converge_after_join_without_teleporting(self):
        runner=self.runner()
        for _ in range(35):runner.step()
        plan=runner.ingress_formation.plans[0]
        leader=runner.agents[plan.leader]
        for pid,agent in runner.agents.items():
            dx,dy,_=plan.offsets[pid]
            self.assertLess(math.hypot(agent.x-leader.x-dx,agent.y-leader.y-dy),4.0)

    def test_single_member_completes_independently(self):
        runner=self.runner();keep='0'
        runner.agents={keep:runner.agents[keep]};runner.behavior.pids=[keep]
        for _ in range(180):
            if runner.step():break
        self.assertFalse(runner.ingress_formation.plans)
        self.assertIn(keep,runner.behavior.arrivals)

    def test_mixed_departure_runs_three_separate_groups(self):
        nav=scene();crew={}
        for kind in ('UGV','QUAV','PLANE'):
            for p,a in agents(kind).items():a.pid=kind+p;crew[a.pid]=a
        behavior=TransitProbe(nav,crew)
        runner=BehaviorRunner(nav,behavior,{p:(a.x,a.y,a.yaw) for p,a in crew.items()},
            speeds={p:a.speed for p,a in crew.items()},
            caps={p:dict(kind=a.kind,can_climb=a.can_climb,start_z=a.z,heading_initialized=True) for p,a in crew.items()},
            formation=True)
        for _ in range(20):runner.step()
        self.assertEqual(len(runner.ingress_formation.plans),3)
        for plan in runner.ingress_formation.plans:
            self.assertEqual(len({runner.agents[p].kind for p in plan.paths}),1)

    def test_all_five_task_area_behaviors_have_identical_samples(self):
        from behaviors import make_behavior
        for kind in ('patrol','recon','blockade','assault','hold'):
            with self.subTest(kind=kind):
                pair=[]
                for enabled in (False,True):
                    nav=scene();pids=['rover_21','rover_22']
                    b=make_behavior(dict(job_id='area',type=kind,pos=[0,0]),nav,pids)
                    runner=BehaviorRunner(nav,b,{p:(-10,i*16-8,0) for i,p in enumerate(pids)},
                        speeds={p:10 for p in pids},caps={p:dict(kind='TANK',payload=8,can_climb=False) for p in pids},
                        formation=enabled)
                    b.set_platform_caps({p:dict(kind='TANK',payload=8,can_climb=False) for p in pids})
                    for _ in range(30):
                        if runner.step():break
                    pair.append(runner)
                self.assertEqual(pair[0].samples,pair[1].samples)
                self.assertEqual(pair[0].behavior.history,pair[1].behavior.history)
                self.assertEqual(pair[0].behavior.metrics,pair[1].behavior.metrics)

    def test_arrival_maneuver_ends_on_existing_task_release(self):
        class Wait(TransitProbe):
            def step(self,poses,t,dt):
                self.cooperative_waiting_pids={'0'} if t<4 else set()
                if t>=4:self.started_at=getattr(self,'started_at',t)
                return dict(targets={p:poses[p][:2] for p in poses},phase='机动',done=t>=5)
        for kind in ('UGV','QUAV','PLANE'):
            with self.subTest(kind=kind):
                runner=self.runner(kind);runner.behavior=Wait(runner.nav,runner.agents)
                runner.ingress_formation.center=(runner.agents['0'].x,runner.agents['0'].y)
                before=(runner.agents['0'].x,runner.agents['0'].y)
                moved=0.0
                for _ in range(4):
                    runner.step()
                    moved=max(moved,math.dist(before,(runner.agents['0'].x,runner.agents['0'].y)))
                self.assertGreater(moved,.01)
                for _ in range(2):runner.step()
                self.assertAlmostEqual(runner.behavior.started_at,4)
                starts=[e for e in runner.events if e['kind']=='formation_wait_started']
                ends=[e for e in runner.events if e['kind']=='formation_wait_finished']
                self.assertEqual(len(starts),1)
                self.assertEqual(ends[0]['reason'],'task_released')

    def returning(self,kind='UGV'):
        nav=scene();fleet=MockFleet(motion='real',nav=nav,formation=True)
        crew=agents(kind,True)
        for i,(p,a) in enumerate(crew.items()):
            fleet.home[p]=(0,i*(20 if kind in ('TANK', 'QUAV') else 10))
            fleet.platforms[p]=dict(pos=(a.x,a.y),z=a.z,yaw=a.yaw,battery=100,active=False,dead=False,
                _motion_v=a.air_v,return_profile=dict(kind=kind,can_climb=a.can_climb,speed=a.speed,
                move_cost=.01,enforce_profiles=True),_mission_budget=MissionBudget(5000,100000,last_end=0))
        fleet.formation_returns.register('task',crew);fleet.traffic=Traffic(fleet)
        return fleet

    def test_ground_and_air_regroup_return_and_complete_recovery(self):
        for kind in ('UGV','TANK','QUAV','PLANE'):
            with self.subTest(kind=kind):
                fleet=self.returning(kind)
                for now in range(1,550):
                    fleet.motion_offsets.clear();fleet.traffic.reset();fleet.step_returns(now,set())
                    if not fleet.returns_pending():break
                self.assertEqual(fleet.formation_returns.started,1)
                self.assertTrue(all(s['status'] in ('returned','recovered') for s in fleet.return_state.values()),fleet.return_state)
                self.assertFalse(fleet.returns_pending())
                self.assertTrue(any(e['kind']=='formation_member_released' for e in fleet.behavior_events))

    def test_early_finish_waits_and_timeout_cannot_hold_forever(self):
        for kind in ('UGV','QUAV','PLANE'):
            with self.subTest(kind=kind):
                fleet=self.returning(kind);fleet.platforms['2']['active']=True
                before=fleet.platforms['0']['pos']
                for now in range(1,12):
                    fleet.motion_offsets.clear();fleet.traffic.reset();fleet.step_returns(now,set())
                self.assertNotEqual(before,fleet.platforms['0']['pos'])
                self.assertTrue(any(e['kind']=='formation_wait_started' for e in fleet.behavior_events))
                self.assertTrue(fleet.formation_returns.crews[0]['finished'])
                self.assertTrue(any(e.get('reason')=='assembly_timeout' for e in fleet.behavior_events))

    def test_reserved_member_does_not_wait_or_block_its_next_task(self):
        fleet=self.returning();fleet.step_returns(1,{'2'})
        self.assertTrue(fleet.formation_returns.crews[0]['finished'])
        self.assertFalse(any(e['kind']=='formation_wait_started' for e in fleet.behavior_events))

    def test_member_loss_during_return_preserves_loss_and_releases_survivors(self):
        fleet=self.returning();fleet.step_returns(1,set())
        self.assertEqual(fleet.formation_returns.started,1)
        fleet.platforms['2']['dead']=True
        fleet.return_state['2']['status']='lost'
        frozen=fleet.platforms['2']['pos']
        fleet.motion_offsets.clear();fleet.traffic.reset();fleet.step_returns(2,set())
        self.assertTrue(fleet.formation_returns.crews[0]['finished'])
        self.assertEqual(fleet.return_state['2']['status'],'lost')
        self.assertEqual(fleet.platforms['2']['pos'],frozen)
        self.assertTrue(any(e.get('reason')=='membership_changed' for e in fleet.behavior_events))

    def test_last_returning_member_keeps_its_route_after_other_members_recover(self):
        fleet=self.returning();fleet.step_returns(1,set())
        crew=fleet.formation_returns.crews[0]
        crew['plan'].released.update(('0','1'))
        for pid in ('0','1'):
            fleet.platforms[pid]['pos']=fleet.home[pid]
            fleet.return_state[pid]['status']='returned'
        fleet.motion_offsets.clear();fleet.traffic.reset();fleet.step_returns(2,set())
        self.assertFalse(crew['finished'])
        self.assertEqual(fleet.return_state['2']['stage'],'formation_return')


if __name__=='__main__':unittest.main()
