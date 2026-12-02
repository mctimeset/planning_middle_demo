"""Synchronization must be feasible after waiting, not just for each arrival."""
import math
from types import SimpleNamespace as NS
import unittest
from interop.scheduler import Planner
from motion_contract import MissionBudget


class SynchronizedBudgetTests(unittest.TestCase):
    def make_planner(self):
        planner=object.__new__(Planner)
        units=[NS(unit_id='slow',platform_class='UGV',status='READY'),
               NS(unit_id='q1',platform_class='QUAV',status='READY'),
               NS(unit_id='q2',platform_class='QUAV',status='READY')]
        planner.scenario=NS(platforms=units,cell_size_m=1,meta={})
        planner.states={
            unit.unit_id:NS(position=(0,float(index)),free_s=0)
            for index,unit in enumerate(units)}
        planner.subtasks=[NS(
            subtask_id='A-'+str(i),parent_task_id='A',
            coordination=['simultaneous_arrival'],window_start_s=0,
            target={'point':[0,float(i)]},pinned_class=None)
            for i in range(2)]
        planner.assignments=[];planner.group_solved=set();planner.group_assign={}
        planner.group_rejects={};planner.group_start={};planner.reserved={};planner.explain=[]
        # These focused grouping tests supply their own exact evaluator. Give
        # the lightweight screen a real proximity proxy instead of forcing it
        # to impersonate every parsed task/platform field.
        def bound(slot, unit, dep_ready, start_override=None, **kwargs):
            state = planner.states[unit.unit_id]
            point = slot.target['point']
            return (math.dist(state.position, point), ('OK', ''))
        planner._candidate_bound = bound
        def evaluate(slot,unit,dep_ready,start_override=None,**kwargs):
            arrival=500 if unit.unit_id=='slow' else 10
            start=max(arrival,start_override or 0)
            if unit.platform_class=='QUAV' and start>100:
                return None,('MISSION_TIME','waiting exceeds battery budget')
            candidate=(1,unit.unit_id,unit,NS(free_s=0),0,arrival,start,start+20,None,None,0,0)
            return candidate,('OK','')
        planner._evaluate_platform=evaluate
        return planner

    def test_waiting_for_slow_class_rematches_to_complete_feasible_group(self):
        planner=self.make_planner()
        planner._solve_group('A',0)
        self.assertEqual(len(planner.group_assign),2)
        self.assertEqual({unit for unit,_ in planner.group_assign.values()},{'q1','q2'})
        self.assertEqual(planner.group_start['A'],10)
        self.assertTrue(any('同步等待预算' in s for s in planner.explain))

    def test_uncertified_fixed_wing_never_enters_group_route_search(self):
        planner=self.make_planner()
        for unit in planner.scenario.platforms:
            unit.platform_class='PLANE'
        planner.scenario.meta={'takeoff_clearance':dict(
            algorithm='fixed-wing-recovery-disc-v2',validated_units=['q1','q2'])}
        evaluated=[]
        evaluate=planner._evaluate_platform
        def recorded(slot,unit,*args,**kwargs):
            evaluated.append(unit.unit_id)
            return evaluate(slot,unit,*args,**kwargs)
        planner._evaluate_platform=recorded
        planner._solve_group('A',0)
        self.assertEqual({unit for unit,_ in planner.group_assign.values()},{'q1','q2'})
        self.assertNotIn('slow',evaluated)

    def test_replacement_common_start_is_rechecked_before_reserving(self):
        planner = self.make_planner()
        def evaluate(slot, unit, dep_ready, start_override=None, **kwargs):
            arrival = {'slow': 500, 'q1': 10, 'q2': 600}[unit.unit_id]
            start = max(arrival, start_override or 0)
            if ((unit.unit_id == 'q1' and start > 100)
                    or (unit.unit_id == 'q2'
                        and start_override is not None and start_override > 550)):
                return None, ('MISSION_TIME', 'common start exceeds budget')
            return ((1, unit.unit_id, unit, NS(free_s=0), 0, arrival,
                     start, start + 20, None, None, 0, 0), ('OK', ''))
        planner._evaluate_platform = evaluate
        planner._solve_group('A', 0)
        self.assertFalse(planner.group_assign)
        self.assertFalse(planner.reserved)
        self.assertNotIn('A', planner.group_start)
        self.assertEqual(planner.group_rejects['A-0']['协同等待'][0], 'MISSION_TIME')

    def test_infeasible_wait_reports_budget_instead_of_old_initial_rejection(self):
        planner=self.make_planner()
        planner.scenario.platforms=planner.scenario.platforms[:2]
        planner._solve_group('A',0)
        self.assertFalse(planner.group_assign)
        self.assertEqual(planner.group_rejects['A-0']['协同等待'][0],'MISSION_TIME')

    def test_infeasible_near_pool_retries_farther_platforms(self):
        planner = self.make_planner()
        units = [NS(unit_id='u%d' % index, platform_class='UGV',
                    status='READY') for index in range(6)]
        planner.scenario.platforms = units
        planner.states = {
            unit.unit_id: NS(position=(index * 10.0, 0), free_s=0)
            for index, unit in enumerate(units)
        }
        for slot in planner.subtasks:
            slot.pinned_class = 'UGV'

        evaluated = []
        def evaluate(slot, unit, dep_ready, start_override=None, **kwargs):
            evaluated.append((slot.subtask_id, unit.unit_id, start_override))
            if unit.unit_id not in ('u0', 'u5'):
                return None, ('NO_ROUTE', 'nearest candidates are blocked')
            start = max(10, start_override or 0)
            return ((1, unit.unit_id, unit, NS(free_s=0), 0, 10,
                     start, start + 20, None, None, 0, 0), ('OK', ''))

        planner._evaluate_platform = evaluate
        planner._solve_group('A', 0)
        self.assertEqual({unit for unit, _ in planner.group_assign.values()},
                         {'u0', 'u5'})
        self.assertEqual(len(evaluated), len(set(evaluated)))

    def test_unpinned_group_prefilters_proximity_and_class_candidates(self):
        planner=object.__new__(Planner)
        units=[NS(unit_id='u%02d'%index,
                  platform_class=('UGV','TANK','PLANE','QUAV')[index%4],
                  status='READY') for index in range(40)]
        planner.scenario=NS(platforms=units,cell_size_m=1)
        planner.states={
            unit.unit_id:NS(position=(float(index),float(index//4)))
            for index,unit in enumerate(units)}
        group=[NS(subtask_id='A-'+str(index),parent_task_id='A',
                  target={'point':[index,0]},pinned_class=None)
               for index in range(4)]
        columns=planner._group_candidate_columns(group,units)
        self.assertEqual(len(columns),len(group))
        self.assertTrue(all(row==columns[0] for row in columns))
        self.assertLess(len(columns[0]),len(units))
        kinds={units[index].platform_class for index in columns[0]}
        self.assertEqual(kinds,{'UGV','TANK','PLANE','QUAV'})

    def test_expected_class_filter_does_not_hide_the_actual_failure(self):
        planner=object.__new__(Planner)
        rejects={('other-%d'%index):('PINNED','该席位要求 PLANE 类平台')
                 for index in range(40)}
        rejects['plane']=('TURN_RADIUS','巡逻区容不下固定翼转弯')
        reason, detail=planner._aggregate_rejections(rejects)
        self.assertEqual(reason,'TURN_RADIUS')
        self.assertIn('plane:',detail)
        self.assertNotIn('other-',detail)

    def test_reused_motion_estimates_invalidate_on_profile_or_heading_change(self):
        planner=object.__new__(Planner);calls=[]
        def integrate(path,unit,heading,speed):
            calls.append((heading,unit.motion_spec.copy()))
            return NS(duration_s=speed,final_heading=heading,samples=[])
        planner.simulate_path=integrate
        unit=NS(unit_id='q1',motion_spec={'max_speed_mps':8})
        path=[[0,0],[100,0]]
        first=planner._motion_plan(path,unit,0,8)
        self.assertIs(first,planner._motion_plan(path,unit,0,8))
        planner._motion_plan(path,unit,1,8)
        unit.motion_spec['max_speed_mps']=7
        planner._motion_plan(path,unit,0,8)
        self.assertEqual(len(calls),3)

    def test_stoppable_quad_waits_without_spending_flight_budget(self):
        unit=NS(motion_spec={'can_stop_on_route':True},speed_mps=8)
        self.assertEqual(Planner._synchronization_wait_cost(unit,300), (0,0))

    def test_fixed_wing_air_wait_still_spends_flight_budget(self):
        unit=NS(motion_spec={'can_stop_on_route':False},speed_mps=45)
        path_m,time_s=Planner._synchronization_wait_cost(unit,300)
        self.assertEqual(path_m,13500)
        self.assertEqual(time_s,300)

    def test_runtime_budget_pauses_across_cooperative_wait(self):
        budget=MissionBudget(10,20,last_end=0)
        budget.pause_until(7)
        budget.charge(9,(0,0,0,0),(2,0,0,0))
        self.assertEqual(budget.used_time,2)
        self.assertEqual(budget.used_path,2)
