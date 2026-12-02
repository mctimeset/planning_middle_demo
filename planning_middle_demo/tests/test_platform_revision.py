"""Reference agreement, body geometry, continuous bends and small defaults."""
from collections import Counter
import json
import math
from pathlib import Path
import unittest
from unittest.mock import patch

from interop.demo_defaults import TASK_FLEETS
from interop.message import parse_message
from interop.platform_profiles import profile_for, editor_profiles, physical_for
from interop.templates import decompose

ROOT=Path(__file__).resolve().parents[1]


class PlatformRevisionTests(unittest.TestCase):
    def test_reference_copy_and_all_physical_records_agree(self):
        from tools.sync_platform_parameters import restore
        original=ROOT.parents[2]/'相关定义文件/平台参数/基于新版对旧版的修改/平台规划参数_标准化修订版.json'
        local=ROOT/'config/platform_parameter_reference.json'
        self.assertEqual(original.read_bytes(),local.read_bytes())
        reference=restore(json.loads(local.read_text(encoding='utf8')))
        by_id={p['platform_id']:p for p in reference['platforms']}
        for kind in ('UGV','TANK','PLANE','QUAV'):
            p=profile_for(kind);physical=physical_for(kind)
            self.assertEqual(p['model'],by_id[p['platform_id']]['model'])
            for section in ('basic_parameters','kinematic_parameters','supplementary_parameters'):
                for key,r in by_id[p['platform_id']][section].items():
                    if r['value'] is not None or section!='kinematic_parameters':
                        self.assertEqual(p[section][key],r)
                    self.assertEqual(physical[section][key],p[section][key]['value'])

    def test_numeric_json_precision_and_internal_values_are_both_retained(self):
        def check(value):
            if isinstance(value,dict):
                for item in value.values():check(item)
            elif isinstance(value,list):
                for item in value:check(item)
            elif type(value) is float:self.assertEqual(round(value,2),value)
        for name in ('platform_parameter_reference.json','platform_planning_profiles.json','platform_references.json'):
            check(json.loads((ROOT/'config'/name).read_text(encoding='utf8')))
        self.assertEqual(profile_for('QUAV')['envelope']['height_m'],.145)
        self.assertEqual(physical_for('TANK')['basic_parameters']['combat_mass'],66768.796864)

    def test_dimensions_and_unknowns_keep_their_actual_meanings(self):
        expected={'UGV':(2.5,2.1,1.16),'TANK':(9.7,3.7,3.09),'PLANE':(2.5,4.8,4.1),'QUAV':(.79,.65,.145)}
        for kind,dims in expected.items():
            body=profile_for(kind)['envelope']
            self.assertEqual(tuple(body[k] for k in ('length_m','width_m','height_m')),dims)
            self.assertAlmostEqual(body['footprint_radius_m'],math.hypot(*dims[:2])/2+body['horizontal_margin_m'])
        self.assertIsNone(physical_for('PLANE')['basic_parameters']['height'])
        self.assertIn('碰撞代理',profile_for('PLANE')['model_configuration_note'])

    def test_workbench_catalog_uses_the_same_four_profiles(self):
        for kind,entry in editor_profiles().items():
            p=profile_for(kind)
            self.assertEqual(entry['model'],p['model'])
            self.assertEqual(entry['envelope'],p['envelope'])
            self.assertEqual(entry['speed_mps'],p['planning']['planning_speed_mps'])
            self.assertTrue(any(x['key'].startswith('basic_parameters.') for x in entry['parameters']))

    def test_five_defaults_preserve_complete_role_assignments(self):
        import workbench_server as backend
        for preset in ('interop_recon','interop_containment','interop_patrol','interop_asl','interop_hold'):
            message,formation=backend.interop_inputs_for(preset)
            kind=message['tasks'][0]['task_type'];expected=TASK_FLEETS[kind]
            scenario=parse_message(message,formation);slots=decompose(scenario)
            self.assertEqual(len(slots),sum(expected.values()))
            self.assertEqual(Counter(s.pinned_class for s in slots),expected)
            if kind=='T-HLD':self.assertEqual(sum(s.role.startswith('post:') for s in slots),4)
            if kind=='T-SEC':
                self.assertEqual(sum(s.role.startswith('gate:') for s in slots),2)
                self.assertTrue(any(s.role.startswith('intercept:') for s in slots))
            if kind=='T-ASL':self.assertEqual({s.role.split(':')[0] for s in slots},{'scout','assault','assessor'})

    def test_edit_before_run_does_not_search_or_start_a_plan(self):
        import workbench_server as backend
        from workbench_browser import configuration
        with (patch('interop.scheduler.Planner.plan',side_effect=AssertionError('unexpected planning')),
              patch('interop.routing.Router.route',side_effect=AssertionError('unexpected path search'))):
            result=configuration(backend,'interop_recon',map_id='mixed',defer_placement=True)
        self.assertTrue(result['editable'])
        self.assertEqual(set(result['platform_profiles']),{'UGV','TANK','PLANE','QUAV'})

    def test_real_bends_do_not_stop_or_violate_body_clearance(self):
        from tools.benchmark_ground_turning import run
        from interop.routing import Router
        from continuous_motion import advance
        for kind in ('UGV','TANK'):
            result=run(kind,Router,advance)
            self.assertTrue(result['completed'])
            self.assertEqual(result['midroute_stops'],0)
            self.assertEqual(result['stationary_turn_ticks'],0)
            self.assertEqual(result['clearance_violations'],0)
            self.assertLess(result['max_yaw_step_rad'],.08)


    def test_completed_summary_matches_reference_workbench_and_runtime(self):
        from tools.sync_platform_parameters import restore
        from interop.platform_profiles import motion_spec_for
        from vehicle_kinematics import limits_for,clamp_longitudinal_speed
        path=ROOT.parents[2]/'相关定义文件/平台参数/基于新版对旧版的修改/平台路径规划参数汇总_精简版.json'
        self.assertEqual(path.read_bytes(),(ROOT/'config/platform_planning_summary.json').read_bytes())
        data=restore(json.loads(path.read_text(encoding='utf8')))
        for item in data['platforms']:
            kind={'MBT':'TANK','FWUAV':'PLANE'}.get(item['platform_id'],item['platform_id'])
            profile=profile_for(kind);motion=motion_spec_for(kind);limits=limits_for(kind)
            for section in ('planning','turning_rule','envelope','terrain','flight','launch_recovery'):
                if section in item:self.assertEqual(profile[section],item[section])
            self.assertEqual(limits.max_reverse_speed,item['planning']['max_reverse_speed_mps'])
            self.assertEqual(motion['max_reverse_speed_mps'],limits.max_reverse_speed)
            self.assertEqual(clamp_longitudinal_speed(kind,-999),-limits.max_reverse_speed)
            self.assertEqual(clamp_longitudinal_speed(kind,999),limits.max_speed)
            self.assertTrue(any(r['key']=='planning_summary.planning.max_reverse_speed_mps' for r in editor_profiles()[kind]['parameters']))
        self.assertEqual(physical_for('UGV')['kinematic_parameters']['max_reverse_speed'],2.78)
        self.assertEqual(physical_for('TANK')['kinematic_parameters']['max_reverse_speed'],6.94)

    def test_signed_command_output_obeys_reverse_limit(self):
        from types import SimpleNamespace as NS
        from interop.execution import _command
        p=NS(platform_class='UGV',robot_id=1,topic='/test',speed_mps=5)
        a=NS(unit_id='u1',subtask_id='t1')
        self.assertEqual(_command(p,a,'TRANSIT',0,1,-100).linear_x,-2.78)


if __name__=='__main__':unittest.main()
