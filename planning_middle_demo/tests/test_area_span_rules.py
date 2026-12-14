# -*- coding: utf-8 -*-
"""Stage-3 area spans derive from profiles and task tempo, never magic."""
import math
import unittest
from copy import deepcopy

from interop.demo_defaults import (AREA_DEFAULT_SPANS_M, AREA_SPAN_RULES,
                                   _configured_span, _record_area_defaults,
                                   area_span_components_m, default_span_m,
                                   fit_demo_area_defaults)
from interop.platform_profiles import motion_spec_for, planning_for


def width(points):
    return max(
        max(point[i] for point in points) - min(point[i] for point in points)
        for i in (0, 1)
    )


def square(kind, span):
    key = {'T-RCN': 'area', 'T-SEC': 'defense_area',
           'T-PTL': 'patrol_area'}[kind]
    return dict(
        task_id='task-1', task_type=kind,
        target={key: [[-span / 2.0, -span / 2.0], [span / 2.0, -span / 2.0],
                      [span / 2.0, span / 2.0], [-span / 2.0, span / 2.0]]},
        params=dict(platform_mix=dict(
            mode='quota', classes=['UGV', 'TANK', 'QUAV'],
            counts=dict(UGV=2, TANK=1, QUAV=1))),
    )


class AreaSpanRuleTests(unittest.TestCase):
    def test_spans_expand_from_historical_minimum_only(self):
        for kind, minimum in (('T-RCN', 800.0), ('T-SEC', 620.0),
                              ('T-PTL', 550.0)):
            self.assertGreaterEqual(AREA_DEFAULT_SPANS_M[kind], minimum)
        self.assertEqual(AREA_DEFAULT_SPANS_M, {
            'T-RCN': 800.0, 'T-SEC': 620.0, 'T-PTL': 550.0})

    def test_point_tasks_are_not_resized_by_area_defaults(self):
        point = dict(
            task_id='point', task_type='T-HLD',
            target=dict(key_point=[123.0, 456.0]),
            params=dict(platform_mix=dict(counts=dict(UGV=2))))
        original = deepcopy(point)
        fitted = fit_demo_area_defaults(
            dict(tasks=[point]), [-1600, -1600, 1600, 1600])
        self.assertEqual(fitted['tasks'][0], original)

    def test_crossing_budget_uses_the_fastest_ground_class(self):
        # Air-only recon uses the aircraft transit budget as its fallback.
        for kind, ground in (('T-RCN', 'QUAV'), ('T-SEC', 'TANK'),
                             ('T-PTL', 'UGV')):
            fastest = float(motion_spec_for(ground)['max_speed_mps'])
            parts = area_span_components_m(kind)
            self.assertAlmostEqual(
                parts['traverse'],
                fastest * AREA_SPAN_RULES[kind]['traverse_s'], places=6)
            self.assertGreaterEqual(default_span_m(kind),
                                    parts['traverse'] - 1e-6)

    def test_plane_turn_diameter_is_a_lower_bound(self):
        task = square('T-PTL', 360.0)
        task['params']['platform_mix'] = dict(
            mode='quota', classes=['UGV', 'PLANE'],
            counts=dict(UGV=1, PLANE=1))
        components = area_span_components_m('T-PTL', task)
        self.assertAlmostEqual(
            components['turn'],
            2.0 * float(planning_for('PLANE')['min_turn_radius_ref_m']),
            places=6)
        self.assertGreaterEqual(default_span_m('T-PTL', task),
                                components['turn'] - 1e-6)

    def test_map_cap_still_clips_small_maps(self):
        for kind, short in (('T-RCN', 500.0), ('T-SEC', 500.0),
                            ('T-PTL', 300.0)):
            rule = AREA_SPAN_RULES[kind]
            half = short / 2.0
            span = _configured_span(dict(task_type=kind),
                                    [-half, -half, half, half])
            self.assertAlmostEqual(span, rule['map_cap'] * short, places=6)

    def test_fit_expands_untouched_zone_and_keeps_custom_edit(self):
        message = _record_area_defaults({'tasks': [square('T-SEC', 320.0)]})
        fitted = fit_demo_area_defaults(message, [-1600, -1600, 1600, 1600])
        polygon = fitted['tasks'][0]['target']['defense_area']
        self.assertAlmostEqual(width(polygon), AREA_DEFAULT_SPANS_M['T-SEC'],
                               places=6)

        edited = deepcopy(fitted)
        edited['tasks'][0]['target']['defense_area'][0][0] -= 7.0
        kept = fit_demo_area_defaults(edited, [-1600, -1600, 1600, 1600])
        self.assertEqual(kept, edited)

    def test_editor_template_matches_the_shared_span(self):
        from workbench_task_editor import EDITOR_TASK_GEOMETRY
        for kind, key in (('T-RCN', 'area'), ('T-SEC', 'defense_area'),
                          ('T-PTL', 'patrol_area')):
            self.assertTrue(math.isclose(
                width(EDITOR_TASK_GEOMETRY[kind][key]),
                AREA_DEFAULT_SPANS_M[kind], rel_tol=0.0, abs_tol=1e-9))

    def test_patrol_lane_flies_at_the_slowest_ground_pace(self):
        task = square('T-PTL', 720.0)
        task['params']['platform_mix'] = dict(
            mode='quota', classes=['UGV', 'QUAV'],
            counts=dict(UGV=2, QUAV=1))
        message = _record_area_defaults(
            {'tasks': [task]})
        fitted = fit_demo_area_defaults(
            message, [-1600, -1600, 1600, 1600])
        task = fitted['tasks'][0]
        self.assertAlmostEqual(
            width(task['target']['patrol_area']),
            AREA_DEFAULT_SPANS_M['T-PTL'], places=6)
        self.assertAlmostEqual(
            task['params']['air_patrol_speed_mps'],
            float(motion_spec_for('UGV')['max_speed_mps']), places=6)


class PatrolCirclingAcceptanceTests(unittest.TestCase):
    def test_quadrotor_holds_instead_of_orbiting_while_ground_finishes(self):
        from copy import deepcopy
        import workbench_server as backend
        from interop.message import parse_message
        from interop.runtime import (InteropPlanner, nav_from_scenario,
                                     to_v2_dict)
        from run_demo_v2 import simulate

        message, formation = backend.interop_inputs_for('interop_patrol')
        message = fit_demo_area_defaults(
            message, [-1600, -1600, 1600, 1600])
        formation['constraints'] = []
        formation['meta'] = dict(
            grid_bounds_m=[-1600, -1600, 1600, 1600], grid_cell_m=8,
            cell_size_m=1, enforce_platform_profiles=True,
            enforce_air_turns=True, motion_model='acceleration_limited')
        parsed = parse_message(deepcopy(message), deepcopy(formation))
        v2 = to_v2_dict(parsed, message, formation)
        planner = InteropPlanner(parsed, data=v2)
        nav = nav_from_scenario(parsed)
        tracks = {}

        def record(pid, t, dt, phase, before, after, command):
            row = tracks.setdefault(pid, dict(path=0.0, net_yaw=0.0))
            row['path'] += math.dist(before[:2], after[:2])
            delta = after[3] - before[3]
            while delta > math.pi:
                delta -= 2 * math.pi
            while delta <= -math.pi:
                delta += 2 * math.pi
            row['net_yaw'] += delta

        def attach(core, fleet, now):
            fleet.motion_recorder = record

        report, _audit = simulate(
            v2, motion='real', behavior=True, nav=nav, planner=planner,
            max_ticks=900, before_tick=attach, formation=True)
        self.assertTrue(report['all_succeeded'])
        kinds = {item['pid']: item.get('kind')
                 for item in report.get('platforms', ())}
        quav = [pid for pid in tracks if kinds.get(pid) == 'QUAV']
        self.assertTrue(quav, report.get('platforms'))
        row = tracks[quav[0]]
        revolutions = abs(row['net_yaw']) / (2.0 * math.pi)
        self.assertLess(revolutions, 4.0, (quav, row))
        self.assertLess(row['path'], 2200.0 * AREA_DEFAULT_SPANS_M['T-PTL'] / 360.0,
                        (quav, row))


if __name__ == '__main__':
    unittest.main()
