"""The five new demo inputs share a real four-class minimum roster."""
from collections import Counter
from copy import deepcopy
import unittest

import workbench_server as backend
from interop.demo_defaults import TASK_FLEETS, task_mix, fleet_task_defaults
from interop.gate import has_capabilities, sensor_ok, motion_ok
from interop.message import parse_message
from interop.templates import decompose
from workbench_task_editor import editor_task_types, TASK_DEFAULTS, EDITOR_TASK_GEOMETRY


PRESETS = ('interop_recon', 'interop_containment', 'interop_patrol',
           'interop_hold', 'interop_asl')
EXPECTED = TASK_FLEETS['T-PTL']


class FleetQuotaTests(unittest.TestCase):
    def assert_quota(self, message, formation):
        scene = parse_message(message, formation)
        slots = decompose(scene)
        expected=TASK_FLEETS[scene.tasks[0].task_type]
        self.assertEqual(len(slots), sum(expected.values()))
        self.assertEqual(Counter(slot.pinned_class for slot in slots), expected)
        for slot in slots:
            self.assertTrue(any(
                platform.platform_class == slot.pinned_class
                and has_capabilities(platform, slot.required_capabilities)
                and platform.payload >= slot.min_payload
                and platform.payload_kg >= slot.payload_required_kg
                and sensor_ok(platform, slot.sensor_required)[0]
                and motion_ok(platform, slot.motion_required)[0]
                for platform in scene.platforms), slot.subtask_id)

    def test_all_presets_and_editor_examples_have_feasible_class_roles(self):
        for preset in PRESETS:
            with self.subTest(preset=preset):
                message, formation = backend.interop_inputs_for(preset)
                before = deepcopy(message['tasks'][0])
                self.assertEqual(before, fleet_task_defaults(before))
                self.assert_quota(message, formation)
                self.assertEqual(message['tasks'][0]['params']['platform_mix'],
                                 task_mix(before['task_type']))
        for kind, spec in editor_task_types().items():
            with self.subTest(editor=kind):
                message, formation = backend.interop_inputs_for('interop_patrol')
                message['tasks'] = [spec['demo']]
                self.assert_quota(message, formation)

    def test_bare_editor_defaults_also_decompose_to_sixteen_seats(self):
        for kind, spec in TASK_DEFAULTS.items():
            with self.subTest(kind=kind):
                message, formation = backend.interop_inputs_for('interop_patrol')
                message['tasks'] = [dict(
                    task_id='NEW', task_type=kind, priority=1,
                    window=dict(start_s=0, end_s=3600), required_capabilities={},
                    target=deepcopy(EDITOR_TASK_GEOMETRY[kind]),
                    **{key: deepcopy(spec[key]) for key in
                       ('min_units', 'max_units', 'params')})]
                self.assert_quota(message, formation)

    def test_busy_runtime_status_does_not_change_the_structural_quota(self):
        message, formation = backend.interop_inputs_for('interop_patrol')
        scene = parse_message(message, formation)
        for platform in scene.platforms:
            platform.status = 'BUSY'
        slots = decompose(scene)
        self.assertEqual(Counter(slot.pinned_class for slot in slots), EXPECTED)

    def test_manual_unit_pin_counts_toward_its_class_quota(self):
        message, formation = backend.interop_inputs_for('interop_patrol')
        scene = parse_message(message, formation)
        task = scene.tasks[0]
        unit = next(platform for platform in scene.platforms
                    if platform.platform_class == 'UGV')
        task.params['start_units'] = [unit.unit_id] + [None]*(task.min_units-1)
        # start_units is a preference; explicit editor slot pins are fixed.
        task.params['_slot_units'] = {'patrol:1/1': unit.unit_id}
        slots = decompose(scene)
        counts = Counter(slot.pinned_class or scene.platform_map[
            slot.pinned_unit].platform_class for slot in slots)
        self.assertEqual(counts, EXPECTED)

    def test_recon_stations_are_unique_and_source_task_is_not_mutated(self):
        raw = backend.read_json(backend.SCENARIO_DIR/'crossroad_recon.message.json')['tasks'][0]
        before = deepcopy(raw)
        task = fleet_task_defaults(raw)
        self.assertEqual(raw, before)
        self.assertEqual(len(set(map(tuple, task['params']['search_points']))), sum(TASK_FLEETS['T-RCN'].values()))
        self.assertNotIn('search_starts', task['params'])

    def test_five_clear_map_plans_use_sixteen_distinct_devices(self):
        from interop.demo_defaults import fit_demo_area_defaults
        from interop.scheduler import Planner
        for preset in PRESETS:
            with self.subTest(preset=preset):
                message,formation=backend.interop_inputs_for(preset)
                message=fit_demo_area_defaults(message,[-2000,-2500,2000,2500])
                formation['constraints']=[]
                formation['meta'].update(grid_bounds_m=[-2000,-2500,2000,2500],
                                         grid_cell_m=5,grid_margin_m=1)
                scene=parse_message(message,formation)
                plan=Planner(scene).plan()
                self.assertFalse(plan.unassigned)
                expected=TASK_FLEETS[scene.tasks[0].task_type]
                self.assertEqual(len({row.unit_id for row in plan.assignments}),sum(expected.values()))
                self.assertEqual(Counter(scene.platform_map[row.unit_id].platform_class
                                         for row in plan.assignments),expected)

    def test_hold_standby_members_use_separate_shared_plan_and_runtime_berths(self):
        import math
        from behaviors import make_behavior
        from city_nav import NavMap
        from interop.random_tasks import _clear_points
        from interop.runtime import _hld_behavior_params
        from motion_contract import envelope
        message,formation=backend.interop_inputs_for('interop_hold')
        scene=parse_message(message,formation)
        slots=decompose(scene)
        ground=[slot for slot in slots if slot.required_domain != 'air']
        points=[slot.target['point'] for slot in ground]
        self.assertEqual(len(set(map(tuple,points))),sum(TASK_FLEETS['T-HLD'].get(k,0) for k in ('UGV','TANK')))
        minimum=2*envelope('TANK')['footprint_radius_m']+1
        self.assertTrue(all(math.dist(a,b) >= minimum-1e-5
                            for i,a in enumerate(points) for b in points[i+1:]))
        roles={'p%d'%i:slot.role for i,slot in enumerate(slots)}
        params=_hld_behavior_params(scene.tasks[0]);params['roles']=roles
        behavior=make_behavior(dict(job_id='hold',type='hold',pos=[0,0]),
            NavMap((-1000,-1000,1000,1000),[]),list(roles),params)
        checked=list(_clear_points(message['tasks'][0]))
        for i,slot in reversed(list(enumerate(slots))):
            if slot.role.startswith('reserve:'):
                self.assertLess(math.dist(behavior._station_of('p%d'%i),slot.target['point']),.001)
                self.assertIn(slot.target['point'],checked)


if __name__ == '__main__':
    unittest.main()
