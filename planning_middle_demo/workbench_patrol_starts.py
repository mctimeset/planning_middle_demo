"""Prepare derived patrol stations without moving the authored patrol area."""
from copy import deepcopy
from dataclasses import replace
import math

from interop.gate import gate_platform
from interop.message import parse_message
from interop.random_tasks import _prepare_obstacles
from interop.templates import (decompose, patrol_has_loop, patrol_layout_key,
                               patrol_loop, task_polygon, task_route)
from workbench_recon_starts import ReconStartSpace, selected_map_scenario


def automatic_patrol(task):
    return (task.task_type == 'T-PTL' and patrol_has_loop(task)
            and task_route(task) is None
            and bool(task_polygon(task, ('patrol_area', 'area')))
            and (task.params.get('follow_boundary') or 'checkpoints' not in task.params))


class PatrolStartSpace(ReconStartSpace):
    """Use the same footprint, local repair and reachability checks as recon."""
    def __init__(self, task, scenario, *, check_routes=True):
        self.task, self.scenario, self.check_routes = task, scenario, check_routes
        self.area, points, _ = patrol_loop(task)
        self.starts = [list(point) for point in points]
        # Start-station repair validates only this task's geometry.  Cross-area
        # gates are evaluated later by WaveBook and must not require a
        # predecessor task that is intentionally absent from this isolated
        # preview scenario.
        isolated = replace(task, depends_on=[])
        assigned = decompose(replace(scenario, tasks=[isolated]))
        # With fewer members than polygon edges, unoccupied corners still
        # belong to the shared patrol loop and need physical clearance.
        self.slots = [assigned[index % len(assigned)] for index in range(len(points))]
        self.bounds = scenario.meta.get('map_scene_bounds') or scenario.meta.get('scene_bounds')
        self.obstacles = _prepare_obstacles([
            zone['area'].get('polygon', []) if isinstance(zone.get('area'), dict) else zone.get('area', [])
            for zone in scenario.constraints if zone.get('type') == 'no_go'])
        clear_scene = replace(scenario, constraints=[])
        self.eligible = [[p for p in scenario.platforms if gate_platform(p, slot, clear_scene)[0]]
                         for slot in self.slots]
        from motion_contract import envelope
        ground_kinds = {p.platform_class for candidates in self.eligible
                        for p in candidates if not p.is_air}
        self.clearance = max([float(scenario.meta.get('grid_margin_m', 1.5))]
                             + [float(envelope(kind)['footprint_radius_m']) for kind in ground_kinds])
        if ground_kinds and scenario.meta.get('ground_turn_clearance'):
            # The planning grid reserves turning clearance and a cell diagonal.
            # A station in a smaller pocket can pass the body test but have no
            # certified connection to any free planning cell.
            self.clearance += math.sqrt(2) * float(scenario.meta.get('grid_cell_m', 1.0))
        self.router = None
        self.reachable = {}

    def radius(self, index):
        # Every ground member will eventually visit the entire shared loop.
        return self.clearance

    def error(self, index, point, chosen=()):
        return super().error(index, point, chosen).replace('侦察起点', '起巡点').replace(
            '“修正起巡点”', '“试算平台”')

    def fit(self):
        fitted, adjustments = super().fit()
        if (fitted.params['search_points'] == self.starts
                and '_auto_patrol_layout' not in self.task.params):
            # Unrelated edits must not restart an untouched, already-clear
            # legacy patrol merely because preparation adds bookkeeping.
            return self.task, adjustments
        params = dict(self.task.params,
            _auto_patrol_layout=patrol_layout_key(self.task),
            _auto_patrol_checkpoints=deepcopy(fitted.params['search_points']))
        return replace(self.task, params=params), adjustments


def prepare_patrol_starts(message, formation, map_id, *, check_routes=True):
    if not any(task.get('task_type') == 'T-PTL' for task in message.get('tasks', [])):
        return message
    scenario = selected_map_scenario(parse_message(message, formation), map_id)
    updates = {}
    for task in scenario.tasks:
        if automatic_patrol(task):
            fitted, _ = PatrolStartSpace(task, scenario, check_routes=check_routes).fit()
            updates[task.task_id] = fitted.params
    if not updates:
        return message
    result = deepcopy(message)
    for task in result['tasks']:
        if task['task_id'] in updates:
            task['params'] = updates[task['task_id']]
    return result
