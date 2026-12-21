"""Map-aware placement and validation of concrete recon execution stations."""
from copy import deepcopy
from dataclasses import replace
import math

from interop.gate import gate_platform
from interop.geometry import point_in_polygon
from interop.message import parse_message
from interop.random_tasks import _prepare_obstacles, _point_is_clear
from interop.templates import decompose, recon_start_points, task_polygon


def selected_map_scenario(scenario, map_id):
    """Read the selected map without deploying/moving the editable fleet."""
    if not map_id or map_id == 'source':
        return scenario
    if scenario.meta.get('map_id') == map_id and any(
            str(zone.get('source', '')).startswith('urban_map:') for zone in scenario.constraints):
        return scenario
    from interop.urban_maps import _map_items, load_map
    geometry = _map_items(map_id)
    constraints = [zone for zone in scenario.constraints
                   if not str(zone.get('source', '')).startswith('urban_map:')]
    constraints += [dict(type='no_go', area={'polygon': item['polygon']},
        applies_to=item.get('applies_to', 'all'), height_m=item.get('height_m'),
        constraint_id=item.get('id', 'map'), source='urban_map:'+map_id)
        for item in geometry.get('obstacles', [])]
    meta = dict(scenario.meta, map_id=map_id, map_scene_bounds=geometry['bounds'])
    if map_id in ('overture_full', 'overture_local'):
        meta.update(load_map(map_id).get('runtime', {}))
        meta['grid_bounds_m'] = list(geometry['bounds'])
    return replace(scenario, constraints=constraints, meta=meta)


class ReconStartSpace:
    def __init__(self, task, scenario, *, check_routes=True):
        from interop.dual_team import placement_scene
        scenario = placement_scene(task, scenario)
        self.task, self.scenario, self.check_routes = task, scenario, check_routes
        self.starts = [list(point) for _, point in recon_start_points(task)]
        self.area = task_polygon(task, ('area',))
        # Per-task station repair does not execute the cross-area task graph.
        # Keeping a predecessor reference here would make an isolated geometry
        # scene fail before the full five-task scenario reaches WaveBook.
        isolated = replace(task, depends_on=[])
        self.slots = decompose(replace(scenario, tasks=[isolated]))
        self.bounds = scenario.meta.get('map_scene_bounds') or scenario.meta.get('scene_bounds')
        self.obstacles = _prepare_obstacles([
            zone['area'].get('polygon', []) if isinstance(zone.get('area'), dict) else zone.get('area', [])
            for zone in scenario.constraints if zone.get('type') == 'no_go'])
        # Eligibility is independent of the invalid point being repaired.
        clear_scene = replace(scenario, constraints=[])
        self.eligible = [[p for p in scenario.platforms if gate_platform(p, slot, clear_scene)[0]]
                         for slot in self.slots]
        self.router = None
        self.reachable = {}

    def radius(self, index):
        from motion_contract import envelope
        margin = float(self.scenario.meta.get('grid_margin_m', 1.5))
        candidates = self.eligible[index]
        ground = [p for p in candidates if not p.is_air]
        if ground and not any(p.is_air for p in candidates):
            return max(margin, min(float(envelope(p.platform_class)['footprint_radius_m'])
                                   for p in ground))
        return margin

    def error(self, index, point, chosen=()):
        slot = self.slots[index]
        label = '%s · 侦察起点 %d（%s）' % (
            self.task.task_id, index + 1, slot.pinned_class or slot.required_domain or '自动选类')
        radius = self.radius(index)
        if not self.area or not point_in_polygon(point, self.area):
            return label + '须位于任务区域内'
        if self.bounds and not (self.bounds[0]+radius <= point[0] <= self.bounds[2]-radius
                               and self.bounds[1]+radius <= point[1] <= self.bounds[3]-radius):
            return label + '距地图边界过近'
        if not _point_is_clear(point, self.obstacles, radius):
            return label + '位于建筑/禁入区内或平台净空不足；请使用“修正侦察起点”'
        if any(math.dist(point, previous) <= radius + self.radius(other)
               for other, previous in enumerate(chosen)):
            return label + '与其他侦察起点距离不足'
        candidates = self.eligible[index]
        if not candidates:
            return label + '没有符合类别、能力及状态要求的可用平台'
        if self.check_routes and not any(p.is_air for p in candidates):
            from interop.routing import Router, NoRouteError
            if self.router is None:
                self.router = Router(self.scenario, self.slots)
            for platform in candidates:
                key = (platform.unit_id, tuple(point))
                if key not in self.reachable:
                    try:
                        self.reachable[key] = (
                            self.router.profile_segment_free(point, point, platform)
                            and self.router.connected_points(platform.position, point, platform))
                    except NoRouteError:
                        self.reachable[key] = False
                if self.reachable[key]:
                    return ''
            return label + '无法从符合要求的地面平台当前位置到达；请使用“修正侦察起点”'
        return ''

    def fit(self):
        chosen, adjustments = [], []
        for index, point in enumerate(self.starts):
            candidate = point
            if not self.eligible[index]:
                raise ValueError(self.error(index, point, chosen))
            if self.error(index, candidate, chosen):
                candidate = None
                for distance in (5, 10, 15, 20, 30, 40, 60, 80, 120, 180, 250):
                    for direction in range(32):
                        angle = direction * math.pi / 16
                        probe = [round(point[0]+distance*math.cos(angle), 3),
                                 round(point[1]+distance*math.sin(angle), 3)]
                        if not self.error(index, probe, chosen):
                            candidate = probe
                            break
                    if candidate is not None:
                        break
                if candidate is None:
                    raise ValueError(self.error(index, point, chosen)
                                     + '；原区域内250米范围未找到有净空且可达的替代点，请调整区域或配额')
                adjustments.append(dict(index=index+1, slot=self.slots[index].subtask_id,
                                        original=list(point), point=list(candidate)))
            chosen.append(list(candidate))
        params = dict(self.task.params)
        if 'search_starts' in params and 'search_points' not in params:
            # Interface-generated sectors retain unit preferences and world Z.
            starts = {}
            for key, point in zip(params['search_starts'], chosen):
                raw = params['search_starts'][key]
                height = ([raw['z']] if 'z' in raw else []) if isinstance(raw, dict) else list(raw[2:])
                starts[key] = list(point) + height
            params.update(search_starts=starts, _auto_search_starts=deepcopy(starts))
        else:
            params.update(search_points=chosen, _auto_search_points=deepcopy(chosen))
        params.pop('_manual_search_points', None)
        if adjustments:
            params['_recon_start_adjustments'] = adjustments
        return replace(self.task, params=params), adjustments

    def validate(self):
        chosen = []
        for index, point in enumerate(self.starts):
            error = self.error(index, point, chosen)
            if error:
                raise ValueError(error)
            chosen.append(point)


def resize_generated_recon_starts(task, *, force=False):
    """Resize derived stations before decomposition checks their cardinality."""
    points = task.params.get('search_points')
    generated = task.params.get('_auto_search_points')
    automatic = (task.params.get('_manual_search_points') is not True
                 and isinstance(generated, list) and generated == points)
    if (task.task_type != 'T-RCN' or not isinstance(points, list)
            or len(points) == task.min_units or not (force or automatic)):
        return task
    area = task_polygon(task, ('area',))
    if not area:
        return task
    from interop.demo_defaults import recon_search_points
    points = recon_search_points(area, task.min_units)
    params = dict(task.params, search_points=points, _auto_search_points=deepcopy(points))
    params.pop('_manual_search_points', None)
    params.pop('_recon_start_adjustments', None)
    return replace(task, params=params)


def prepare_recon_starts(message, formation, map_id, *, check_routes=True):
    """Repair explicitly generated stations; reject invalid authored stations."""
    tasks = [t for t in message.get('tasks', []) if t.get('task_type') == 'T-RCN'
             and ('search_points' in t.get('params', {}) or 'search_starts' in t.get('params', {}))]
    if not tasks:
        return message
    scenario = selected_map_scenario(parse_message(message, formation), map_id)
    scenario = replace(scenario, tasks=[resize_generated_recon_starts(task)
                                        for task in scenario.tasks])
    updates = {}
    for task in scenario.tasks:
        if task.task_type != 'T-RCN' or not (
                'search_points' in task.params or 'search_starts' in task.params):
            continue
        space = ReconStartSpace(task, scenario, check_routes=check_routes)
        generated = task.params.get('_auto_search_points')
        named = task.params.get('_auto_search_starts')
        if (task.params.get('_manual_search_points') is not True and (
                isinstance(generated, list) and generated == task.params.get('search_points') or
                isinstance(named, dict) and named == task.params.get('search_starts'))):
            repaired, _ = space.fit()
            updates[task.task_id] = repaired.params
        else:
            space.validate()
    result = deepcopy(message)
    for task in result['tasks']:
        if task['task_id'] in updates:
            task['params'] = deepcopy(updates[task['task_id']])
    return result
