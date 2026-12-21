"""Map placement and planning preview for the workbench configuration editor."""

from copy import deepcopy
from dataclasses import replace
from math import dist, isfinite

import city_nav
from interop.gate import gate_platform
from interop.message import parse_message, target_points
from interop.runtime import OBJECTIVE_MAP
from interop.scheduler import Planner
from interop.templates import as_polygon, patrol_has_loop, patrol_loop, slot_keys, task_polygon
from workbench_target_editor import apply_targets, editor_targets


AREA_KEYS = ('area', 'patrol_area', 'defense_area', 'sector')
POINT_KEYS = {'point', 'key_point'}
POINT_LIST_PARAMS = ('checkpoints', 'search_points', 'entry_points', 'defense_positions',
                     'support_points', 'handover_points')
POINT_PARAMS = ('assembly_point', 'intercept_post', 'reserve_post', 'reserve_point',
                'relay_point', 'staging_center', 'assessment_post', 'withdraw_point')


def _check_settings(task):
    from behaviors import CN_AUTHORITY, CN_LEVELS, CN_OBJECTIVES, HL_CRITERIA

    params = task.params
    task_type = task.task_type

    def number(key, label, minimum, maximum=float('inf'), *, strict=False):
        if key not in params:
            return
        value = params[key]
        if (type(value) not in (int, float) or not isfinite(value) or value > maximum
                or (value <= minimum if strict else value < minimum)):
            bounds = ('大于' if strict else '不小于') + '%g' % minimum
            if isfinite(maximum):
                bounds += '且不超过%g' % maximum
            raise ValueError('%s · %s须%s' % (task.task_id, label, bounds))

    def choice(key, label, choices):
        if key in params and params[key] not in choices:
            raise ValueError('%s · 请选择有效的%s' % (task.task_id, label))

    if task_type == 'T-ASL':
        number('sensor_radius_m', '任务感知半径', 0, strict=True)

    if task_type == 'T-RCN':
        number('coverage_target', '侦察覆盖目标', 0, 1, strict=True)
        number('cell', '网格尺寸', 0, strict=True)
        number('search_limit_s', '侦察限时', 0, strict=True)
        number('search_deadline_s', '侦察截止时刻', task.window_start_s, strict=True)
        if 'sensor_radius_m' in params:
            radii = params['sensor_radius_m']
            if (not isinstance(radii, dict) or set(radii) != {'ground', 'air'}
                    or any(type(radius) not in (int, float) or not isfinite(radius) or radius <= 0
                           for radius in radii.values())):
                raise ValueError('%s · 地面和空中探测半径均须大于 0' % task.task_id)
    elif task_type == 'T-SEC':
        choice('control_objective', '控制目标', CN_OBJECTIVES)
        choice('target_start_mode', '目标出场方式', ('after_control', 'task_clock'))
        choice('control_level', '控制等级', CN_LEVELS)
        choice('engagement_authority', '授权类型', CN_AUTHORITY)
        number('max_leak_rate', '允许漏出率', 0, 1)
        number('sensor_radius_m', '探测半径', 0, strict=True)
        number('warning_response_s', '警告响应时间', 0)
        number('retreat_clearance_m', '撤离距离', 0, strict=True)
    elif task_type == 'T-HLD':
        choice('hold_criteria', '坚守判定口径', HL_CRITERIA)
        number('min_key_point_coverage', '最低覆盖率', 0, 1)
        number('sensor_radius_m', '探测半径', 0, strict=True)
        number('observation_ring_m', '观察环半径', 0, strict=True)
        minimum = params.get('min_on_post', 1)
        if type(minimum) is not int or minimum < 1:
            raise ValueError('%s · 最少在岗数须为正整数' % task.task_id)
    elif task_type == 'T-ASL' and task.params.get('_workbench_task'):
        if any(params[role]['count'] != 1 for role in ('scout', 'assessor')):
            raise ValueError('%s · 当前仿真各使用 1 个侦察席和 1 个评估席' % task.task_id)
    if task_type in ('T-SEC', 'T-HLD') and params.get('roles'):
        if not isinstance(params['roles'], dict) or any(
                type(count) is not int or count < 0 for count in params['roles'].values()):
            raise ValueError('%s · 角色席位数须为非负整数' % task.task_id)


def _bounds(points):
    xs, ys = zip(*points)
    return min(xs), min(ys), max(xs), max(ys)


def _edges(points, closed):
    return list(zip(points, points[1:] + points[:1] if closed else points[1:]))


def _intersects(left, right, left_area=False, right_area=False):
    lx, ly, hx, hy = _bounds(left)
    rx, ry, sx, sy = _bounds(right)
    if hx < rx or sx < lx or hy < ry or sy < ly:
        return False
    if left_area and any(city_nav.inside(p, left) for p in right):
        return True
    if right_area and any(city_nav.inside(p, right) for p in left):
        return True
    if len(left) == 1:
        return (city_nav.distance(left[0], right[0]) < 1e-6 if len(right) == 1
                else any(city_nav.point_segment(left[0], a, b) < 1e-6
                         for a, b in _edges(right, right_area)))
    if len(right) == 1:
        return any(city_nav.point_segment(right[0], a, b) < 1e-6
                   for a, b in _edges(left, left_area))
    return any(city_nav.segment_distance(a, b, c, d) < 1e-6
               for a, b in _edges(left, left_area) for c, d in _edges(right, right_area))


def _obstacles(scenario):
    return [(zone.get('source') or zone.get('constraint_id') or '禁入区',
             as_polygon(zone['area']))
            for zone in scenario.constraints if zone.get('type') == 'no_go' and zone.get('area')]


def _no_go_label(name):
    if isinstance(name, str) and name.startswith('urban_map:'):
        return '地图建筑/路侧障碍'
    return name or '禁入区'


def task_geometry_error(task, scenario, obstacles, prepared_obstacles=None, *,
                        check_obstacles=False):
    """Validate editable geometry; clear-space placement is an explicit option."""
    if scenario.meta.get('map_id') in ('overture_local', 'overture_full'):
        from interop.mesh_maps import validate_positions
        try:
            # Geometry validation is deliberately isolated from execution
            # gating; the full message is validated separately after editing.
            validate_positions(
                replace(scenario, tasks=[replace(task, depends_on=[])]),
                platforms=False)
        except ValueError as error:
            return str(error)
    points = target_points(task.target)
    area = task_polygon(task, AREA_KEYS) or []
    loop = []
    if task.task_type == 'T-PTL' and patrol_has_loop(task):
        _, loop, _ = patrol_loop(task)
    bounds = scenario.meta.get('map_scene_bounds') or scenario.meta.get('scene_bounds')
    stations = []
    if task.task_type == 'T-HLD':
        withdrawal = task.params.get('withdraw')
        if isinstance(withdrawal, dict) and withdrawal.get('allowed', True):
            route = withdrawal.get('route') or []
            exit_point = route[-1] if route else task.params.get('assembly_point')
            if exit_point is not None:
                stations.append(('撤离终点', exit_point))
    elif task.task_type == 'T-ASL':
        for key, label in (('staging_center', '集结点'), ('assessment_post', '评估点'),
                           ('withdraw_point', '撤离点')):
            if task.params.get(key) is not None:
                stations.append((label, task.params[key]))
    if bounds:
        for label, (x, y) in [*(('任务点', point) for point in [*points, *loop]), *stations]:
            if not (bounds[0] <= x <= bounds[2] and bounds[1] <= y <= bounds[3]):
                return label + '超出当前地图范围'
    if area:
        edges = _edges(area, True)
        if abs(city_nav.polygon_area(area)) < 1e-6 or any(
                city_nav.segment_distance(a, b, c, d) < 1e-6
                for i, (a, b) in enumerate(edges) for c, d in edges[i + 2:]
                if len({a, b, c, d}) == 4):
            return '任务区域需要三个以上有效顶点，且边界不能自交'
    tracking = task.params.get('tracking_target')
    if task.task_type == 'T-RCN' and area and tracking:
        if not city_nav.inside(tracking['start'], area) or city_nav.inside(tracking['goal'], area):
            return '跟踪目标需要从侦察区内驶向区外'
    # Nominal geometry is editable even when it overlaps buildings.
    # Clear-space filtering is reserved for placement recommendations.
    if not check_obstacles:
        return ''
    # An area outline is not a prescribed transit/stop position.  Its vertices
    # and centroid may legitimately clip buildings, parks or roadside objects;
    # navigation routes around them.  Rejecting the draft merely because a
    # polygon corner sits on a building made the whole full-map editor behave
    # as if every clicked location were a no-go zone.  Only explicit point,
    # route or target-list geometry, plus derived stations, are treated as
    # mandatory platform positions below.
    if loop:
        execution_points = []
    elif area:
        from interop.random_tasks import _clear_points
        execution_points = list(_clear_points(dict(
            task_id=task.task_id, task_type=task.task_type,
            target=task.target, params=task.params,
            min_units=task.min_units, max_units=task.max_units)))
    else:
        execution_points = points
    if loop:
        if prepared_obstacles is None:
            from interop.random_tasks import _prepare_obstacles
            prepared_obstacles = _prepare_obstacles(
                [polygon for _, polygon in obstacles if polygon])
        map_margin = float(scenario.meta.get('grid_margin_m', 1.5))
        mix = task.params.get('platform_mix')
        classes = mix.get('classes', []) if isinstance(mix, dict) else (mix or [])
        enforce = bool(scenario.meta.get('enforce_platform_profiles') and classes)
        for index, point in enumerate(loop):
            kind = classes[index % len(classes)] if enforce else ''
            clearance = map_margin
            if enforce:
                from motion_contract import envelope
                clearance = max(
                    clearance,
                    float(envelope(kind)['footprint_radius_m']),
                )
                if bounds and not (
                        bounds[0] + clearance <= point[0] <= bounds[2] - clearance
                        and bounds[1] + clearance <= point[1] <= bounds[3] - clearance):
                    return '%s 巡逻执行点距地图边界不足 %.1f 米' % (
                        kind, clearance)
            # Quadrotor patrol targets are above the urban building heights
            # used by the demo. Their endpoint risk is the map-edge footprint;
            # ground vehicles still require obstacle clearance.
            if kind in ('PLANE', 'QUAV'):
                continue
            for polygon, _ in prepared_obstacles.nearby(point, clearance):
                if (city_nav.inside(point, polygon) or
                        any(city_nav.point_segment(point, a, b) < clearance
                            for a, b in _edges(polygon, True))):
                    return '%s 巡逻执行点位于禁入区或距边界过近，请调整巡逻区域' % kind
    if execution_points or stations:
        if prepared_obstacles is None:
            from interop.random_tasks import _prepare_obstacles
            prepared_obstacles = _prepare_obstacles(
                [polygon for _, polygon in obstacles if polygon])
        if execution_points:
            clearance = float(scenario.meta.get('grid_margin_m', 1.5))
            for point in execution_points:
                for polygon, _ in prepared_obstacles.nearby(point, clearance):
                    if (city_nav.inside(point, polygon) or any(
                            city_nav.point_segment(point, a, b) < clearance
                            for a, b in _edges(polygon, True))):
                        for name, zone_polygon in obstacles:
                            if city_nav.inside(point, zone_polygon):
                                return '任务点位于禁入区（%s）' % _no_go_label(name)
                        return '任务执行点距禁入区过近，请调整位置'
        for label, point in stations:
            for polygon, _ in prepared_obstacles.nearby(point, 1.5):
                if (city_nav.inside(point, polygon) or
                        any(city_nav.point_segment(point, a, b) < 1.5
                            for a, b in _edges(polygon, True))):
                    for name, zone_polygon in obstacles:
                        if (city_nav.inside(point, zone_polygon) or
                                any(city_nav.point_segment(point, a, b) < 1.5
                                    for a, b in _edges(zone_polygon, True))):
                            return '%s距禁入区（%s）过近，请调整位置' % (label, _no_go_label(name))
                    return '%s距禁入区过近，请调整位置' % label
    return ''


def _fit_recon_points(task, scenario, prepared_obstacles):
    """Only explicit placement/recommendation may relocate derived starts."""
    if task.task_type != 'T-RCN' or 'search_points' not in task.params:
        return task, {}
    from interop.demo_defaults import recon_search_points
    from interop.random_tasks import _orient_recon_start_points
    from copy import deepcopy
    params = deepcopy(task.params)
    area = task_polygon(task, ('area',))
    if not area:
        return task, {}
    if len(params['search_points']) != task.min_units:
        params['search_points'] = recon_search_points(area, task.min_units)
    raw = dict(task_id=task.task_id, task_type=task.task_type,
               target=task.target, params=params, min_units=task.min_units)
    bounds = scenario.meta.get('map_scene_bounds') or scenario.meta.get('scene_bounds')
    if bounds:
        _orient_recon_start_points(raw, prepared_obstacles, bounds,
                                  float(scenario.meta.get('grid_margin_m', 1.5)))
    return replace(task, params=params), {'search_points': params['search_points']}


def check_initial_geometry(scenario, map_id, *, bounds=None):
    """Validate authored geometry. Only explicit recon stations need obstacles."""
    from interop.templates import recon_start_points
    need_zones = any(t.task_type == 'T-RCN' and (
        'search_points' in t.params or 'search_starts' in t.params) for t in scenario.tasks)
    if map_id != 'source':
        constraints = scenario.constraints
        if need_zones or bounds is None:
            from interop.urban_maps import _map_items
            geometry = _map_items(map_id)
            bounds = geometry['bounds']
            if need_zones:
                constraints = [zone for zone in constraints
                               if not str(zone.get('source', '')).startswith('urban_map:')]
                constraints += [
                    dict(type='no_go', area={'polygon': item['polygon']},
                         applies_to=item.get('applies_to', 'all'), height_m=item.get('height_m'),
                         constraint_id=item.get('id', 'map'), source='urban_map:'+map_id)
                    for item in geometry.get('obstacles', [])]
        scenario = replace(scenario, constraints=constraints,
                           meta=dict(scenario.meta, map_id=map_id, map_scene_bounds=bounds))
    from interop.mesh_maps import validate_positions
    validate_positions(scenario, platforms=False)
    for task in scenario.tasks:
        if task.task_type == 'T-RCN' and (
                'search_points' in task.params or 'search_starts' in task.params):
            recon_start_points(task)
            from workbench_recon_starts import ReconStartSpace
            ReconStartSpace(task, scenario, check_routes=False).validate()
        error = task_geometry_error(task, scenario, ())
        if error:
            raise ValueError('%s · %s。可使用“推荐位置”调整执行点后重新试算。'
                             % (task.task_id, error))


def _footprint(task):
    area = task_polygon(task, AREA_KEYS)
    if area:
        return area, True
    points = target_points(task.target)
    if task.task_type == 'T-ASL' and len(points) == 1 and task.params.get('objective_radius', 0) > 0:
        x, y = points[0]
        radius = task.params['objective_radius']
        return [(x - radius, y - radius), (x + radius, y - radius),
                (x + radius, y + radius), (x - radius, y + radius)], True
    if task.task_type == 'T-HLD' and len(points) == 1 and task.params.get('positions'):
        posts = [row['point'] for row in task.params['positions'] if row.get('point')]
        if posts:
            x0, y0, x1, y1 = _bounds(points + posts)
            if x1 > x0 and y1 > y0:
                return [(x0, y0), (x1, y0), (x1, y1), (x0, y1)], True
    return points, False


def _overlaps(task, tasks):
    points, is_area = _footprint(task)
    if not points:
        return []
    overlaps = []
    for other in tasks:
        if (other.task_id == task.task_id or
                max(other.window_start_s, task.window_start_s) >= min(other.window_end_s, task.window_end_s)):
            continue
        other_points, other_area = _footprint(other)
        if other_points and _intersects(points, other_points, is_area, other_area):
            overlaps.append(other.task_id)
    return overlaps


def _move_task(task, center, origin, ratio):
    def point(value):
        return [round(center[i] + (value[i] - origin[i]) * ratio, 3) for i in range(2)]

    def points(values):
        return [point(value) for value in values]

    target = dict(task.target)
    for key, value in target.items():
        if key in POINT_KEYS:
            target[key] = point(value)
        elif key in AREA_KEYS and isinstance(value, dict):
            target[key] = dict(value, polygon=points(value['polygon']))
        elif key in AREA_KEYS or key in ('route', 'target_list', 'entry_points'):
            target[key] = points(value)
    params = deepcopy(task.params)
    changed = {}
    for key in POINT_PARAMS:
        if params.get(key) is not None:
            changed[key] = point(params[key])
    for key in POINT_LIST_PARAMS:
        if params.get(key):
            changed[key] = points(params[key])
    if params.get('search_starts'):
        changed['search_starts'] = {unit: point(value) for unit, value in params['search_starts'].items()}
    for key in ('gates', 'positions', 'intruders'):
        if params.get(key):
            changed[key] = [{**entry, **{name: point(entry[name]) for name in ('point', 'start', 'goal')
                                       if entry.get(name) is not None}} for entry in params[key]]
    for key in ('tracking_target', 'observation_target', 'relay_target'):
        if isinstance(params.get(key), dict):
            entry = params[key]
            changed[key] = {**entry, **{name: point(entry[name]) for name in ('point', 'start', 'goal')
                                       if entry.get(name) is not None}}
    if isinstance(params.get('withdraw'), dict) and params['withdraw'].get('route'):
        changed['withdraw'] = dict(params['withdraw'], route=points(params['withdraw']['route']))
    return replace(task, target=target, params=dict(params, **changed)), changed


def _center(points):
    x0, y0, x1, y1 = _bounds(points)
    return (x0 + x1) / 2, (y0 + y1) / 2


def _recommendations(task, scenario, existing, obstacles):
    from interop.random_tasks import initial_position_box, _task_box, _box_gap
    initial_box = initial_position_box([p.position for p in scenario.platforms])
    points, _ = _footprint(task)
    x0, y0, x1, y1 = _bounds(points)
    width, height = max(x1 - x0, 1), max(y1 - y0, 1)
    origin = _center(target_points(task.target))
    poses = [p.position for p in scenario.platforms if p.status == 'READY']
    poses = poses or [p.position for p in scenario.platforms]
    px, py = (sum(axis) / len(poses) for axis in zip(*poses))
    preferred = origin if task.task_type == 'T-ASL' else (px, py)
    bounds = scenario.meta.get('map_scene_bounds') or scenario.meta.get('scene_bounds')
    if bounds:
        xlo, ylo, xhi, yhi = bounds
        width_ratio = min(1, (xhi - xlo) * 0.8 / width, (yhi - ylo) * 0.8 / height)
    else:
        # Synthetic maps use their own coordinate scale and often have no declared extent.
        anchors = poses + [p for other in existing if other.task_id != task.task_id
                           for p in target_points(other.target)]
        xlo, ylo, xhi, yhi = _bounds(anchors)
        span = max(xhi - xlo, yhi - ylo, 16 / scenario.cell_size_m)
        width_ratio = min(1, span / max(width, height))
        xlo, ylo, xhi, yhi = xlo - span, ylo - span, xhi + span, yhi + span
    centers = {origin, (px, py)}
    centers.update((xlo + (xhi - xlo) * i / 10, ylo + (yhi - ylo) * j / 10)
                   for i in range(1, 10) for j in range(1, 10))
    map_id = scenario.meta.get('map_id')
    if map_id:
        from interop.random_tasks import _candidate_nodes, _grid_candidates
        road_nodes, _, _ = _candidate_nodes(map_id)
        # The full Overture export contains almost twenty thousand road nodes.
        # Feeding every one through geometry validation makes the editor
        # preview look frozen.  Evenly sample a bounded set: the map spans
        # kilometres, so ~120 spread nodes are more than enough to find a
        # clear, spawn-avoiding anchor without scanning millimetre precision.
        sample = road_nodes
        if len(sample) > 160:
            sample = sample[::max(1, len(sample) // 120)]
        centers.update(sample)
        # Crowded small maps can require a translation that falls between the
        # sparse road samples. A bounded 5 m fallback grid makes 16 distinct,
        # clear patrol starts discoverable without scanning the full map at
        # millimetre precision. The full Overture map stays on road samples.
        area = (xhi - xlo) * (yhi - ylo)
        if task.task_type == 'T-PTL' and area <= 1_000_000:
            centers.update(_grid_candidates(bounds, step=5.0))
    if task.task_type == 'T-ASL':
        centers.update((origin[0] + i * width, origin[1] + j * height)
                       for i in range(-2, 3) for j in range(-2, 3))
    from interop.random_tasks import _prepare_obstacles
    prepared_obstacles = _prepare_obstacles(
        [polygon for _, polygon in obstacles if polygon])
    # A fixed starter area (especially a patrol square) may be too large to
    # land cleanly in a dense full map: its inset patrol stations then clip
    # buildings everywhere and recommendation reports "no valid region".  Try
    # progressively smaller footprints before giving up; larger footprints
    # still sort first when several sizes fit.
    min_span = 40.0
    factors = []
    for multiplier in (1.0, 0.5, 0.25):
        factor = width_ratio * multiplier
        if factor <= 0:
            continue
        if min(width, height) * factor < min_span:
            factor = min_span / max(width, height)
        if factor and factor not in factors:
            factors.append(factor)
    candidates = []
    for factor in factors:
        seen_anchors = set()
        for x, y in sorted(centers):
            anchor = (round(x, 1), round(y, 1))
            if anchor in seen_anchors:
                continue
            seen_anchors.add(anchor)
            candidate, changed = _move_task(task, (x, y), origin, factor)
            candidate, starts = _fit_recon_points(candidate, scenario, prepared_obstacles)
            changed.update(starts)
            footprint = _task_box(dict(task_type=candidate.task_type,
                                       target=candidate.target, params=candidate.params))
            if initial_box is not None and _box_gap(footprint, initial_box) < 20:
                continue
            if not task_geometry_error(candidate, scenario, obstacles,
                                       prepared_obstacles=prepared_obstacles, check_obstacles=True):
                overlap = _overlaps(candidate, existing)
                score = (len(overlap),
                         (x - preferred[0]) ** 2 + (y - preferred[1]) ** 2,
                         -factor)
                candidates.append((score, candidate, changed, overlap))
                if len(candidates) >= 64:
                    break
        if len(candidates) >= 64:
            break
    return sorted(candidates, key=lambda entry: entry[0])


def _task_assignments(plan, task, slots):
    rows = [row for row in plan.assignments if row.parent_task_id == task.task_id]
    unassigned = {row['subtask_id']: row['detail'] for row in plan.unassigned
                  if row['parent_task_id'] == task.task_id}
    for slot in slots:
        if slot.parent_task_id == task.task_id and slot.pinned_class and slot.subtask_id in unassigned:
            return rows, '%s 席位无法分配 %s 类平台。%s' % (
                slot.role, slot.pinned_class, unassigned[slot.subtask_id])
    if len(rows) < task.min_units:
        return rows, next(iter(unassigned.values()), '符合要求的可用平台不足')
    if task.task_type == 'T-HLD' and task.params.get('min_on_post') and sum(
            row.role.startswith('post:') for row in rows) < task.params['min_on_post']:
        return rows, '实际可分配的阵位少于最少在岗数'
    return rows, ''


def _pending_scenario(scenario, now, occupied, completed):
    active = {}
    busy = {}
    for row in occupied:
        active[row['task_id']] = max(active.get(row['task_id'], 0), row['end_s'])
        busy[row['unit_id']] = max(busy.get(row['unit_id'], 0), row['end_s'])
    platforms = [replace(platform, busy_until_s=max(now, busy.get(platform.unit_id, 0)))
                 for platform in scenario.platforms]
    tasks = [replace(task,
                     window_start_s=max(now, task.window_start_s,
                                        *(active.get(dep, 0) for dep in task.depends_on)),
                     depends_on=[dep for dep in task.depends_on if dep not in active and dep not in completed])
             for task in scenario.tasks if task.task_id not in active and task.task_id not in completed]
    return replace(scenario, tasks=tasks, platforms=platforms)


def preview_task(data):
    now = data.get('now', 0)
    if type(now) is not int or now < 0:
        raise ValueError('无效的配置时刻')
    message = data.get('message')
    completed = set(data.get('completed', []))
    if isinstance(message, dict) and 'targets' in data:
        message = dict(message, tasks=apply_targets(message.get('tasks'), data['targets'],
                                                   skip_task_ids=completed))
    scenario = parse_message(message, data.get('formation'))
    from workbench_recon_starts import selected_map_scenario, ReconStartSpace
    scenario = selected_map_scenario(scenario, data.get('map_id'))
    task = next((task for task in scenario.tasks if task.task_id == data.get('task_id')), None)
    if task is None:
        raise ValueError('请选择需要试算的任务')
    if task.window_end_s <= now:
        raise ValueError('任务时间窗已结束，请调整结束时间')
    from interop.scene_tasks import managed_ids
    from interop.dual_team import placement_scene
    managed = task.task_id in managed_ids(scenario.meta)
    if not managed or task.task_type in ('T-PTL', 'T-RCN'):
        _check_settings(task)
    scenario = placement_scene(task, scenario)
    occupied = data.get('occupied', [])
    if not isinstance(occupied, list) or any(
            not isinstance(row, dict) or not isinstance(row.get('task_id'), str)
            or not isinstance(row.get('unit_id'), str)
            or type(row.get('end_s')) not in (int, float) or not isfinite(row['end_s'])
            for row in occupied):
        raise ValueError('平台占用信息无效')
    occupied = [row for row in occupied if row['task_id'] != task.task_id]
    pending = _pending_scenario(scenario, now, occupied, completed - {task.task_id})
    task = next(item for item in pending.tasks if item.task_id == task.task_id)
    obstacles = _obstacles(scenario)
    existing = [item for item in scenario.tasks if item.task_id not in completed]
    center = data.get('center')
    if center is not None:
        if not isinstance(center, list) or len(center) != 2 or not all(
                type(value) in (int, float) and isfinite(value) for value in center):
            raise ValueError('地图选点无效')
        placed, changed = _move_task(task, center, _center(target_points(task.target)), 1)
        choices = [(None, placed, changed, _overlaps(placed, existing))]
    else:
        candidates = _recommendations(task, scenario, existing, obstacles) if data.get('recommend') else []
        if data.get('recommend') and not candidates:
            return _preview_result(task, {}, _overlaps(task, existing), [],
                '当前地图无法推荐避开初始位置的有效任务区域，请调整区域大小或地图。')
        choices = candidates[:3] or [(None, task, {}, _overlaps(task, existing))]
    from interop.random_tasks import _prepare_obstacles
    prepared_obstacles = _prepare_obstacles(
        [polygon for _, polygon in obstacles if polygon])
    best = None
    for _, candidate, changed, overlap in choices:
        from workbench_patrol_starts import automatic_patrol, PatrolStartSpace
        if automatic_patrol(candidate):
            try:
                candidate, _ = PatrolStartSpace(candidate, scenario).fit()
                changed.update({key: candidate.params[key] for key in
                                ('_auto_patrol_layout', '_auto_patrol_checkpoints')
                                if key in candidate.params})
            except ValueError as error:
                return _preview_result(candidate, changed, overlap, [], str(error))
        if center is not None:
            candidate, starts = _fit_recon_points(candidate, scenario, prepared_obstacles)
            changed.update(starts)
        recon = candidate.task_type == 'T-RCN' and (
            'search_points' in candidate.params or 'search_starts' in candidate.params)
        if recon:
            from workbench_recon_starts import resize_generated_recon_starts
            candidate = resize_generated_recon_starts(
                candidate, force=data.get('repair_recon_starts') is True)
            space = ReconStartSpace(candidate, scenario)
            generated = candidate.params.get('_auto_search_points')
            named = candidate.params.get('_auto_search_starts')
            repair = (data.get('repair_recon_starts') is True or center is not None
                      or data.get('recommend') is True or
                      (candidate.params.get('_manual_search_points') is not True and (
                       isinstance(generated, list) and generated == candidate.params.get('search_points') or
                       isinstance(named, dict) and named == candidate.params.get('search_starts'))))
            try:
                if repair:
                    candidate, adjustments = space.fit()
                    changed.update({key: candidate.params[key] for key in
                                    ('search_points', '_auto_search_points', 'search_starts', '_auto_search_starts', '_recon_start_adjustments')
                                    if key in candidate.params})
                else:
                    space.validate()
            except ValueError as error:
                return _preview_result(candidate, changed, overlap, [], str(error))
        error = task_geometry_error(candidate, scenario, obstacles,
                                    prepared_obstacles=prepared_obstacles)
        if error:
            return _preview_result(candidate, changed, overlap, [], error)
        if managed:
            # Task cards supply the complete crew. Preview geometry without
            # running the independent automatic seat allocator on both teams.
            return dict(_preview_result(candidate, changed, overlap, [], ''),
                        validation_note='任务位置检查通过，执行平台以任务卡为准。')
        preview_scenario = replace(pending,
                                   tasks=[candidate if item.task_id == task.task_id else item
                                          for item in pending.tasks])
        fast_preview = scenario.meta.get('map_id') == 'overture_full'
        if fast_preview:
            # Preview only needs seat feasibility, not a centimetre-accurate
            # route.  Geometry is already checked above with the exact no-go
            # polygons; the final save re-runs the full planner with the
            # original constraints.  Dropping them here keeps the draft check
            # fast on the full Overture map, which otherwise rasterises ~24k
            # buildings into several multi-million-cell grids and blocks the
            # editor for a minute.
            preview_scenario = replace(preview_scenario, constraints=[], meta=dict(preview_scenario.meta))
            preview_scenario.meta['grid_cell_m'] = 4.0
            preview_scenario.meta['grid_margin_m'] = 1.5
            preview_scenario.meta['grid_max_cells'] = 4_000_000
            preview_scenario.meta['grid_bounds_m'] = preview_scenario.meta.get(
                'map_scene_bounds') or preview_scenario.meta.get('scene_bounds')
            preview_scenario.meta['enforce_platform_profiles'] = False
        planner = Planner(preview_scenario,
                          objective=OBJECTIVE_MAP.get(data.get('objective'), 'timeliness'))
        rows, error = _task_assignments(planner.plan(), candidate, planner.subtasks)
        if best is None or not error:
            best = candidate, changed, overlap, planner, rows, error
        if not error:
            break
    candidate, changed, overlap, planner, rows, error = best
    slots = [slot for slot in planner.subtasks if slot.parent_task_id == candidate.task_id]
    assigned = {row.subtask_id: row for row in rows}
    slot_choices = []
    for key, slot in zip(slot_keys(slots), slots):
        row = assigned.get(slot.subtask_id)
        unpinned = replace(slot, pinned_unit="", pinned_class="")
        compatible = [p.unit_id for p in scenario.platforms if gate_platform(p, unpinned, scenario, planner.obstacle_index)[0]]
        slot_choices.append(dict(key=key, role=slot.role, pinned_unit=slot.pinned_unit,
                                 pinned_class=slot.pinned_class,
                                 point=next(iter(target_points(slot.target)), None),
                                 unit_id=row.unit_id if row else None,
                                 start_s=row.start_s if row else None, eligible=compatible))
    timing = _preview_timing(candidate, rows, scenario.platforms, data.get('max_ticks'))
    result = _preview_result(candidate, changed, overlap, slot_choices, error, timing)
    result['route_checked'] = not fast_preview
    if fast_preview:
        result['validation_note'] = ('已核对真实地图侦察起点、平台净空与地面连通性；' if recon else
                                     '已核对真实地图执行点；') + '席位为快速估算，完整绕障路径由后台规划确认。'
    if candidate.params.get('_recon_start_adjustments'):
        result['start_adjustments'] = candidate.params['_recon_start_adjustments']
    return result


def _preview_timing(task, rows, platforms, horizon):
    if not rows or task.task_type not in ('T-HLD', 'T-SEC', 'T-RCN'):
        return None
    params = task.params
    ready = max(row.start_s for row in rows)
    finish = max(row.end_s for row in rows)
    release = None
    warnings = []
    by_id = {p.unit_id: p for p in platforms}
    if task.task_type == 'T-HLD':
        withdrawal = params.get('withdraw')
        if isinstance(withdrawal, dict) and withdrawal.get('allowed', True):
            finish += float(withdrawal.get('deadline_s') or 30)
            route = withdrawal.get('route') or []
            release = route[-1] if route else params.get('assembly_point') or (
                next(iter(target_points(task.target)), None))
    elif task.task_type == 'T-SEC':
        intruders = params.get('intruders') or []
        gated = params.get('target_start_mode') == 'after_control'
        if intruders and gated:
            duration = float(params.get('hold_duration_s', params.get('duration_s', 600)))
            available = min(duration, task.window_end_s - ready)
            if any(target.get('t_start_s', 0) >= available for target in intruders):
                warnings.append('部分目标的出场延时超过预计封控时段，请延长时段或缩短延时。')
        elif any(task.window_start_s + target.get('t_start_s', 0) < ready
                 for target in intruders):
            warnings.append('固定计时下，目标可能先于席位到位。可改为封控建立后出场。')
    elif (params.get('tracking_target') or {}).get('track_until_stop'):
        target = params['tracking_target']
        earliest = target['move_after_s'] + dist(target['start'], target['goal']) / target['speed_mps']
        if any(by_id[row.unit_id].is_air for row in rows):
            earliest += target.get('stop_orbit_s', 18.0)
        search_limit = min(float(params.get('search_limit_s', float('inf'))),
                           float(params.get('search_deadline_s', task.window_end_s))
                           - task.window_start_s)
        if earliest > search_limit:
            warnings.append('当前侦察限时可能不足以完成目标移动和停点盘旋，请调整时间或速度。')
    direct_returns = []
    for row in rows:
        platform = by_id[row.unit_id]
        point = release or next(iter(target_points(row.target)), None)
        if point is not None and platform.speed_mps > 0:
            direct_returns.append(dist(point, platform.position) / platform.speed_mps)
    home = finish + max(direct_returns, default=0)
    if finish > task.window_end_s:
        warnings.append('当前任务时间窗可能不足，请给进场、作业和撤离留出时间。')
    if type(horizon) in (int, float) and isfinite(horizon) and horizon < home:
        warnings.append('当前仿真总时长可能不足以显示完整返航，请适当延长。')
    return dict(ready_s=ready, finish_s=finish, home_s=home, warnings=warnings)


def _preview_result(task, changed, overlap, slots, error, timing=None):
    red_targets = editor_targets({'tasks': [dict(task_id=task.task_id, task_type=task.task_type,
                                               target=task.target, params=task.params)]})
    return dict(target=task.target, geometry_params=changed, targets=red_targets,
                checkpoints=task.params.get('checkpoints'), overlap=overlap, slots=slots, error=error,
                timing=timing)


def check_task_drafts(scenario, task_ids=None, objective='timeliness', *,
                        now=0, occupied=(), completed=(), excluded=(), geometry_task_ids=None):
    drafts = [task for task in scenario.tasks
               if (task.params.get('_workbench_task') or task.params.get('_workbench_patrol'))
               and (task_ids is None or task.task_id in task_ids)]
    if not drafts:
        return
    obstacles = _obstacles(scenario)
    from interop.scene_tasks import managed_ids
    managed = managed_ids(scenario.meta)
    for task in drafts:
        if task.task_id not in managed or task.task_type in ('T-PTL', 'T-RCN'):
            _check_settings(task)
        if task.task_type == 'T-RCN' and (
                'search_points' in task.params or 'search_starts' in task.params):
            from workbench_recon_starts import ReconStartSpace
            ReconStartSpace(task, scenario).validate()
        error = (task_geometry_error(task, scenario, obstacles)
                 if geometry_task_ids is None or task.task_id in geometry_task_ids else '')
        if error:
            raise ValueError('%s · %s' % (task.task_id, error))
        unavailable = set(task.depends_on).intersection(excluded)
        if unavailable:
            raise ValueError('%s · 前置任务未纳入本轮：%s' % (task.task_id, '、'.join(sorted(unavailable))))
    drafts = [task for task in drafts if task.task_id not in managed]
    if not drafts:
        return
    relevant = replace(scenario, tasks=[replace(task,depends_on=[d for d in task.depends_on if d not in managed])
                       for task in scenario.tasks if task.task_id not in excluded and task.task_id not in managed])
    pending = _pending_scenario(relevant, now, occupied, completed)
    planner = Planner(pending, objective=objective)
    plan = planner.plan()
    for task in drafts:
        if task.task_id in completed:
            continue
        _, error = _task_assignments(plan, task, planner.subtasks)
        if error:
            raise ValueError('%s · %s' % (task.task_id, error))


preview_patrol = preview_task
