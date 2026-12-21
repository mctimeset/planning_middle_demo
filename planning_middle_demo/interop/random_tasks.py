# -*- coding: utf-8 -*-
"""Deterministic, map-aware task placement for desktop runs.

Task templates define the operation geometry and timing. This module moves
their spatial anchors onto obstacle-free road nodes of one authoritative urban
map while preserving the relative geometry of each task. A persisted seed
makes every generated input reproducible.
"""

from copy import deepcopy
import math
import random
import secrets
from functools import lru_cache
from typing import Any, Dict, Iterable, List, Sequence, Tuple

from .geometry import point_in_polygon, point_segment_distance, polygon_centroid
from .urban_maps import _frame, _map_items, _point


Point = Tuple[float, float]


def _box(points, padding=0.0):
    points = list(points)
    return (min(p[0] for p in points)-padding, min(p[1] for p in points)-padding,
            max(p[0] for p in points)+padding, max(p[1] for p in points)+padding)


def _task_box(task):
    from .message import target_points
    points = target_points(task['target'])
    # Include the extent of point missions, rather than spacing only centers.
    params = task.get('params') or {}
    padding = 20.0 if len(points) == 1 else 0.0
    if task['task_type'] == 'T-HLD':
        padding = max(padding, float(params.get('defense_radius', params.get('radius', 35))))
    return _box(points, padding)


def _box_gap(a, b):
    return math.hypot(max(0, a[0]-b[2], b[0]-a[2]),
                      max(0, a[1]-b[3], b[1]-a[3]))


def initial_position_box(positions=None, start_point=None):
    """Protect the whole deployment footprint, not only its mean position."""
    points = list(positions or [])
    if not points and start_point is not None:
        points = [start_point]
    return _box(points, 30.0) if points else None


def randomize_threats(formation, message, map_id, seed, start_point=None,
                      start_positions=None):
    """Place threat footprints apart; preserve identities, scopes and intensities."""
    result = deepcopy(formation)
    nodes, _, bounds = _candidate_nodes(map_id)
    order = list(nodes)
    random.Random(int(seed) ^ 0x51A7).shuffle(order)
    occupied = [_task_box(task) for task in message['tasks']]
    initial_box = initial_position_box(start_positions, start_point)
    if initial_box is not None:
        occupied.append(initial_box)
    placements = []
    for zone in result.get('constraints', []):
        if zone.get('type') != 'threat':
            continue
        area = zone.get('area')
        polygon = area.get('polygon') if isinstance(area, dict) else area
        if not polygon:
            continue
        center = polygon_centroid(polygon)
        candidates = []
        for node in order:
            moved = _translate_points(polygon, node[0]-center[0], node[1]-center[1])
            if not all(_inside_bounds(p, bounds) for p in moved):
                continue
            box = _box(moved)
            if initial_box is not None and _box_gap(box, initial_box) < 20:
                continue
            gap = min((_box_gap(box, old) for old in occupied), default=1000)
            candidates.append((gap, moved, box))
            if gap >= 25:
                break
        if not candidates:
            raise ValueError('当前地图无法容纳威胁区 '+str(zone.get('constraint_id')))
        gap, moved, box = max(candidates, key=lambda item:item[0])
        zone['area'] = dict(area, polygon=moved) if isinstance(area, dict) else moved
        occupied.append(box)
        placements.append(dict(constraint_id=zone.get('constraint_id'), clearance_m=round(gap,3)))
    result.setdefault('meta', {})['threat_randomization'] = dict(seed=int(seed), placements=placements)
    return result


def new_task_seed() -> int:
    """Return a positive seed suitable for the 32-bit desktop field."""
    return secrets.randbelow(2147483646) + 1


def _pair(value: Any) -> bool:
    return (
        isinstance(value, (list, tuple))
        and len(value) in (2,3)
        and all(
            isinstance(item, (int, float)) and not isinstance(item, bool)
            for item in value
        )
    )


def _translate_point(value: Any, dx: float, dy: float) -> Any:
    if not _pair(value):
        return value
    return [round(float(value[0]) + dx, 3), round(float(value[1]) + dy, 3)]+list(value[2:])


def _translate_points(value: Any, dx: float, dy: float) -> Any:
    if _pair(value):
        return _translate_point(value, dx, dy)
    if isinstance(value, dict):
        return {
            key: _translate_points(item, dx, dy)
            for key, item in value.items()
        }
    if isinstance(value, list):
        return [_translate_points(item, dx, dy) for item in value]
    return value


def _task_anchor(task: Dict[str, Any]) -> Sequence[float]:
    target = task.get("target") or {}
    task_type = task.get("task_type")
    if task_type == "T-SEC":
        polygon = target.get("defense_area") or target.get("area")
        if isinstance(polygon, dict):
            polygon = polygon.get('polygon')
        if isinstance(polygon, list) and len(polygon) >= 3:
            return polygon_centroid(polygon)
    if task_type == "T-PTL":
        polygon = target.get("patrol_area") or target.get("area")
        if isinstance(polygon, dict):
            polygon = polygon.get('polygon')
        if isinstance(polygon, list) and len(polygon) >= 3:
            return polygon_centroid(polygon)
        route = target.get("route") or []
        if route and _pair(route[0]):
            return tuple(route[0][:2])
    if task_type == "T-RCN":
        polygon = target.get("area")
        if isinstance(polygon, dict):
            polygon = polygon.get('polygon')
        if isinstance(polygon, list) and len(polygon) >= 3:
            return polygon_centroid(polygon)
        params = task.get("params") or {}
        points = (target.get("target_list") or
                  params.get("search_points") or
                  list((params.get("search_starts") or {}).values()))
        if points and _pair(points[0]):
            return tuple(points[0][:2])
    if task_type == "T-HLD":
        return tuple((target.get("key_point") or (0.0, 0.0))[:2])
    if task_type == "T-ASL":
        if "point" in target:
            return tuple(target["point"][:2])
        if "key_point" in target:
            return tuple(target["key_point"][:2])
        values = target.get("target_list") or []
        if values:
            return tuple(values[0][:2])
    raise ValueError("地图随机化不支持任务类型：%s" % task_type)


def _translate_task(task: Dict[str, Any], dx: float, dy: float,
                    move_assembly: bool = False) -> None:
    task["target"] = _translate_points(task.get("target") or {}, dx, dy)
    params = task.get("params")
    if not isinstance(params, dict):
        return
    task_type = task.get("task_type")
    direct_points = {
        "T-SEC": ("intercept_post", "reserve_post"),
        "T-HLD": ("assembly_point",),
        "T-ASL": (
            "staging_center",
            "assessment_post",
            "withdraw_point",
        ),
    }.get(task_type, ())
    for key in direct_points:
        if key in params:
            params[key] = _translate_point(params[key], dx, dy)
    if move_assembly and task_type == 'T-SEC' and 'assembly_point' in params:
        params['assembly_point'] = _translate_point(params['assembly_point'], dx, dy)

    if task_type == "T-SEC":
        for gate in params.get("gates") or []:
            gate["point"] = _translate_point(gate.get("point"), dx, dy)
        for target in params.get("intruders") or []:
            for key in ("start", "goal"):
                if key in target:
                    target[key] = _translate_point(target[key], dx, dy)
    elif task_type == "T-PTL":
        target = params.get("observation_target") or {}
        for key in ("start", "goal"):
            if key in target:
                target[key] = _translate_point(target[key], dx, dy)
    elif task_type == "T-RCN":
        starts = params.get("search_starts")
        if isinstance(starts, dict):
            for unit_id, point in list(starts.items()):
                starts[unit_id] = _translate_point(point, dx, dy)
        if isinstance(params.get("search_points"), list):
            params["search_points"] = [
                _translate_point(point, dx, dy)
                for point in params["search_points"]
            ]
        for marker in ('_auto_search_points', '_auto_search_starts'):
            if marker in params:
                params[marker] = _translate_points(params[marker], dx, dy)
        for key in ("tracking_target", "relay_target"):
            target = params.get(key) or {}
            for point_key in ("start", "goal"):
                if point_key in target:
                    target[point_key] = _translate_point(
                        target[point_key], dx, dy
                    )
    elif task_type == "T-HLD":
        for position in params.get("positions") or []:
            if "point" in position:
                position["point"] = _translate_point(
                    position["point"], dx, dy
                )
        withdraw = params.get("withdraw") or {}
        if "route" in withdraw:
            withdraw["route"] = _translate_points(
                withdraw["route"], dx, dy
            )


SEC_ROLE_KEYS = ("boundary", "gate", "intercept", "reserve", "air")


def _task_polygon_value(task: Dict[str, Any],
                        keys: Sequence[str]) -> Any:
    target = task.get("target") or {}
    for key in keys:
        polygon = target.get(key)
        if isinstance(polygon, dict):
            polygon = polygon.get("polygon")
        if isinstance(polygon, (list, tuple)) and len(polygon) >= 3:
            return polygon
    return None


def _sec_roles_after_limit(task: Dict[str, Any]) -> Any:
    """Mirror the role count used by T-SEC decomposition."""
    params = task.get("params") or {}
    raw = params.get("roles")
    gates = params.get("gates") or []
    if not isinstance(raw, dict) or not raw:
        if gates:
            return {
                "boundary": 0,
                "gate": len(gates) if isinstance(gates, list) else 0,
                "intercept": 1,
                "reserve": 0,
                "air": 0,
            }
        # Without roles or gates, T-SEC uses the legacy perimeter sampler
        # rather than generated boundary posts.
        return None
    roles = {}
    for key in SEC_ROLE_KEYS:
        value = raw.get(key, 0)
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            raise ValueError("%s.roles.%s 必须是整数"
                             % (task.get("task_id"), key))
        roles[key] = max(0, int(value))
    if sum(roles.values()) <= 0:
        raise ValueError("%s.roles 台数合计必须大于 0" % task.get("task_id"))
    if task.get("max_units") is not None:
        limit = max(1, int(task["max_units"]))
        for key in ("reserve", "air", "boundary", "gate"):
            while roles[key] > 0 and sum(roles.values()) > limit:
                roles[key] -= 1
    return roles


def _sec_derived_clear_points(task: Dict[str, Any]) -> Iterable[Sequence[float]]:
    """Yield concrete points materialized later by T-SEC decomposition."""
    roles = _sec_roles_after_limit(task)
    if not roles:
        return
    params = task.get("params") or {}
    polygon = _task_polygon_value(task, ("defense_area", "area", "sector"))
    if polygon is None:
        return
    import containment_geom as geom

    area = geom.as_polygon(polygon)
    center = geom.polygon_center(area)
    standoff = float(params.get("standoff_m", 12.0))
    boundary_count = int(roles.get("boundary", 0))
    if boundary_count:
        for post in geom.sector_posts(
                area, boundary_count, standoff=standoff):
            yield post["post"]

    gates = params.get("gates") or []
    for gate in gates[:int(roles.get('gate', 0))]:
        arc = geom.arc_of_point(area, gate['point'])['s']
        post, _ = geom.point_at(area, arc, float(params.get('gate_standoff_m',6.0)))
        yield post
    if isinstance(gates, list) and roles.get("gate", 0) > len(gates):
        yield center
    if roles.get("reserve", 0):
        reserve_post = params.get("reserve_post")
        if _pair(reserve_post):
            yield reserve_post
        else:
            yield [center[0], center[1] - standoff]


def _orient_sec_boundary_posts(
    task: Dict[str, Any],
    obstacles,
    bounds: Sequence[float],
    clearance: float,
) -> bool:
    """Choose a cyclic polygon start whose derived posts are traversable.

    The defense polygon itself is unchanged. T-SEC divides its perimeter from
    the first vertex, so equivalent vertex orderings can move the two boundary
    seats to different edges of the same 60x60 m area. This is important on
    dense small maps where every translation would otherwise be rejected.
    """
    roles = _sec_roles_after_limit(task)
    if not roles or not roles.get("boundary", 0):
        return True
    target = task.get("target") or {}
    for key in ("defense_area", "area", "sector"):
        container = target.get(key)
        polygon = container.get("polygon") if isinstance(container, dict) else container
        if not isinstance(polygon, (list, tuple)) or len(polygon) < 3:
            continue
        original = [list(point) for point in polygon]

        def posts_are_clear() -> bool:
            points = list(_sec_derived_clear_points(task))
            return all(
                _inside_bounds(point, bounds)
                and _point_is_clear(point, obstacles, clearance)
                for point in points
            )

        if posts_are_clear():
            return True
        candidates = []
        for ordering in (original, list(reversed(original))):
            for shift in range(len(ordering)):
                rotated = ordering[shift:] + ordering[:shift]
                if rotated not in candidates:
                    candidates.append(rotated)
        for candidate in candidates:
            if isinstance(container, dict):
                target[key]["polygon"] = candidate
            else:
                target[key] = candidate
            if posts_are_clear():
                return True
        if isinstance(container, dict):
            target[key]["polygon"] = original
        else:
            target[key] = original
        return False
    return True


def _clear_points(task: Dict[str, Any]) -> Iterable[Sequence[float]]:
    """Yield points that should be on the traversable road network."""
    target = task.get("target") or {}
    task_type = task.get("task_type")
    params = task.get("params") or {}
    if task_type == "T-HLD" and "key_point" in target:
        yield target["key_point"]
    elif task_type == "T-ASL":
        for key in ("point", "key_point"):
            if key in target:
                yield target[key]
                break
        else:
            for point in target.get("target_list") or []:
                yield point
    elif task_type == "T-PTL":
        # A patrol area may span buildings, but each concrete checkpoint is a
        # platform destination.  Choosing a road node as the task anchor does
        # not prove that the translated polygon vertices are also clear; one
        # vertex inside a building makes that seat impossible to route and the
        # whole heterogeneous patrol is rejected before launch.  Mirror the
        # decomposition's inset, evenly spaced lane so placement validates the
        # exact sixteen destinations used at runtime.
        polygon = target.get("patrol_area") or target.get("area")
        vertices = list(_collect_polygon_vertices(polygon)) if polygon else []
        count = max(len(vertices), int(task.get("min_units") or 0))
        inset = max(0.0, float(params.get("patrol_lane_inset_m", 0.0) or 0.0))
        if params.get('_auto_patrol_layout'):
            from types import SimpleNamespace
            from .templates import patrol_loop
            _, checkpoints, _ = patrol_loop(SimpleNamespace(**task))
            yield from checkpoints
        elif vertices and inset > 0:
            import containment_geom as geom
            for post in geom.sector_posts(vertices, count, standoff=inset):
                yield post["post"]
        elif vertices:
            yield from vertices
        route = target.get("route") or []
        yield from _collect_polygon_vertices(route)
        yield from _collect_polygon_vertices(params.get("checkpoints") or [])

    if task_type == "T-SEC":
        if "intercept_post" in params:
            yield params["intercept_post"]
        for gate in params.get("gates") or []:
            if "point" in gate:
                yield gate["point"]
        yield from _sec_derived_clear_points(task)
    elif task_type == "T-RCN":
        for point in (params.get("search_starts") or {}).values():
            yield point
        yield from params.get("search_points") or []
    elif task_type == "T-HLD":
        for position in params.get("positions") or []:
            if "point" in position:
                yield position["point"]
        mix = params.get('platform_mix') or {}
        if isinstance(mix,dict) and mix.get('mode') == 'quota':
            from types import SimpleNamespace
            from .templates import hld_stations
            stations = hld_stations(SimpleNamespace(
                params=params,target=target,task_id=task.get('task_id')))
            if int((params.get('roles') or {}).get('reserve') or 0)>0:
                yield from stations.get('reserve_slots') or [stations['reserve']]
        withdraw = params.get("withdraw") or {}
        for point in withdraw.get("route") or []:
            yield point
    elif task_type == "T-ASL":
        for key in ("staging_center", "assessment_post", "withdraw_point"):
            if key in params:
                yield params[key]


def _collect_polygon_vertices(value: Any) -> Iterable[Sequence[float]]:
    if _pair(value):
        yield value
    elif isinstance(value, dict):
        for item in value.values():
            yield from _collect_polygon_vertices(item)
    elif isinstance(value, list):
        for item in value:
            for point in _collect_polygon_vertices(item):
                yield point


def _parameter_points(value: Any) -> Iterable[Sequence[float]]:
    """Read coordinate fields, never interpreting directions/times as poses."""
    point_keys = {'point', 'key_point', 'center', 'start', 'goal',
                  'intercept_post', 'staging_center', 'assessment_post',
                  'withdraw_point', 'assembly_point'}
    path_keys = {'route', 'search_points', 'search_starts'}
    if isinstance(value, dict):
        for key, item in value.items():
            if key in point_keys and _pair(item):
                yield item
            elif key in path_keys:
                yield from _collect_polygon_vertices(item)
            elif isinstance(item, (dict, list)):
                yield from _parameter_points(item)
    elif isinstance(value, list):
        for item in value:
            yield from _parameter_points(item)


def task_boundary_points(task: Dict[str, Any]) -> Iterable[Sequence[float]]:
    """Full authored geometry plus the circular motion envelope.

    A valid center alone does not establish that the task fits on the map.
    Axis extrema suffice for circles inside an axis-aligned map rectangle.
    """
    yield from _collect_polygon_vertices(task.get('target') or {})
    params = task.get('params') or {}
    if (params.get('random_external_events') or {}).get('enabled'):
        inactive = {'T-RCN': ('tracking_target',), 'T-PTL': ('observation_target',),
                    'T-SEC': ('intruders',), 'T-HLD': ('enemy_events',)}.get(task.get('task_type'), ())
        params = {key: value for key, value in params.items() if key not in inactive}
    yield from _parameter_points(params)
    defaults = {'T-SEC': 55.0, 'T-HLD': 45.0}
    radius = max(0.0, float(params.get('air_orbit_radius_m') or
                            defaults.get(task.get('task_type'), 0.0)))
    if radius:
        x, y = _task_anchor(task)
        for dx, dy in ((radius, 0), (-radius, 0), (0, radius), (0, -radius)):
            yield (x + dx, y + dy)


def validate_task_bounds(message: Dict[str, Any], map_id: str, *, bounds=None) -> None:
    """Reject invalid manual input before creating a worker/run directory."""
    if bounds is None:
        bounds = _map_items(map_id)['bounds']
    for task in message.get('tasks') or []:
        for point in task_boundary_points(task):
            if not _inside_bounds(point, bounds):
                raise ValueError(
                    '任务 %s 的区域或活动范围超出地图边界：'
                    '点 (%.3f, %.3f)，地图范围 %s（预留 5 米边距）。'
                    % (task.get('task_id'), point[0], point[1], bounds))


def _inside_bounds(point: Sequence[float], bounds: Sequence[float],
                   margin: float = 5.0) -> bool:
    return (
        float(bounds[0]) + margin <= float(point[0]) <= float(bounds[2]) - margin
        and float(bounds[1]) + margin <= float(point[1]) <= float(bounds[3]) - margin
    )


@lru_cache(maxsize=8)
def _candidate_nodes(
    map_id: str,
) -> Tuple[List[Point], List[List[List[float]]], List[float]]:
    frame = _frame(map_id)
    geometry = _map_items(map_id)
    obstacles = [
        item["polygon"] for item in geometry.get("obstacles") or []
    ]
    nodes = []
    seen = set()
    prepared = _prepare_obstacles(obstacles)

    def add(point: Sequence[float]) -> None:
        converted = tuple(round(float(value), 3) for value in point)
        if converted in seen:
            return
        if not _inside_bounds(converted, geometry["bounds"]):
            return
        if not _point_is_clear(converted, prepared, 0.0):
            return
        seen.add(converted)
        nodes.append(converted)

    for raw in frame["doc"].get("nodes") or []:
        add(_point(raw, frame))
    source_nodes = frame["doc"].get("nodes") or []
    for road in frame["doc"].get("roads") or []:
        if 'polygon' in road:  # Mesh export already supplies surface candidate nodes.
            continue
        start = source_nodes[int(road["a"])]
        end = source_nodes[int(road["b"])]
        for fraction in (0.18, 0.32, 0.5, 0.68, 0.82):
            source = [
                float(start[0]) + (float(end[0]) - float(start[0])) * fraction,
                float(start[1]) + (float(end[1]) - float(start[1])) * fraction,
            ]
            add(_point(source, frame))
    if not nodes:
        raise ValueError("地图没有可用于随机任务点的道路节点：%s" % map_id)
    return nodes, obstacles, geometry["bounds"]


class PreparedObstacles(list):
    def __init__(self, obstacles):
        super().__init__((polygon, _box(polygon)) for polygon in obstacles)
        self.cells = {}
        for index, (_, box) in enumerate(self):
            for column in range(math.floor(box[0]/64), math.floor(box[2]/64)+1):
                for row in range(math.floor(box[1]/64), math.floor(box[3]/64)+1):
                    self.cells.setdefault((column, row), []).append(index)

    def nearby_indices(self, point, clearance):
        indices = set()
        for column in range(math.floor((point[0]-clearance)/64), math.floor((point[0]+clearance)/64)+1):
            for row in range(math.floor((point[1]-clearance)/64), math.floor((point[1]+clearance)/64)+1):
                indices.update(self.cells.get((column, row), ()))
        return indices

    def nearby(self, point, clearance):
        return (self[index] for index in self.nearby_indices(point, clearance))


def _prepare_obstacles(obstacles):
    return PreparedObstacles(obstacles)


def _point_polygon_distance(point, polygon):
    return min(
        point_segment_distance(point, a, b)
        for a, b in zip(polygon, polygon[1:] + polygon[:1])
    )


def _point_is_clear(point, obstacles, clearance):
    if isinstance(obstacles, PreparedObstacles):
        obstacles = obstacles.nearby(point, clearance)
    for polygon, box in obstacles:
        if (
            point[0] < box[0] - clearance
            or point[0] > box[2] + clearance
            or point[1] < box[1] - clearance
            or point[1] > box[3] + clearance
        ):
            continue
        if point_in_polygon(point, polygon):
            return False
        if clearance > 0 and _point_polygon_distance(point, polygon) <= clearance:
            return False
    return True


def _task_placement_clearance(task, base_clearance):
    """Use the largest ground footprint when placing mixed patrol stations."""
    clearance = max(0.0, float(base_clearance or 0.0))
    mix = (task.get("params") or {}).get("platform_mix") or {}
    if not isinstance(mix, dict):
        return clearance
    classes = [
        item for item in mix.get("classes") or []
        if item in ("UGV", "TANK")
    ]
    if not classes:
        return clearance
    from motion_contract import envelope
    return max(
        clearance,
        max(float(envelope(item)["footprint_radius_m"]) for item in classes)
        + 1.0,
    )

def _orient_recon_start_points(task, obstacles, bounds, clearance, road_nodes=(), reachable=None):
    """Project generated quota scan stations onto clear points in their area.

    Only random placement calls this helper. Manual/frozen task coordinates
    stay authoritative; a generated scan grid does not shrink its mission area.
    """
    params = task.get('params') or {}
    mix = params.get('platform_mix') or {}
    points = params.get('search_points')
    if (task.get('task_type') != 'T-RCN' or not isinstance(points, list)
            or not isinstance(mix, dict) or mix.get('mode') != 'quota'):
        return
    area = _task_polygon_value(task, ('area',))
    if not area:
        return
    radius = _task_placement_clearance(task, clearance)
    box = _box(area)
    nearby_roads = [point for point in road_nodes
                    if box[0] <= point[0] <= box[2] and box[1] <= point[1] <= box[3]
                    and point_in_polygon(point, area)
                    and _point_is_clear(point, obstacles, radius)]
    chosen = []
    for point in points:
        def legal(candidate):
            return (_inside_bounds(candidate, bounds)
                    and point_in_polygon(candidate, area)
                    and _point_is_clear(candidate, obstacles, radius)
                    and all(math.dist(candidate, old) > 2*radius
                            for old in chosen)
                    and (reachable is None or reachable(candidate)))
        result = next((candidate for candidate in sorted(
            nearby_roads, key=lambda candidate: (math.dist(candidate,point),candidate))
            if legal(candidate)), None)
        if result is None:
            result = point if legal(point) else None
        if result is None:
            for distance_m in (5, 10, 20, 35, 55, 80):
                candidates = [(round(point[0]+distance_m*math.cos(i*math.pi/8), 3),
                               round(point[1]+distance_m*math.sin(i*math.pi/8), 3))
                              for i in range(16)]
                result = next((candidate for candidate in candidates
                               if legal(candidate)), None)
                if result is not None:
                    break
        chosen.append(list(result or point))
    generated = params.get('_auto_search_points') == points
    params['search_points'] = chosen
    if generated:
        params['_auto_search_points'] = deepcopy(chosen)


def _orient_patrol_checkpoints(task, obstacles, bounds, clearance, road_nodes):
    """Repair derived stations before testing a generated area's placement."""
    if task.get('task_type') != 'T-PTL' or task.get('target', {}).get('route'):
        return
    from types import SimpleNamespace
    from .templates import patrol_layout_key, patrol_loop
    params = task.get('params') or {}
    if not (params.get('follow_boundary') or 'checkpoints' not in params):
        return
    probe = SimpleNamespace(**deepcopy(task))
    probe.params.pop('_auto_patrol_layout', None)
    probe.params.pop('_auto_patrol_checkpoints', None)
    area, points, _ = patrol_loop(probe)
    if not area:
        return
    repair = dict(task, task_type='T-RCN', target={'area': area}, params=dict(
        params, search_points=[list(point) for point in points]))
    _orient_recon_start_points(repair, obstacles, bounds, clearance, road_nodes)
    params['_auto_patrol_layout'] = patrol_layout_key(probe)
    params['_auto_patrol_checkpoints'] = repair['params']['search_points']


def _scale_patrol_area(task, factor):
    """Shrink a patrol polygon around its centroid for dense small maps."""
    target = task.get("target") or {}
    value = target.get("patrol_area") or target.get("area")
    polygon = value.get("polygon") if isinstance(value, dict) else value
    if not isinstance(polygon, list) or len(polygon) < 3:
        return False
    centre = polygon_centroid(polygon)
    scaled = [
        [round(centre[0] + (float(point[0]) - centre[0]) * factor, 6),
         round(centre[1] + (float(point[1]) - centre[1]) * factor, 6)]
        for point in polygon
    ]
    key = "patrol_area" if "patrol_area" in target else "area"
    target[key] = (
        dict(value, polygon=scaled) if isinstance(value, dict) else scaled
    )
    task["target"] = target
    return True


def _valid_placement_prepared(
    tasks: Sequence[Dict[str, Any]],
    obstacles,
    bounds: Sequence[float],
    clearance: float = 0.0,
) -> bool:
    for task in tasks:
        task_clearance = _task_placement_clearance(task, clearance)
        for point in _clear_points(task):
            if not _inside_bounds(point, bounds):
                return False
            if not _point_is_clear(point, obstacles, task_clearance):
                return False
        for vertex in task_boundary_points(task):
            if not _inside_bounds(vertex, bounds):
                return False
    return True


def task_reachability(scenario):
    """Check generated ground seats on the planner's body-inflated grid.

    A point outside a building can still be in a disconnected courtyard.
    Air-eligible seats do not require ground connectivity. Match distinct
    vehicles so several individually reachable seats cannot reuse one unit.
    """
    from dataclasses import replace
    from .assignment import hungarian
    from .gate import gate_platform, prepare_no_go
    from .routing import Router, NoRouteError
    from .templates import decompose
    router = Router(scenario, [])
    obstacle_index = prepare_no_go(scenario.constraints)
    originals = {task.task_id: task for task in scenario.tasks}
    cache = {}

    def reachable(task):
        parent = replace(originals[task['task_id']], target=task['target'],
                         params=task.get('params') or {})
        # This preflight checks whether this one candidate target is reachable.
        # Cross-area task gates are evaluated by WaveBook after all five areas
        # have been placed; requiring their predecessor subtasks here rejects
        # every later-wave task before the dependency itself has a trial target.
        probe_parent = replace(parent, depends_on=[])
        scene = replace(scenario, tasks=[probe_parent])
        scene._task_access_router = router
        slots = decompose(scene)
        if parent.task_type == 'T-PTL':
            from .templates import patrol_has_loop, patrol_loop
            if patrol_has_loop(parent):
                from city_nav import NavMap
                from behaviors import PatrolBehavior
                _, checkpoints, _ = patrol_loop(parent)
                ground = {}
                for unit in scenario.platforms:
                    if (not unit.is_air and unit.status == 'READY'
                            and any(gate_platform(unit, slot, scene, obstacle_index)[0]
                                    for slot in slots)):
                        ground.setdefault(unit.platform_class, unit)
                nav = NavMap((router.x0, router.y0, router.x1, router.y1), [])
                nav.route_router = router
                probe = PatrolBehavior(
                    dict(job_id=parent.task_id, pos=list(checkpoints[0])),
                    nav, list(ground),
                    dict(parent.params, waypoints=checkpoints))
                probe.set_platform_caps({kind: dict(kind=kind, can_climb=False)
                                         for kind in ground})
                for kind, unit in ground.items():
                    route = probe.ground_routes.get(kind)
                    if (not route or probe._ground_route_blocked.get(kind)
                            or not router.connected_points(unit.position, route[0], unit)):
                        return False
        rows = []
        for slot in slots:
            eligible = [unit for unit in scenario.platforms
                        if gate_platform(unit, slot, scene, obstacle_index)[0]]
            # Placement cannot repair a missing capability/class or an
            # aircraft turning constraint. Leave those to the planner gate.
            if not eligible or any(unit.is_air for unit in eligible):
                continue
            point = slot.target.get('point')
            if point is None:
                continue
            point = tuple(float(v)*scene.cell_size_m for v in point)
            row = []
            for unit in scenario.platforms:
                ok = False
                if unit in eligible:
                    key = (unit.unit_id, point)
                    if key not in cache:
                        start = tuple(float(v)*scene.cell_size_m for v in unit.position)
                        try:
                            cache[key] = (router.profile_segment_free(point, point, unit)
                                          and router.connected_points(start, point, unit))
                        except NoRouteError:
                            cache[key] = False
                    ok = cache[key]
                row.append(0.0 if ok else 1e12)
            rows.append(row)
        return not rows or sum(rows[r][c] < 1e12 for r, c in hungarian(rows)) == len(rows)

    return reachable


def _valid_placement(
    tasks: Sequence[Dict[str, Any]],
    obstacles: Sequence[Sequence[Sequence[float]]],
    bounds: Sequence[float],
    clearance: float = 0.0,
) -> bool:
    return _valid_placement_prepared(
        tasks, _prepare_obstacles(obstacles), bounds, clearance
    )


def _grid_candidates(bounds, step=5.0):
    """Return deterministic fallback centers where a whole task may be placed."""
    margin = 5.0
    x = math.ceil((float(bounds[0]) + margin) / step) * step
    y = math.ceil((float(bounds[1]) + margin) / step) * step
    result = []
    while x <= float(bounds[2]) - margin:
        current_y = y
        while current_y <= float(bounds[3]) - margin:
            result.append((round(x, 3), round(current_y, 3)))
            current_y += step
        x += step
    return result


def _open_area_candidates(task, ranked, anchor, obstacles, clearance):
    """Prefer unobstructed rectangles while retaining dense-map fallbacks."""
    x0, y0, x1, y1 = _task_box(task)
    radius = max(x1 - x0, y1 - y0) / 2 + clearance
    deferred = []
    for x, y in ranked:
        dx, dy = x - anchor[0], y - anchor[1]
        box = (x0 + dx, y0 + dy, x1 + dx, y1 + dy)
        centre = ((box[0] + box[2]) / 2, (box[1] + box[3]) / 2)
        if any(_box_gap(box, other) <= clearance
               for _, other in obstacles.nearby(centre, radius)):
            deferred.append((x, y))
        else:
            yield (x, y)
    yield from deferred


def _patrol_candidates(task, ranked, anchor, obstacles, clearance):
    """Prefer stations that won't need to move after the route is checked."""
    from types import SimpleNamespace
    from motion_contract import envelope
    from .ground_targets import GROUND_CLASSES
    from .templates import patrol_loop

    # The mixed template has four seats, but many more derived checkpoints.
    # Discard any cached corrections tied to the previous map location.
    probe = SimpleNamespace(**deepcopy(task))
    probe.params.pop('_auto_patrol_checkpoints', None)
    _, loop, _ = patrol_loop(probe)
    margin = max(clearance, *(envelope(kind)["footprint_radius_m"]
                              for kind in GROUND_CLASSES))
    deferred = []
    for candidate in ranked:
        dx, dy = candidate[0] - anchor[0], candidate[1] - anchor[1]
        if all(_point_is_clear((x+dx, y+dy), obstacles, margin) for x, y in loop):
            yield candidate
        else:
            deferred.append(candidate)
    # Dense maps can still use the standard station repair and route checks.
    yield from deferred


def randomize_message(
    message: Dict[str, Any],
    map_id: str,
    seed: int,
    scenario_key: str = "", start_point=None, start_positions=None,
    constraints=None, ground_reachable=None, task_reachable=None,
) -> Tuple[Dict[str, Any], Dict[str, Any]]:
    """Move task geometry onto clear roads of ``map_id``.

    The original relative geometry is retained. Relay tasks move as one group
    because their phases exchange the same target object.
    """
    result = deepcopy(message)
    tasks = result.get("tasks")
    if not isinstance(tasks, list) or not tasks:
        raise ValueError("任务消息缺少 tasks，不能生成随机任务点")
    nodes, obstacles, bounds = _candidate_nodes(map_id)
    # The selected urban map is only part of the active geometry. Template
    # walls and user-authored no-go zones are retained by apply_map_to_formation
    # and enforced by the planner, so generated destinations must respect them
    # too. Otherwise a clear road node can put a gate inside a retained wall.
    obstacles = list(obstacles)
    for constraint in constraints or []:
        if constraint.get('type') != 'no_go':
            continue
        area = constraint.get('area')
        polygon = area.get('polygon') if isinstance(area, dict) else area
        if polygon:
            obstacles.append(polygon)
    frame = _frame(map_id)
    clearance = float((frame["doc"].get("runtime") or {}).get("grid_margin_m", 0.0))
    prepared_obstacles = _prepare_obstacles(obstacles)
    rng = random.Random(
        (int(seed) << 32)
        ^ sum(
            (index + 1) * ord(char)
            for index, char in enumerate(map_id + ":" + scenario_key)
        )
    )
    order = list(nodes)
    rng.shuffle(order)
    fallback = _grid_candidates(bounds)
    rng.shuffle(fallback)
    existing_meta = result.get("_meta") or {}
    existing_placement = existing_meta.get("task_placement") or {}
    previous = {
        str(item.get("task_id")): item
        for item in existing_placement.get("placements") or []
    }

    def source_anchor(task: Dict[str, Any]) -> Sequence[float]:
        previous_item = previous.get(str(task.get("task_id"))) or {}
        stored = previous_item.get("source_anchor")
        return tuple(stored) if stored else _task_anchor(task)

    selected: List[Point] = []
    boxes = []
    placements = []
    origin = start_point or source_anchor(tasks[0])
    initial_box = initial_position_box(start_positions, start_point)
    full_distance_test = map_id == 'overture_full'
    minimum_distance = 1000.0 if full_distance_test else 0.0
    minimum_initial_gap = 800.0 if full_distance_test else 20.0
    target_distance = 1200.0 if full_distance_test else 120.0
    far_distance = max(160.0, math.hypot(bounds[2]-bounds[0], bounds[3]-bounds[1]) * .30)
    # Send a non-dependent mission farther out; dependent targets keep their links.
    independent = [t for t in tasks if not t.get('depends_on') and not t.get('prerequisites')]
    area_tasks = [t for t in independent if any(key in t.get('target', {})
                 for key in ('area', 'patrol_area', 'defense_area', 'sector', 'route'))]
    far_task = (area_tasks or independent or tasks)[-1]['task_id'] if len(tasks)>1 else None
    distance = lambda p: math.hypot(p[0]-origin[0], p[1]-origin[1])

    def placement_box(task):
        box = _task_box(task)
        if full_distance_test:
            boundary = _box(task_boundary_points(task))
            return (min(box[0], boundary[0]), min(box[1], boundary[1]),
                    max(box[2], boundary[2]), max(box[3], boundary[3]))
        return box

    def place_task(task, candidates):
        template_anchor = source_anchor(task)
        anchor = _task_anchor(task)
        chosen = None
        remote = full_distance_test or task['task_id'] == far_task
        preferred_distance = target_distance if full_distance_test else (far_distance if remote else target_distance)
        ranks = {point: index for index, point in enumerate(candidates)}
        ranked = sorted(candidates, key=lambda p: (
            0 if distance(p)>=minimum_distance and (full_distance_test or not remote or distance(p)>=far_distance) else 1,
            -int(min(200, min((math.dist(p,old) for old in selected),default=0))/40),
            int(abs(distance(p)-preferred_distance)/60),
            ranks[p]))
        choices = []
        valid = []
        if full_distance_test and scenario_key == "interop_bench_multitask":
            if task.get("task_type") in ("T-SEC", "T-HLD"):
                ranked = _open_area_candidates(task, ranked, anchor, prepared_obstacles, clearance)
            elif (task.get("task_type") == "T-PTL"
                  and task.get("params", {}).get("follow_boundary")
                  and task.get("target", {}).get("patrol_area")
                  and not task["target"].get("route")):
                ranked = _patrol_candidates(task, ranked, anchor, prepared_obstacles, clearance)
        for candidate in ranked:
            if distance(candidate) < minimum_distance:
                continue
            dx = candidate[0] - float(anchor[0])
            dy = candidate[1] - float(anchor[1])
            trial = deepcopy(task)
            _translate_task(trial, dx, dy, move_assembly=full_distance_test)
            if trial.get('task_type') == 'T-RCN':
                area = _task_polygon_value(trial, ('area',))
                # Scan stations are projected inside this unchanged polygon.
                # Reject impossible translations before inspecting every road
                # node and building sixteen reachable stations for them.
                if area and (any(not _inside_bounds(point,bounds) for point in area)
                        or (initial_box is not None and
                            _box_gap(_box(area),initial_box) < minimum_initial_gap)):
                    continue
            box = placement_box(trial)
            # A large region can cover the parked fleet even if its center
            # is far away. This exclusion is mandatory, including fallback.
            if initial_box is not None and _box_gap(box, initial_box) < minimum_initial_gap:
                continue
            if any(not _inside_bounds(point, bounds)
                   for point in task_boundary_points(trial)):
                continue
            _orient_sec_boundary_posts(
                trial, prepared_obstacles, bounds, clearance
            )
            _orient_recon_start_points(
                trial, prepared_obstacles, bounds, clearance, nodes, ground_reachable)
            _orient_patrol_checkpoints(trial, prepared_obstacles, bounds, clearance, nodes)
            box = placement_box(trial)
            gap = min((_box_gap(box, old) for old in boxes), default=1000)
            if _valid_placement_prepared(
                [trial], prepared_obstacles, bounds, clearance
            ):
                if task_reachable is not None and not task_reachable(trial):
                    continue
                if boxes and gap < 20:
                    choices.append((gap, candidate, box))
                    continue
                valid.append((candidate, box))
                # Keep the neighbourhood ranking, but let the persisted seed
                # choose among several equally valid clear sites. Otherwise a
                # single "closest" cell makes two different seeds identical.
                # Full-map candidates are already ordered by the persisted
                # seed. Accept the first certified site to avoid rebuilding
                # several complete patrol routes just to choose one of them.
                needed = 1 if full_distance_test else 8
                if len(valid) >= needed:
                    break
        if valid:
            chosen, box = rng.choice(valid)
            boxes.append(box)
        if chosen is None and choices:
            _, chosen, box = max(choices, key=lambda item:item[0])
            boxes.append(box)
        return chosen, template_anchor, anchor, remote

    for task in tasks:
        patrol_area_scale = 1.0
        chosen, template_anchor, anchor, remote = place_task(task, order)
        if chosen is None and clearance > 0:
            # Road anchors are compact and fast, but a 60 m patrol/recon area
            # can still require all of its corners to fall between buildings.
            # Search a coarse map-wide grid before rejecting a reproducible
            # seed. Point tasks normally keep their road-node placement.
            chosen, template_anchor, anchor, remote = place_task(task, fallback)
        if chosen is None and not full_distance_test and task.get("task_type") == "T-PTL":
            # Dense small maps can leave no translation for the configured
            # heterogeneous patrol footprint. Preserve the mission center and
            # reduce only its span until all checkpoint destinations have the
            # required ground clearance. Large-map patrol geometry is already
            # placed above and never enters this fallback.
            for factor in (0.8, 0.65, 0.5, 0.35, 0.25, 0.15, 0.10, 0.075):
                trial = deepcopy(task)
                if not _scale_patrol_area(trial, factor):
                    break
                chosen, template_anchor, anchor, remote = place_task(
                    trial, order
                )
                if chosen is not None:
                    task.clear()
                    task.update(trial)
                    patrol_area_scale = factor
                    break
        if chosen is None:
            raise ValueError(
                "当前地图种子无法为任务 %s 生成满足距离、边界与净空的任务点"
                % task.get("task_id")
            )
        dx = chosen[0] - float(anchor[0])
        dy = chosen[1] - float(anchor[1])
        _translate_task(task, dx, dy, move_assembly=full_distance_test)
        _orient_sec_boundary_posts(
            task, prepared_obstacles, bounds, clearance
        )
        _orient_recon_start_points(
            task, prepared_obstacles, bounds, clearance, nodes, ground_reachable)
        _orient_patrol_checkpoints(task, prepared_obstacles, bounds, clearance, nodes)
        selected.append(chosen)
        placements.append({
            "task_id": task.get("task_id"),
            "anchor": list(chosen),
            "source_anchor": list(template_anchor),
            "distance_from_start_m": round(distance(chosen),3),
            "remote": remote,
            "patrol_area_scale": patrol_area_scale,
            "initial_clearance_m": (round(_box_gap(placement_box(task), initial_box), 3)
                                    if initial_box is not None else None),
        })

    result.setdefault("_meta", {})["task_placement"] = {
        "algorithm": "urban-road-distance-v4" if full_distance_test else "urban-road-spread-v3",
        "minimum_distance_from_start_m": minimum_distance,
        "preferred_distance_from_start_m": target_distance,
        "minimum_initial_clearance_m": minimum_initial_gap,
        "map_id": map_id,
        "seed": int(seed),
        "placements": placements,
        "initial_exclusion_box": list(initial_box) if initial_box is not None else None,
    }
    return result, result["_meta"]["task_placement"]
