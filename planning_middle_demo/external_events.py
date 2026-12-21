"""Seeded external contacts that enter a task area from outside it."""
from copy import deepcopy
import hashlib
import math
import random


EXTERNAL_TARGET_TYPES = ('UGV', 'TANK', 'PLANE', 'QUAV')
RANDOM_EXTERNAL_DEFAULTS = {
    'enabled': False,
    'seed': 0,
    'count': 4,
    'direction_mode': 'multiple',
    'single_direction': 'W',
    'start_delay_s': 20.0,
    'interval_s': 12.0,
    'speed_mps': 1.5,
    'standoff_m': 320.0,
    'penetration_m': 220.0,
    'track_duration_s': 15.0,
    'target_type': 'UGV',
    'authorized': False,
    'compliance': False,
    'kind': 'probe',
}
_FIELDS = set(RANDOM_EXTERNAL_DEFAULTS)


def _finite_number(value, field):
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError('%s 须为有限数值' % field)
    result = float(value)
    if not math.isfinite(result):
        raise ValueError('%s 须为有限数值' % field)
    return result


def normalize_random_external_events(value, task_id='task'):
    """Validate an editor/runtime configuration without sampling it."""
    if value is None:
        return dict(RANDOM_EXTERNAL_DEFAULTS, enabled=False)
    if not isinstance(value, dict):
        raise ValueError('%s.random_external_events 须为对象' % task_id)
    unknown = sorted(set(value) - _FIELDS)
    if unknown:
        raise ValueError('%s.random_external_events 含未约定字段: %s'
                         % (task_id, ', '.join(unknown)))
    result = dict(RANDOM_EXTERNAL_DEFAULTS)
    result.update(deepcopy(value))
    if not isinstance(result.get('enabled'), bool):
        raise ValueError('%s.random_external_events.enabled 须为布尔值'
                         % task_id)
    seed = result.get('seed')
    if seed in (None, ''):
        seed = 0
    if isinstance(seed, bool) or not isinstance(seed, (int, float)):
        raise ValueError('%s.random_external_events.seed 须为整数' % task_id)
    seed_number = int(seed)
    if seed_number != seed or seed_number < 0:
        raise ValueError('%s.random_external_events.seed 须为非负整数'
                         % task_id)
    result['seed'] = seed_number
    count = result.get('count')
    if isinstance(count, bool) or int(count) != count or not 1 <= int(count) <= 12:
        raise ValueError('%s.random_external_events.count 须为 1 到 12 的整数'
                         % task_id)
    result['count'] = int(count)
    if result.get('direction_mode') not in ('single', 'multiple'):
        raise ValueError('%s.random_external_events.direction_mode 须为 single/multiple' % task_id)
    if result.get('single_direction') not in ('E', 'N', 'W', 'S'):
        raise ValueError('%s.random_external_events.single_direction 须为 E/N/W/S' % task_id)
    for key in ('start_delay_s', 'interval_s', 'speed_mps', 'standoff_m',
                'penetration_m', 'track_duration_s'):
        result[key] = _finite_number(result.get(key), key)
    for key in ('start_delay_s', 'interval_s'):
        if result[key] < 0:
            raise ValueError('%s.random_external_events.%s 不能为负'
                             % (task_id, key))
    for key in ('speed_mps', 'standoff_m', 'penetration_m',
                'track_duration_s'):
        if result[key] <= 0:
            raise ValueError('%s.random_external_events.%s 须大于 0'
                             % (task_id, key))
    target_type = str(result.get('target_type') or '').upper()
    from target_registry import normalize_target_type
    try:
        target_type = normalize_target_type(target_type)
    except ValueError as exc:
        raise ValueError('%s.random_external_events.target_type 无效: %s'
                         % (task_id, exc)) from None
    if target_type not in EXTERNAL_TARGET_TYPES:
        raise ValueError(
            '%s.random_external_events.target_type 须为 %s'
            % (task_id, '/'.join(EXTERNAL_TARGET_TYPES)))
    result['target_type'] = target_type
    for key in ('authorized', 'compliance'):
        if not isinstance(result.get(key), bool):
            raise ValueError('%s.random_external_events.%s 须为布尔值'
                             % (task_id, key))
    kind = str(result.get('kind') or 'probe')
    if kind not in ('probe', 'assault', 'intruder'):
        raise ValueError('%s.random_external_events.kind 无效' % task_id)
    result['kind'] = kind
    return result


def _inside(point, polygon):
    if not polygon:
        return False
    x, y = point
    inside = False
    for index, (x0, y0) in enumerate(polygon):
        x1, y1 = polygon[(index + 1) % len(polygon)]
        if ((y0 > y) != (y1 > y)
                and x < (x1 - x0) * (y - y0) / (y1 - y0) + x0):
            inside = not inside
    return inside


def _edge_radius(center, angle, polygon, circle_radius):
    dx, dy = math.cos(angle), math.sin(angle)
    if circle_radius:
        return float(circle_radius)
    high = 1.0
    while _inside((center[0] + dx * high, center[1] + dy * high), polygon):
        high *= 2.0
        if high > 1.0e6:
            raise ValueError('任务区边界无法生成随机外部事件')
    low = 0.0
    for _ in range(40):
        middle = (low + high) / 2.0
        if _inside((center[0] + dx * middle,
                    center[1] + dy * middle), polygon):
            low = middle
        else:
            high = middle
    return max(0.0, low)


def _within_bounds(point, bounds, margin=1.0):
    if not bounds or len(bounds) != 4:
        return True
    return (float(bounds[0]) + margin <= point[0] <= float(bounds[2]) - margin
            and float(bounds[1]) + margin <= point[1]
            <= float(bounds[3]) - margin)


def _stable_seed(config_seed, job_id, task_type):
    if config_seed:
        return int(config_seed)
    digest = hashlib.sha256(
        ('%s|%s|random-external-events' % (job_id, task_type)).encode('utf-8')
    ).digest()
    return int.from_bytes(digest[:8], 'big') & 0x7fffffffffffffff


def _candidate_path(center, angle, polygon, region_radius_m, cfg, bounds):
    """Return one ingress path for a fixed direction, or None if it is blocked."""
    edge = _edge_radius(center, angle, polygon, region_radius_m)
    depth = min(edge, cfg['penetration_m'])
    standoff = cfg['standoff_m']
    start_radius = edge + standoff
    goal_radius = max(0.0, edge - depth)
    start = [center[0] + math.cos(angle) * start_radius,
             center[1] + math.sin(angle) * start_radius]
    goal = [center[0] + math.cos(angle) * goal_radius,
            center[1] + math.sin(angle) * goal_radius]
    start_inside = (_inside(start, polygon)
                    if polygon
                    else math.dist(start, center) <= region_radius_m)
    goal_inside = (_inside(goal, polygon)
                   if polygon
                   else math.dist(goal, center) <= region_radius_m)
    if (not start_inside and goal_inside
            and _within_bounds(start, bounds)
            and _within_bounds(goal, bounds)):
        return (start, goal, angle)
    return None


def generate_external_specs(
        config, *, job_id, task_type, center, polygon=None,
        region_radius_m=0.0, bounds=None, start_origin_s=0.0,
        focus_points=None, focus_radius_m=10.0, path_planner=None):
    """Return one deterministic ingress path per configured external contact.

    Directions are sampled around the whole perimeter, independently of posts.
    ``focus_points`` only exclude starts inside their sensing envelopes.  The
    configured standoff is never silently shortened to fit the map.
    """
    cfg = normalize_random_external_events(config, job_id)
    if not cfg['enabled']:
        return []
    center = [float(center[0]), float(center[1])]
    polygon = [[float(point[0]), float(point[1])] for point in (polygon or [])]
    if not polygon and region_radius_m <= 0:
        raise ValueError('随机外部事件需要任务区多边形或中心半径')
    rng = random.Random(_stable_seed(cfg['seed'], job_id, task_type))
    specs = []
    angle_offset = rng.random() * 2.0 * math.pi
    focus = [[float(point[0]), float(point[1])]
             for point in (focus_points or [])]
    focus_radius = max(float(focus_radius_m), 0.0)
    sector_counts = [0, 0, 0, 0]
    single_sector = ('E', 'N', 'W', 'S').index(cfg['single_direction'])
    multi = cfg['direction_mode'] == 'multiple'
    def sector(angle):
        return int(math.floor((angle + math.pi / 4.0) / (math.pi / 2.0))) % 4
    for index in range(cfg['count']):
        chosen = None
        # Spread contacts around the perimeter, then try a shuffled full sweep
        # when a preferred direction lies beyond the map boundary.
        preferred = angle_offset + 2.0 * math.pi * (
            index + rng.uniform(-0.25, 0.25)) / cfg['count']
        alternatives = [angle_offset + 2.0 * math.pi * n / 96.0
                        for n in range(96)]
        rng.shuffle(alternatives)
        candidates = [preferred] + alternatives
        if multi and task_type == 'T-SEC' and cfg['count'] >= 4:
            # Exhaust underrepresented directions before reusing a side.
            candidates.sort(key=lambda angle: sector_counts[sector(angle)])
        for angle in candidates:
            if not multi and sector(angle) != single_sector:
                continue
            if (multi and task_type == 'T-SEC' and cfg['count'] >= 4
                    and sector_counts[sector(angle)] > min(sector_counts)):
                continue
            path = _candidate_path(center, angle, polygon,
                                   region_radius_m, cfg, bounds)
            if path is None:
                continue
            if (cfg['standoff_m'] >= focus_radius and
                    any(math.dist(point, path[0]) <= focus_radius for point in focus)):
                continue
            if any(math.dist(spec['start'], path[0]) < min(
                    cfg['standoff_m'] * 0.5, 40.0) for spec in specs):
                continue
            # Vary the interior destination laterally; paths need not converge
            # on the centre or line up with a stationed platform.
            start, goal, _ = path
            lateral = min(cfg['penetration_m'] * 0.4,
                          max(1.0, math.dist(goal, center) * 0.5))
            shift = rng.uniform(-lateral, lateral)
            shifted = [goal[0] - math.sin(angle) * shift,
                       goal[1] + math.cos(angle) * shift]
            if (_within_bounds(shifted, bounds) and
                    (_inside(shifted, polygon) if polygon else
                     math.dist(shifted, center) < region_radius_m)):
                goal = shifted
            route = path_planner(start, goal, cfg['target_type']) if path_planner else None
            if path_planner and not route:
                continue
            chosen = (start, goal, angle, route)
            break
        if chosen is None:
            raise ValueError(
                '%s 任务区外围没有可用的随机进入路径，请缩小 standoff_m '
                '或为任务区保留地图外侧空间' % job_id)
        start, goal, angle, route = chosen
        safe_id = ''.join(ch if ch.isalnum() else '_'
                          for ch in str(job_id)).strip('_') or 'TASK'
        target_id = 'EXT-%s-%02d' % (safe_id, index + 1)
        sector_counts[sector(angle)] += 1
        direction = ('E', 'N', 'W', 'S')[sector(angle)]
        specs.append(dict(
            target_id=target_id,
            start=[round(value, 3) for value in start],
            goal=[round(value, 3) for value in goal],
            speed_mps=cfg['speed_mps'],
            t_start_s=start_origin_s + cfg['start_delay_s']
            + index * cfg['interval_s'],
            target_type=cfg['target_type'],
            team='red',
            authorized=cfg['authorized'],
            compliance=cfg['compliance'],
            kind=cfg['kind'],
            direction=direction,
            track_duration_s=cfg['track_duration_s'],
            external_generated=True,
            ingress=True,
        ))
        if route:
            specs[-1]['path'] = [[round(float(v), 6) for v in point[:2]] for point in route]
    return specs


def ingress_path_to_goal(config, *, angle, center, polygon, region_radius_m,
                         bounds, goal, path_planner, target_type=None,
                         require_inside=True):
    """Build one certified far-off ingress aimed at an interior coverage point.

    The start still uses the configured standoff outside the task polygon.
    Only the interior endpoint is supplied by the caller, so a patrol can
    route a random event into a point its loop actually observes without
    placing the event beside a platform or shortening the standoff.
    """
    cfg = normalize_random_external_events(config)
    goal = [float(goal[0]), float(goal[1])]
    inside = (_inside(goal, polygon) if polygon
              else math.dist(goal, center) < float(region_radius_m))
    if (require_inside and not inside) or not _within_bounds(goal, bounds):
        return None
    candidate = _candidate_path(
        [float(center[0]), float(center[1])], float(angle), polygon,
        region_radius_m, cfg, bounds)
    if candidate is None:
        return None
    start = candidate[0]
    kind = str(target_type or cfg['target_type']).upper()
    route = (path_planner(start, goal, kind) if path_planner
             else [start, goal])
    if not route:
        return None
    points = [[round(float(p[0]), 6), round(float(p[1]), 6)] for p in route]
    return dict(start=points[0], goal=goal, path=points, angle=float(angle))


def path_length(spec):
    points = spec.get('path') or [spec['start'], spec['goal']]
    return sum(math.dist(a[:2], b[:2]) for a, b in zip(points, points[1:]))


def contact_position(spec, elapsed_s):
    """Sample a certified polyline by travelled distance, including zero legs."""
    points = spec.get('path') or [spec['start'], spec['goal']]
    remaining = max(0.0, elapsed_s) * float(spec['speed_mps'])
    for first, second in zip(points, points[1:]):
        length = math.dist(first[:2], second[:2])
        if length > 1e-9 and remaining <= length:
            fraction = remaining / length
            return [first[i] + (second[i]-first[i])*fraction for i in (0, 1)]
        remaining -= length
    return list(points[-1][:2])


def rcn_target(spec):
    target = deepcopy(spec)
    target.update(
        move_after_s=0.0,
        start_delay_s=float(spec.get('t_start_s', 0.0)),
        track_outside_s=float(spec.get('track_duration_s', 15.0)),
        entry_tracking=True,
        move_from_start=True,
    )
    return target


def patrol_target(spec):
    target = deepcopy(spec)
    target['start_after_patrol_s'] = float(spec.get('t_start_s', 0.0))
    return target


def containment_target(spec):
    target = deepcopy(spec)
    target['t_start_s'] = float(spec.get('t_start_s', 0.0))
    return target


def hold_event(spec):
    event = deepcopy(spec)
    event['t_s'] = float(spec.get('t_start_s', 0.0))
    return event


def asl_external_target(spec):
    return deepcopy(spec)
