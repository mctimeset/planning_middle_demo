"""Seeded external contacts that enter a task area from outside it."""
from copy import deepcopy
import hashlib
import math
import random


EXTERNAL_TARGET_TYPES = ('UGV', 'TANK', 'PLANE', 'QUAV')
RANDOM_EXTERNAL_DEFAULTS = {
    'enabled': False,
    'seed': 0,
    'count': 1,
    'start_delay_s': 20.0,
    'interval_s': 30.0,
    'speed_mps': 4.0,
    'standoff_m': 45.0,
    'penetration_m': 80.0,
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
    for scale in (1.0, 0.8, 0.6, 0.4, 0.25):
        standoff = cfg['standoff_m'] * scale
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


def _segment_distance(point, start, goal):
    """Lateral clearance from a place to the ingress segment."""
    vx, vy = goal[0] - start[0], goal[1] - start[1]
    length2 = vx * vx + vy * vy
    if length2 <= 0.0:
        return math.dist(point, start)
    fraction = ((point[0] - start[0]) * vx
                + (point[1] - start[1]) * vy) / length2
    fraction = max(0.0, min(1.0, fraction))
    return math.hypot(point[0] - (start[0] + vx * fraction),
                      point[1] - (start[1] + vy * fraction))


def generate_external_specs(
        config, *, job_id, task_type, center, polygon=None,
        region_radius_m=0.0, bounds=None, start_origin_s=0.0,
        focus_points=None, focus_radius_m=10.0):
    """Return one deterministic ingress path per configured external contact.

    ``focus_points`` are task places that platforms actually occupy (gates,
    posts, checkpoints, key points).  When supplied, candidate directions
    around them are tried first so a contact that stops shortly after crossing
    a large task boundary still enters a real sensor/weapon envelope.  The
    direction remains seeded and is chosen from the shuffled candidate set;
    the unconstrained random sweep stays as the fallback.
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
    for index in range(cfg['count']):
        chosen = None
        if focus:
            options = []
            for point in focus:
                base = math.atan2(point[1] - center[1],
                                  point[0] - center[0])
                for delta in (0.0, -0.04, 0.04, -0.08, 0.08,
                              -0.12, 0.12, -0.16, 0.16):
                    options.append(base + delta + rng.uniform(-0.01, 0.01))
            rng.shuffle(options)
            for angle in options:
                path = _candidate_path(center, angle, polygon,
                                       region_radius_m, cfg, bounds)
                if path is None:
                    continue
                if any(_segment_distance(point, path[0], path[1])
                       <= focus_radius
                       for point in focus):
                    chosen = path
                    break
        for attempt in range(96):
            if chosen is not None:
                break
            angle = angle_offset + (2.0 * math.pi * attempt / 96.0
                                    + rng.uniform(-0.025, 0.025))
            chosen = _candidate_path(center, angle, polygon,
                                     region_radius_m, cfg, bounds)
        if chosen is None:
            raise ValueError(
                '%s 任务区外围没有可用的随机进入路径，请缩小 standoff_m '
                '或为任务区保留地图外侧空间' % job_id)
        start, goal, angle = chosen
        safe_id = ''.join(ch if ch.isalnum() else '_'
                          for ch in str(job_id)).strip('_') or 'TASK'
        target_id = 'EXT-%s-%02d' % (safe_id, index + 1)
        direction = ('N' if math.sin(angle) >= 0.0 else 'S')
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
    return specs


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
