"""Task-space capacity, platform-envelope, sensing and access audit.

Generated area tasks need room for their platform footprints and effective
sensor policy. Frozen legacy tasks remain readable: the audit reports their
space warnings, while hard validation preserves the historical QUAV spacing
and map-bound checks.
"""
import math
from functools import lru_cache
from types import SimpleNamespace

from .platform_profiles import profile_for


_AIR_CLASSES = ("PLANE", "QUAV")


@lru_cache(maxsize=1)
def separation_policy():
    return profile_for('QUAV').get('separation', {})


def quad_spacing_m(subject=None):
    from motion_contract import envelope
    policy = separation_policy()
    body = 2.0 * float(envelope(subject or 'QUAV')['footprint_radius_m'])
    return max(float(policy.get('horizontal_m', 12.0)),
               body + 2.0 * float(policy.get('rotor_margin_m', 2.0)))


def task_classes_and_counts(task):
    """Return the positive platform classes and counts authored on a task."""
    from .demo_defaults import TASK_FLEETS
    mix = (task.get('params') or {}).get('platform_mix') or {}
    counts = mix.get('counts')
    if isinstance(counts, dict):
        return {
            str(kind).upper(): int(value)
            for kind, value in counts.items()
            if (isinstance(value, (int, float))
                and not isinstance(value, bool) and int(value) > 0)
        }
    if mix.get('classes'):
        value = max(1, int(mix.get('min_each', 1) or 1))
        return {str(kind).upper(): value for kind in mix['classes']}
    return {
        str(kind).upper(): int(count)
        for kind, count in TASK_FLEETS.get(task.get('task_type'), {}).items()
        if int(count) > 0
    }


def _sensor_policy(params, classes):
    """Resolve effective radii without weakening task-level sensor policy."""
    from .demo_defaults import TASK_SENSOR_RADII_M
    from sensor_ranges import task_radius
    rows = {}
    for kind in classes:
        can_climb = kind in _AIR_CLASSES
        try:
            radius = task_radius(
                params, kind, None, can_climb=can_climb,
                default=TASK_SENSOR_RADII_M.get(kind, 0.0))
        except ValueError as exc:
            rows[kind] = dict(radius_m=None, error=str(exc))
            continue
        if radius is None or not math.isfinite(float(radius)) or radius <= 0:
            rows[kind] = dict(
                radius_m=None, error='未配置有效任务感知半径')
            continue
        mode = params.get('sensor_radius_mode')
        class_map = params.get('sensor_radius_by_class_m') or {}
        scalar = params.get('sensor_radius_m')
        if mode == 'inherit':
            source = 'inherit'
        elif mode == 'override':
            source = ('class' if kind in class_map
                      else 'capability_inherit')
        elif kind in class_map:
            source = 'class_legacy'
        elif isinstance(scalar, dict):
            source = 'scalar_group'
        elif scalar is not None:
            source = 'scalar'
        else:
            source = 'capability_default'
        rows[kind] = dict(radius_m=float(radius), source=source)
    return rows


def _envelope_reach_m(classes):
    from motion_contract import envelope
    return {
        kind: 2.0 * float(envelope(kind)['footprint_radius_m'])
        for kind in classes
    }


def quad_minimum_span_m(task):
    """Legacy hard requirement: one square seat per quadrotor."""
    count = int(task_classes_and_counts(task).get('QUAV', 0))
    if count <= 0:
        return 0.0
    return math.ceil(math.sqrt(count)) * quad_spacing_m()


def minimum_span_m(task):
    """Hard span needed by platform envelopes and separated QUAV seats."""
    counts = task_classes_and_counts(task)
    envelope_reach = _envelope_reach_m(counts)
    return max(
        [quad_minimum_span_m(task)]
        + list(envelope_reach.values())
    )


def _polygon_span(polygon):
    return [
        max(float(point[axis]) for point in polygon)
        - min(float(point[axis]) for point in polygon)
        for axis in (0, 1)
    ]


def _sample_polygon(polygon, spacing_m=20.0):
    """Return deterministic interior/edge samples for a connectivity audit."""
    from .geometry import point_in_polygon
    xs = [float(point[0]) for point in polygon]
    ys = [float(point[1]) for point in polygon]
    spacing = max(5.0, float(spacing_m))
    cols = max(2, min(25, int(math.ceil((max(xs) - min(xs)) / spacing)) + 1))
    rows = max(2, min(25, int(math.ceil((max(ys) - min(ys)) / spacing)) + 1))
    points = []
    for row in range(rows):
        y = min(ys) + (max(ys) - min(ys)) * row / max(1, rows - 1)
        for col in range(cols):
            x = min(xs) + (max(xs) - min(xs)) * col / max(1, cols - 1)
            point = (round(x, 6), round(y, 6))
            if (row in (0, rows - 1) or col in (0, cols - 1)
                    or point_in_polygon(point, polygon)):
                points.append(point)
    points.extend(
        (round(float(point[0]), 6), round(float(point[1]), 6))
        for point in polygon)
    return list(dict.fromkeys(points))


def _connectivity_audit(polygon, router, platform_classes):
    if router is None or not hasattr(router, 'profile_segment_free'):
        return dict(status='not_checked',
                    reason='没有提供可按平台包络检查的 router')
    classes = [kind for kind in platform_classes if kind not in _AIR_CLASSES]
    if not classes:
        return dict(status='air_only',
                    reason='任务没有需要地面连通性检查的平台')
    span = _polygon_span(polygon)
    sample_m = max(10.0, min(30.0, min(span) / 10.0))
    points = _sample_polygon(polygon, sample_m)
    rows = []
    errors = []
    for kind in classes:
        free_points = []
        for point in points:
            try:
                free = bool(router.profile_segment_free(
                    point, point, kind))
            except (KeyError, TypeError, ValueError, RuntimeError):
                free = False
            if free:
                free_points.append(point)
        parent = list(range(len(free_points)))

        def find(index):
            while parent[index] != index:
                parent[index] = parent[parent[index]]
                index = parent[index]
            return index

        def union(left, right):
            first, second = find(left), find(right)
            if first != second:
                parent[second] = first

        buckets = {}
        for index, point in enumerate(free_points):
            key = (math.floor(point[0] / sample_m),
                   math.floor(point[1] / sample_m))
            buckets.setdefault(key, []).append(index)
        checked = set()
        for left, first in enumerate(free_points):
            cell = (math.floor(first[0] / sample_m),
                    math.floor(first[1] / sample_m))
            candidates = []
            for dx in (-1, 0, 1):
                for dy in (-1, 0, 1):
                    candidates.extend(buckets.get(
                        (cell[0] + dx, cell[1] + dy), ()))
            for right in candidates:
                if right <= left:
                    continue
                second = free_points[right]
                if math.dist(first, second) > sample_m * 1.6 + 1e-6:
                    continue
                pair = (left, right)
                if pair in checked:
                    continue
                checked.add(pair)
                try:
                    if router.profile_segment_free(first, second, kind):
                        union(left, right)
                except (KeyError, TypeError, ValueError, RuntimeError):
                    continue
        sizes = {}
        for index in range(len(free_points)):
            root = find(index)
            sizes[root] = sizes.get(root, 0) + 1
        largest = max(sizes.values(), default=0)
        ratio = largest / float(len(free_points)) if free_points else 0.0
        status = 'passed' if free_points and ratio >= 0.5 else 'insufficient'
        rows.append(dict(
            platform_class=kind,
            sampled_points=len(points),
            free_points=len(free_points),
            largest_component_points=largest,
            largest_component_ratio=round(ratio, 3),
            status=status,
        ))
        if status != 'passed':
            errors.append('%s 在任务区内的样本不足或不连通' % kind)
    return dict(
        status='passed' if not errors else 'insufficient',
        sample_spacing_m=round(sample_m, 3),
        platform_rows=rows,
        errors=errors,
    )


def _patrol_layout_audit(task, polygon, counts):
    if task.get('task_type') != 'T-PTL':
        return None
    from .templates import derive_patrol_layout
    crew = max(1, int(task.get('min_units') or sum(counts.values()) or 1))
    probe = SimpleNamespace(
        task_id=task.get('task_id'), task_type='T-PTL',
        params=dict(task.get('params') or {}), min_units=crew,
    )
    try:
        return derive_patrol_layout(probe, polygon)
    except (ValueError, TypeError, KeyError) as exc:
        return dict(error=str(exc))


def audit_task_space(task, bounds=None, router=None, platform_classes=()):
    """Return a serializable audit instead of coupling it to a renderer."""
    from .demo_defaults import _task_area
    key, polygon = _task_area(task)
    counts = task_classes_and_counts(task)
    classes = tuple(dict.fromkeys(
        list(counts)
        + [str(kind).upper() for kind in platform_classes if kind]))
    if key is None or not polygon:
        return dict(
            task_id=task.get('task_id'), task_type=task.get('task_type'),
            status='not_applicable', reason='点状或非面状任务',
            platform_classes=list(classes), platform_counts=dict(counts))
    spans = _polygon_span(polygon)
    envelope = _envelope_reach_m(classes)
    sensors = _sensor_policy(dict(task.get('params') or {}), classes)
    required = minimum_span_m(task)
    quad_required = quad_minimum_span_m(task)
    sensor_span = max(
        [2.0 * row['radius_m'] for row in sensors.values()
         if row.get('radius_m') is not None] or [0.0])
    warnings = []
    if min(spans) + 1e-8 < quad_required:
        warnings.append('区域边长不足以容纳全部 QUAV 间隔')
    if min(spans) + 1e-8 < max(envelope.values(), default=0.0):
        warnings.append('区域边长小于最大平台包络')
    if min(spans) + 1e-8 < sensor_span:
        warnings.append('区域边长小于任务感知直径')
    inside = (
        None if not bounds else
        all(bounds[0] <= point[0] <= bounds[2]
            and bounds[1] <= point[1] <= bounds[3]
            for point in polygon)
    )
    if inside is False:
        warnings.append('任务区域越出地图边界')
    connectivity = _connectivity_audit(polygon, router, classes)
    if connectivity.get('status') == 'insufficient':
        warnings.extend(connectivity.get('errors') or [])
    patrol = _patrol_layout_audit(task, polygon, counts)
    if patrol and patrol.get('revisit_feasible') is False:
        warnings.append('巡逻复查周期在当前速度与兵力下不可满足')
    return dict(
        task_id=task.get('task_id'), task_type=task.get('task_type'),
        status='passed' if not warnings else 'warning',
        target_key=key,
        span_m=[round(value, 3) for value in spans],
        quad_minimum_span_m=round(quad_required, 3),
        required_span_m=round(required, 3),
        platform_classes=list(classes),
        platform_counts=dict(counts),
        envelope_reach_m={
            kind: round(value, 3)
            for kind, value in sorted(envelope.items())
        },
        sensor_radii_m={
            kind: ({
                **row,
                **({'radius_m': round(row['radius_m'], 3)}
                   if row.get('radius_m') is not None else {})
            })
            for kind, row in sorted(sensors.items())
        },
        sensor_span_m=round(sensor_span, 3),
        inside_bounds=inside,
        patrol_layout=patrol,
        connectivity=connectivity,
        warnings=warnings,
    )


def validate_task_space(task, bounds=None, router=None,
                        platform_classes=(), *, strict=False):
    """Reject impossible legacy slots; strict mode enforces the full audit."""
    audit = audit_task_space(
        task, bounds=bounds, router=router,
        platform_classes=platform_classes)
    if audit['status'] == 'not_applicable':
        return audit
    spans = audit['span_m']
    quad_required = float(audit['quad_minimum_span_m'])
    if min(spans) + 1e-8 < quad_required:
        raise ValueError(
            'task_area_infeasible: %s needs at least %.2f x %.2f m for '
            'QUAV slots; got %.2f x %.2f m'
            % (task.get('task_id'), quad_required, quad_required, *spans))
    if bounds and not audit['inside_bounds']:
        raise ValueError(
            'task_area_outside_map: %s' % task.get('task_id'))
    if strict and audit['status'] != 'passed':
        raise ValueError(
            'task_space_audit_failed: %s: %s'
            % (task.get('task_id'), '; '.join(audit['warnings'])))
    return audit
