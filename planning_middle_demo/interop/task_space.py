"""Minimum task capacity; task polygons do not authorize travel outside maps."""
import math
from functools import lru_cache

from .platform_profiles import profile_for


@lru_cache(maxsize=1)
def separation_policy():
    return profile_for('QUAV').get('separation', {})


def quad_spacing_m(subject=None):
    from motion_contract import envelope
    policy = separation_policy()
    body = 2.0 * float(envelope(subject or 'QUAV')['footprint_radius_m'])
    return max(float(policy.get('horizontal_m', 12.0)),
               body + 2.0 * float(policy.get('rotor_margin_m', 2.0)))


def minimum_span_m(task):
    from .demo_defaults import TASK_FLEETS
    mix = (task.get('params') or {}).get('platform_mix') or {}
    counts = mix.get('counts')
    if counts is None:
        counts = ({kind: mix.get('min_each', 1) for kind in mix['classes']}
                  if mix.get('classes') else TASK_FLEETS.get(task.get('task_type'), {}))
    count = int(counts.get('QUAV', 0))
    if count <= 0:
        return 0.0
    side = math.ceil(math.sqrt(count))
    return side * quad_spacing_m()


def validate_task_space(task, bounds=None):
    from .demo_defaults import _task_area
    _key, polygon = _task_area(task)
    if not polygon:
        return
    spans = [max(p[axis] for p in polygon) - min(p[axis] for p in polygon)
             for axis in (0, 1)]
    required = minimum_span_m(task)
    if min(spans) + 1e-8 < required:
        raise ValueError('task_area_infeasible: %s needs at least %.2f x %.2f m for QUAV slots; got %.2f x %.2f m'
                         % (task.get('task_id'), required, required, *spans))
    if bounds and any(not (bounds[0] <= point[0] <= bounds[2]
                           and bounds[1] <= point[1] <= bounds[3]) for point in polygon):
        raise ValueError('task_area_outside_map: %s' % task.get('task_id'))
