"""Task perception overrides bounded by each platform's sensor capability."""
import math


def task_radius(params, kind, maximum=None, *, can_climb=False, default=None):
    mode = params.get('sensor_radius_mode')
    if mode not in (None, 'inherit', 'override'):
        raise ValueError('sensor_radius_mode 必须为 inherit 或 override')
    if mode == 'inherit':
        if maximum is None:
            raise ValueError('继承感知半径需要平台 sensor.range_m')
        value = maximum
    elif mode == 'override':
        value = (params.get('sensor_radius_by_class_m') or {}).get(kind, maximum)
        if value is None:
            raise ValueError('缺少平台感知能力上限')
    else:
        # Frozen legacy inputs retain their original effective-radius semantics.
        value = (params.get('sensor_radius_by_class_m') or {}).get(kind)
        if value is None:
            value = params.get('sensor_radius_m', default)
            if isinstance(value, dict):
                value = value.get('air' if can_climb else 'ground', default)
        if value is None:
            return maximum
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or value <= 0:
        raise ValueError('感知半径必须为大于0的有限数值')
    if mode is not None and maximum is not None and value > maximum + 1e-6:
        raise ValueError('任务感知半径 %.2f 米超过平台能力上限 %.2f 米' % (value, maximum))
    return float(value)


def resolve_platform_radii(params, pids, caps):
    """Expand a task-level sensor policy into one record per platform.

    The workbench must be able to explain every missing circle.  A platform
    either receives a positive numeric radius or a concrete reason; silently
    falling back to a renderer default is what made the same scene show
    circles on some agents and nothing on others.
    """
    mode = params.get('sensor_radius_mode')
    class_map = params.get('sensor_radius_by_class_m') or {}
    scalar = params.get('sensor_radius_m')
    resolved = {}
    for pid in pids:
        cap = caps.get(pid) or {}
        kind = cap.get('kind')
        maximum = cap.get('sensor_range_m')
        can_climb = bool(cap.get(
            'can_climb',
            str(kind or '').upper() in ('PLANE', 'QUAV')))
        sensor = cap.get('sensor')
        entry = dict(kind=kind, radius_m=None, source='none', reason=None)
        # A missing ``sensor`` key only means the caller did not include
        # capability metadata; it is not proof that the platform is blind.
        # Only an explicit "none" or a zero range removes the circle.
        has_sensor = not (
            str(sensor or '').lower() == 'none'
            or sensor is False
            or (isinstance(maximum, (int, float)) and maximum <= 0))
        if not has_sensor:
            entry['reason'] = '平台无传感器能力'
            resolved[pid] = entry
            continue
        try:
            value = task_radius(params, kind, maximum,
                                can_climb=can_climb)
        except ValueError as exc:
            entry['reason'] = str(exc)
            resolved[pid] = entry
            continue
        if value is None or float(value) <= 0:
            entry['reason'] = '平台未配置有效感知距离'
            resolved[pid] = entry
            continue
        entry['radius_m'] = float(value)
        if mode == 'inherit':
            entry['source'] = 'inherit'
        elif mode == 'override':
            entry['source'] = ('class' if kind in class_map
                               else 'capability_inherit')
        elif kind in class_map:
            entry['source'] = 'class_legacy'
        elif isinstance(scalar, dict):
            entry['source'] = 'scalar_group'
        elif scalar is not None:
            entry['source'] = 'scalar'
        else:
            entry['source'] = 'capability_default'
        resolved[pid] = entry
    return resolved
