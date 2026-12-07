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
