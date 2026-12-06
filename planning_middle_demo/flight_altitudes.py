"""Assign separated mission altitude targets without changing current poses."""
import math

from motion_contract import ConstraintViolation, envelope
from vehicle_kinematics import limits_for


def assign_air_altitudes(params, caps):
    original = dict(params.get('air_altitude') or {})
    assigned = dict(original)
    layers = []
    changes = []
    # Hovering aircraft retain their low working layer; fixed wings fit above it.
    for pid, cap in sorted(caps.items(), key=lambda row: (row[1].get('kind') == 'PLANE', row[0])):
        kind = cap.get('kind')
        if not cap.get('can_climb') or kind not in ('PLANE', 'QUAV'):
            continue
        from types import SimpleNamespace
        subject=SimpleNamespace(kind=kind,motion_spec=cap.get('motion') or {})
        limits = limits_for(subject, float(cap.get('speed') or 1))
        requested = float(original.get(pid, params.get('air_altitude_m', cap.get('start_z', 0))) or 0)
        altitude = max(float(cap.get('start_z') or 0), requested, limits.min_altitude_agl)
        shape = envelope(subject)
        half_height = float(shape['height_m']) / 2 + float(shape['vertical_margin_m'])
        for previous, previous_half in sorted(layers):
            separation = half_height + previous_half + 1.0
            if abs(altitude - previous) < separation - 1e-7:
                altitude = math.ceil((previous + separation) / 5.0) * 5.0
        if altitude > limits.max_altitude_agl + 1e-7:
            raise ConstraintViolation('mission_air_altitude_layers_exhausted: ' + pid)
        layers.append((altitude, half_height))
        assigned[pid] = altitude
        if abs(altitude - requested) > 1e-7:
            changes.append(dict(pid=pid, requested_altitude_m=requested, altitude_m=altitude))
    return assigned, changes
