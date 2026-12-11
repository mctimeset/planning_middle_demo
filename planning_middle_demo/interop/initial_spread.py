"""Separate overlapping initial bodies before a strict-profile run starts.

The raw 4.1 templates keep a compact five-metre column on purpose (they were
written for a 2 m generic body).  Once real envelopes are enforced, a tank
row is wider than that column and every ground platform begins inside a
neighbour's swept envelope, so the traffic guard can never accept a first
move.  Existing mesh-map deployments already place units on clear road
points; this pass is a no-op there and only re-spaces the untouched cases.

The column mixes UGV and tank rows, so a single ring around the whole
connected group would need tens of metres of radius and usually lands in a
no-go cell.  Instead, overlapping pairs are relaxed apart iteratively while
each candidate point is checked against the static map.  This keeps the
original layout as close as possible and terminates once every ground pair
meets the envelope separation.
"""
import math

# Parking keeps dithering inside an arrival window (>= 0.45 m) and the last
# approach adds another 0.35 m of queue buffer.  A bare body-touching ring
# leaves two returning tanks unable to settle on adjacent home slots, so the
# ring keeps room for that whole window plus a brake margin.
START_MARGIN_M = 2.0
MAX_RELAX_PASSES = 200
_EPS = 1e-3


def _vertical_threshold(first, second):
    return ((first['height_m'] + second['height_m']) / 2.0
            + first['vertical_margin_m'] + second['vertical_margin_m'])


def spread_overlapping_starts(scenario, nav=None, margin_m=START_MARGIN_M):
    """Relax overlapping ground start poses apart, in place.

    ``scenario`` is the runtime v2 dict, so positions stay in scenario units
    (``cell_size_m``) while envelopes are metric.  Returns one record per
    moved body for the run audit.  Air bodies are untouched: quadrotor
    layers and the 300 m fixed-wing line are deliberate, and fixed-wing
    route start points belong to the strike-planning branch.
    """
    platforms = scenario.get('platforms') or []
    if len(platforms) < 2:
        return []
    from fleet import kind_of
    from motion_contract import envelope
    cell = float((scenario.get('_meta') or {}).get('cell_size_m') or 1.0)
    items = []
    for item in platforms:
        try:
            kind = kind_of(item.get('robot_no'))
        except (KeyError, ValueError):
            continue
        pos = item.get('pos')
        if not isinstance(pos, (list, tuple)) or len(pos) < 2:
            continue
        z = float(item.get('_start_z') or 0.0)
        if z > 0.0 or kind in ('PLANE', 'QUAV'):
            continue
        shape = envelope(kind)
        items.append(dict(
            item=item, kind=kind,
            pos=[float(pos[0]), float(pos[1])],
            z=z,
            radius=float(shape['footprint_radius_m']),
            shape=shape))
    if len(items) < 2:
        return []

    positions = [list(item['pos']) for item in items]

    def free(point):
        return nav is None or nav.free(point)

    def required(first, second):
        a, b = items[first], items[second]
        if abs(a['z'] - b['z']) > _vertical_threshold(a['shape'],
                                                      b['shape']):
            return None
        return (a['radius'] + b['radius'] + margin_m) * cell

    # Bodies that did not begin inside any envelope stay as anchors: a car
    # parked ten metres from the column should not be dragged along when a
    # tank row relaxes outward.  The movable set is the union of every
    # initially intrusive pair.
    movable = set()
    for first in range(len(items)):
        for second in range(first + 1, len(items)):
            need = required(first, second)
            if need is None:
                continue
            if math.dist(positions[first], positions[second]) < need - _EPS:
                movable.add(first)
                movable.add(second)

    for _pass in range(MAX_RELAX_PASSES):
        changed = 0
        for first in range(len(items)):
            for second in range(first + 1, len(items)):
                need = required(first, second)
                if need is None:
                    continue
                first_moves = first in movable
                second_moves = second in movable
                if not (first_moves or second_moves):
                    continue
                dx = positions[second][0] - positions[first][0]
                dy = positions[second][1] - positions[first][1]
                gap = math.hypot(dx, dy)
                if gap >= need - _EPS:
                    continue
                if gap < 1e-9:
                    angle = 2 * math.pi * ((first * 7 + second * 13) % 17) / 17
                    ux, uy = math.cos(angle), math.sin(angle)
                else:
                    ux, uy = dx / gap, dy / gap
                deficit = need - gap + _EPS
                if first_moves and second_moves:
                    first_push = second_push = deficit / 2.0
                elif first_moves:
                    first_push, second_push = deficit, 0.0
                else:
                    first_push, second_push = 0.0, deficit
                candidates = (
                    (first, positions[first][0] - ux * first_push,
                     positions[first][1] - uy * first_push),
                    (second, positions[second][0] + ux * second_push,
                     positions[second][1] + uy * second_push),
                )
                for index, x, y in candidates:
                    if index not in movable:
                        continue
                    point = [x, y]
                    if not free(point):
                        continue
                    positions[index] = point
                    changed += 1
        if not changed:
            break

    moved = []
    for index, item in enumerate(items):
        old = item['pos']
        new = positions[index]
        if math.dist(old, new) < 1e-6:
            continue
        entry = item['item']
        entry['pos'] = [round(new[0], 6), round(new[1], 6)]
        home = entry.get('_return_home')
        if (isinstance(home, (list, tuple)) and len(home) >= 2
                and math.dist((float(home[0]), float(home[1])), old) < 0.05):
            entry['_return_home'] = [entry['pos'][0], entry['pos'][1]]
        moved.append(dict(
            pid='rover_%02d' % int(entry['robot_no']),
            kind=item['kind'],
            old=[round(old[0], 3), round(old[1], 3)],
            new=list(entry['pos'])))
    return moved
