"""Ground corridor occupancy windows shared by the planner and diagnosis.

The runtime already brakes bodies that would overlap.  That is a last line of
defence, not a plan: two opposing ground columns can be booked into the same
street at the same second and only discover it when both stop nose to nose.
This module keeps a coarse, time-stamped reservation of the cells a route
traverses so the scheduler can offset a departure instead of manufacturing a
runtime deadlock.

Only ground routes are reserved.  Air platforms keep their altitude-separated
cruise lanes and the fixed-wing return logic.
"""
import math

CELL_M = 16.0
SAME_FLOW_DOT = 0.7


def corridor_cells(path, cell_m=CELL_M):
    """Return ``cell -> (ux, uy, s_enter, s_exit)`` for a metric polyline.

    The entry/exit arc positions let a reservation narrow its time window to
    the part of the journey that actually occupies the cell; treating the
    whole trip as present in every cell would serialise long convoys.
    """
    cell_m = max(float(cell_m), 1e-6)
    pieces = []
    total = 0.0
    for start, end in zip(path, path[1:]):
        dx, dy = end[0] - start[0], end[1] - start[1]
        length = math.hypot(dx, dy)
        if length <= 1e-9:
            continue
        pieces.append((start[0], start[1], dx, dy, length, total))
        total += length
    if not pieces:
        return {}
    cells = {}
    for x, y, dx, dy, length, base in pieces:
        ux, uy = dx / length, dy / length
        steps = max(1, int(math.ceil(length / (cell_m * 0.5))))
        for index in range(steps):
            u0, u1 = index / steps, (index + 1) / steps
            mx = x + dx * (u0 + u1) / 2.0
            my = y + dy * (u0 + u1) / 2.0
            cell = (int(math.floor(mx / cell_m)), int(math.floor(my / cell_m)))
            s0, s1 = base + length * u0, base + length * u1
            if cell not in cells:
                cells[cell] = (ux, uy, s0, s1)
            else:
                cux, cuy, cs0, cs1 = cells[cell]
                cells[cell] = (cux, cuy, min(cs0, s0), max(cs1, s1))
    return cells


class CorridorReservations(object):
    """Cell-indexed ground occupancy windows with same-flow exemptions."""

    def __init__(self, cell_m=CELL_M):
        self.cell_m = float(cell_m)
        self.windows = {}

    def _cells(self, path):
        key = (self.cell_m, tuple(map(tuple, path)))
        previous = getattr(self, '_last_cells', None)
        if previous is None or previous[0] != key:
            self._last_cells = (key, corridor_cells(key[1], self.cell_m))
        return self._last_cells[1]

    def clear(self):
        self.windows = {}

    def reserve(self, path, departure_s, duration_s, unit_id,
                subtask_id=""):
        departure_s = float(departure_s)
        duration_s = max(0.0, float(duration_s))
        cells = self._cells(path)
        if not cells:
            return
        total = max(s_exit for _ux, _uy, _s0, s_exit in cells.values())
        if total <= 1e-9:
            return
        for cell, (ux, uy, s0, s1) in cells.items():
            t0 = departure_s + duration_s * (s0 / total)
            t1 = departure_s + duration_s * (s1 / total)
            self.windows.setdefault(cell, []).append(
                (t0, t1, str(unit_id), str(subtask_id), ux, uy))

    def conflicts(self, path, departure_s, duration_s, unit_id):
        """Return ``(cell, other_unit, end_s)`` for real occupancy clashes."""
        departure_s = float(departure_s)
        duration_s = max(0.0, float(duration_s))
        cells = self._cells(path)
        if not cells:
            return []
        total = max(s_exit for _ux, _uy, _s0, s_exit in cells.values())
        if total <= 1e-9:
            return []
        result = []
        for cell, (ux, uy, s0, s1) in cells.items():
            own0 = departure_s + duration_s * (s0 / total)
            own1 = departure_s + duration_s * (s1 / total)
            for (t0, t1, other, subtask, oux, ouy) in self.windows.get(cell, ()):
                if other == str(unit_id):
                    continue
                if t1 <= own0 + 1e-9 or t0 >= own1 - 1e-9:
                    continue
                # A column already following the same bearing is a convoy,
                # not an encounter: the forward brake handles its spacing.
                if ux * oux + uy * ouy > SAME_FLOW_DOT:
                    continue
                result.append((cell, other, t1, subtask))
        return result

    def next_free_start(self, path, departure_s, duration_s, unit_id,
                        max_rounds=8):
        """Earliest departure after every opposing/crossing reservation ends."""
        start = float(departure_s)
        for _ in range(max(1, int(max_rounds))):
            clashes = self.conflicts(path, start, duration_s, unit_id)
            if not clashes:
                return start
            candidate = max(end for _cell, _other, end, _sub in clashes)
            if candidate <= start + 1e-9:
                return start
            start = candidate
        return start


def overlap_windows(assignments, cell_m=CELL_M):
    """Diagnostic view: times two different units occupy a shared cell.

    Deliberately not wired into ``validate_plan``: the planner defers the
    later departure instead of emitting an unresolved conflict, so a plan
    that still overlaps here means a path bypassed the reservation step.
    """
    reservations = CorridorReservations(cell_m)
    result = []
    for assignment in assignments:
        path = list(getattr(assignment, "path", ()) or ())
        if len(path) < 2:
            continue
        departure = max(0.0, assignment.start_s - assignment.travel_s)
        for cell, other, end_s, subtask in reservations.conflicts(
                path, departure, assignment.travel_s, assignment.unit_id):
            result.append(dict(
                cell=cell, unit_id=assignment.unit_id, other_unit=other,
                subtask_id=assignment.subtask_id, other_subtask_id=subtask,
                t0=round(end_s - assignment.travel_s, 3)))
        reservations.reserve(path, departure, assignment.travel_s,
                             assignment.unit_id, assignment.subtask_id)
    return result
