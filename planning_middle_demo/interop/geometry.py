# -*- coding: utf-8 -*-
"""平面几何工具：点在多边形内、质心、包围盒、路径长度、穿障碍检查。

坐标单位由调用方保证一致（本包统一为场景单位，默认米）。
"""

import math
from typing import Iterable, List, Sequence, Tuple

Point = Tuple[float, float]


def dist(a: Sequence[float], b: Sequence[float]) -> float:
    return math.hypot(float(a[0]) - float(b[0]), float(a[1]) - float(b[1]))


def polygon_centroid(polygon: Sequence[Sequence[float]]) -> Point:
    pts = [(float(p[0]), float(p[1])) for p in polygon]
    if len(pts) > 1 and pts[0] == pts[-1]:
        pts = pts[:-1]
    if not pts:
        raise ValueError("空多边形没有质心")
    return (sum(p[0] for p in pts) / len(pts),
            sum(p[1] for p in pts) / len(pts))


def bbox(polygon: Sequence[Sequence[float]]) -> Tuple[float, float, float, float]:
    xs = [float(p[0]) for p in polygon]
    ys = [float(p[1]) for p in polygon]
    return min(xs), min(ys), max(xs), max(ys)


def point_in_polygon(point: Sequence[float], polygon: Sequence[Sequence[float]]) -> bool:
    """射线法；落在边界上按“在内部”处理（保守，避免边界任务被当成安全）。"""
    x, y = float(point[0]), float(point[1])
    pts = [(float(p[0]), float(p[1])) for p in polygon]
    if len(pts) > 1 and pts[0] == pts[-1]:
        pts = pts[:-1]
    n = len(pts)
    if n < 3:
        return False

    for i in range(n):
        x1, y1 = pts[i]
        x2, y2 = pts[(i + 1) % n]
        cross = (x2 - x1) * (y - y1) - (y2 - y1) * (x - x1)
        if abs(cross) < 1e-9 and min(x1, x2) - 1e-9 <= x <= max(x1, x2) + 1e-9 \
                and min(y1, y2) - 1e-9 <= y <= max(y1, y2) + 1e-9:
            return True

    inside = False
    j = n - 1
    for i in range(n):
        xi, yi = pts[i]
        xj, yj = pts[j]
        if (yi > y) != (yj > y):
            x_cross = (xj - xi) * (y - yi) / (yj - yi + 1e-30) + xi
            if x < x_cross:
                inside = not inside
        j = i
    return inside


def segment_polygon_overlap_length(
        a: Sequence[float], b: Sequence[float],
        polygon: Sequence[Sequence[float]]) -> float:
    """Return the exact length of segment ``a-b`` inside a polygon.

    A fixed-distance midpoint sampler can miss a short corner crossing when
    every sample happens to fall just outside the polygon. Planning exposure
    and route avoidance must use geometric overlap instead, otherwise a path
    can be priced at zero exposure while the player visibly crosses a corner.
    """
    start = (float(a[0]), float(a[1]))
    end = (float(b[0]), float(b[1]))
    dx, dy = end[0] - start[0], end[1] - start[1]
    length = math.hypot(dx, dy)
    pts = [(float(p[0]), float(p[1])) for p in polygon]
    if len(pts) > 1 and pts[0] == pts[-1]:
        pts = pts[:-1]
    if length <= 1e-12 or len(pts) < 3:
        return 0.0

    cuts = [0.0, 1.0]
    for c, d in zip(pts, pts[1:] + pts[:1]):
        sx, sy = d[0] - c[0], d[1] - c[1]
        qx, qy = c[0] - start[0], c[1] - start[1]
        denominator = dx * sy - dy * sx
        if abs(denominator) <= 1e-12:
            # Collinear or parallel edges: add projections of both endpoints
            # so the interval midpoint test can see any overlap.
            denom = dx * dx + dy * dy
            for point in (c, d):
                t = ((point[0] - start[0]) * dx +
                     (point[1] - start[1]) * dy) / denom
                if -1e-12 <= t <= 1.0 + 1e-12:
                    cuts.append(max(0.0, min(1.0, t)))
            continue
        t = (qx * sy - qy * sx) / denominator
        u = (qx * dy - qy * dx) / denominator
        if -1e-12 <= t <= 1.0 + 1e-12 and -1e-12 <= u <= 1.0 + 1e-12:
            cuts.append(max(0.0, min(1.0, t)))

    cuts = sorted(set(round(value, 14) for value in cuts))
    overlap = 0.0
    for left, right in zip(cuts, cuts[1:]):
        if right - left <= 1e-12:
            continue
        middle = (left + right) / 2.0
        point = (start[0] + dx * middle, start[1] + dy * middle)
        if point_in_polygon(point, pts):
            overlap += (right - left) * length
    return overlap


def segment_intersects_polygon(
        a: Sequence[float], b: Sequence[float],
        polygon: Sequence[Sequence[float]]) -> bool:
    """Whether a segment has any positive-length overlap with a polygon."""
    return segment_polygon_overlap_length(a, b, polygon) > 1e-9


def segment_polygon_distance(
        a: Sequence[float], b: Sequence[float],
        polygon: Sequence[Sequence[float]]) -> float:
    """Return the minimum distance between a segment and polygon boundary.

    A segment that overlaps the polygon, including a tangent touching its
    boundary, has distance zero.  Planning can use a positive threshold to
    reserve a safety corridor around soft threat polygons.
    """
    start = (float(a[0]), float(a[1]))
    end = (float(b[0]), float(b[1]))
    pts = [(float(p[0]), float(p[1])) for p in polygon]
    if len(pts) > 1 and pts[0] == pts[-1]:
        pts = pts[:-1]
    if len(pts) < 3:
        return float("inf")
    if segment_intersects_polygon(start, end, pts):
        return 0.0
    if point_in_polygon(start, pts) or point_in_polygon(end, pts):
        return 0.0
    distances = []
    for left, right in zip(pts, pts[1:] + pts[:1]):
        distances.append(point_segment_distance(start, left, right))
        distances.append(point_segment_distance(end, left, right))
        distances.append(point_segment_distance(left, start, end))
        distances.append(point_segment_distance(right, start, end))
    return min(distances)


def path_length(path: Sequence[Sequence[float]]) -> float:
    return sum(dist(path[i], path[i + 1]) for i in range(len(path) - 1))


def point_segment_distance(p: Sequence[float], a: Sequence[float],
                           b: Sequence[float]) -> float:
    px, py = float(p[0]), float(p[1])
    ax, ay = float(a[0]), float(a[1])
    bx, by = float(b[0]), float(b[1])
    dx, dy = bx - ax, by - ay
    if abs(dx) < 1e-12 and abs(dy) < 1e-12:
        return math.hypot(px - ax, py - ay)
    t = ((px - ax) * dx + (py - ay) * dy) / (dx * dx + dy * dy)
    t = max(0.0, min(1.0, t))
    return math.hypot(px - (ax + t * dx), py - (ay + t * dy))


def polygon_distance(p: Sequence[float], polygon: Sequence[Sequence[float]]) -> float:
    if point_in_polygon(p, polygon):
        return 0.0
    pts = [(float(q[0]), float(q[1])) for q in polygon]
    return min(point_segment_distance(p, pts[i], pts[(i + 1) % len(pts)])
               for i in range(len(pts)))


def path_enters_polygon(path: Sequence[Sequence[float]],
                        polygon: Sequence[Sequence[float]],
                        sample_m: float = 1.0) -> bool:
    """Return whether a polyline has a positive-length overlap with a polygon.

    Segment bounds and an exact segment-polygon overlap test keep validation
    cheap on kilometre-scale A* paths. The former metre sampler repeatedly
    rebuilt the polygon for every sample and became the planning bottleneck.
    """
    if not path or len(polygon) < 3:
        return False
    px = [float(point[0]) for point in polygon]
    py = [float(point[1]) for point in polygon]
    polygon_box = (min(px), min(py), max(px), max(py))
    if len(path) == 1:
        return point_in_polygon(path[0], polygon)
    for i in range(len(path) - 1):
        a, b = path[i], path[i + 1]
        segment_box = (
            min(float(a[0]), float(b[0])), min(float(a[1]), float(b[1])),
            max(float(a[0]), float(b[0])), max(float(a[1]), float(b[1])),
        )
        if (segment_box[2] < polygon_box[0]
                or segment_box[0] > polygon_box[2]
                or segment_box[3] < polygon_box[1]
                or segment_box[1] > polygon_box[3]):
            continue
        if segment_intersects_polygon(a, b, polygon):
            return True
    return False


def unique_points(points: Iterable[Sequence[float]]) -> List[Point]:
    seen = set()
    out = []
    for p in points:
        key = (round(float(p[0]), 9), round(float(p[1]), 9))
        if key not in seen:
            seen.add(key)
            out.append((float(p[0]), float(p[1])))
    return out
