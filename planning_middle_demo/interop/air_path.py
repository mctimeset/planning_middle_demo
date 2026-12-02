"""Tangent circular fillets with an explicit, non-shrinkable turn radius."""
import math


def round_air_path(points, radius, segment_free):
    points = [tuple(map(float, point)) for i, point in enumerate(points)
              if i == 0 or math.dist(point, points[i - 1]) > 1e-6]
    if len(points) < 3:
        return points
    corners = []
    for a, b, c in zip(points, points[1:], points[2:]):
        incoming, outgoing = math.dist(a, b), math.dist(b, c)
        u = ((b[0]-a[0])/incoming, (b[1]-a[1])/incoming)
        v = ((c[0]-b[0])/outgoing, (c[1]-b[1])/outgoing)
        angle = math.acos(max(-1.0, min(1.0, u[0]*v[0]+u[1]*v[1])))
        if angle < 1e-5:
            corners.append((0.0, [b]))
            continue
        if angle > math.pi - 1e-5:
            raise ValueError('air_turn_infeasible: reversal')
        tangent = radius * math.tan(angle / 2)
        if tangent > min(incoming, outgoing) + 1e-6:
            raise ValueError('air_turn_infeasible: insufficient tangent length')
        sign = 1 if u[0]*v[1]-u[1]*v[0] > 0 else -1
        enter = (b[0]-u[0]*tangent, b[1]-u[1]*tangent)
        center = (enter[0]-sign*u[1]*radius, enter[1]+sign*u[0]*radius)
        start_angle = math.atan2(enter[1]-center[1], enter[0]-center[0])
        steps = max(2, math.ceil(radius*angle))
        arc = [(center[0]+radius*math.cos(start_angle+sign*angle*i/steps),
                center[1]+radius*math.sin(start_angle+sign*angle*i/steps))
               for i in range(steps+1)]
        corners.append((tangent, arc))
    for i in range(len(corners)-1):
        if corners[i][0]+corners[i+1][0] > math.dist(points[i+1], points[i+2])+1e-6:
            raise ValueError('air_turn_infeasible: overlapping turns')
    result = [points[0]]
    for _, arc in corners:
        result.extend(arc)
    result.append(points[-1])
    if not all(segment_free(a, b) for a, b in zip(result, result[1:])):
        raise ValueError('air_turn_infeasible: turn intersects obstacle')
    return result
