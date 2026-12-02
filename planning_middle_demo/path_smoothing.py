# -*- coding: utf-8 -*-
"""折线路径的圆角平滑（规划与回放共用）。

A* 只保证"折线可通行"，不保证"车辆转得过来"。直接沿折线走，车辆会在
拐点急停/原地大角度转向。这里在拐点用二次 Bézier 圆角替换尖角：

* 入口/出口速度方向与原折线一致，因此圆角两端切向连续；
* 圆角半径受相邻线段长度限制，不会吃掉整段路；
* 每个采样点、每个圆角小段都要通过调用方给的 free 回调；不通过就逐步
  缩小半径，仍不行则保留原拐点（交给运动层低速转向）。

调用方传 ``free_point`` / ``free_segment`` 即可，不绑定具体地图实现。
"""
import math


def _dist(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


def _unit(a, b):
    dx, dy = b[0] - a[0], b[1] - a[1]
    length = math.hypot(dx, dy)
    if length < 1e-12:
        return (0.0, 0.0)
    return (dx / length, dy / length)


def _wrap(angle):
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


def _dedupe(points):
    result = []
    for point in points:
        p = (float(point[0]), float(point[1]))
        if not result or _dist(result[-1], p) > 1e-9:
            result.append(p)
    return result


def _bezier(a, control, b, steps):
    points = []
    for i in range(steps + 1):
        t = i / float(steps)
        u = 1.0 - t
        points.append((u * u * a[0] + 2.0 * u * t * control[0] + t * t * b[0],
                       u * u * a[1] + 2.0 * u * t * control[1] + t * t * b[1]))
    return points


def _curve_free(curve, free_point, free_segment):
    if free_point is not None:
        for point in curve:
            if not free_point(point):
                return False
    if free_segment is not None:
        for a, b in zip(curve, curve[1:]):
            if not free_segment(a, b):
                return False
    return True


def smooth_corners(points, radius, free_point=None, free_segment=None,
                   samples=8, min_radius=0.20, angle_tol=0.035):
    """把折线拐角替换成圆弧（二次 Bézier），返回新的折线。

    ``radius`` 是期望圆角半径（米）；实际半径还会被相邻线段长度压缩。
    ``min_radius`` 以下不再尝试，保留尖角，让运动层明确减速/转向。
    """
    pts = _dedupe(points)
    if len(pts) < 3 or radius is None or float(radius) <= 0:
        return pts
    radius = float(radius)
    result = [pts[0]]
    for index in range(1, len(pts) - 1):
        a, p, b = pts[index - 1], pts[index], pts[index + 1]
        len_in, len_out = _dist(a, p), _dist(p, b)
        if len_in < 1e-9 or len_out < 1e-9:
            continue
        turn = abs(_wrap(math.atan2(b[1] - p[1], b[0] - p[0])
                         - math.atan2(p[1] - a[1], p[0] - a[0])))
        if turn <= angle_tol:
            # 共线或几乎共线：保留原折点，避免把噪声放大成小圆角。
            result.append(p)
            continue
        trim = min(radius, 0.40 * len_in, 0.40 * len_out)
        rounded = None
        while trim >= min_radius:
            in_dir = _unit(a, p)
            out_dir = _unit(p, b)
            entry = (p[0] - in_dir[0] * trim, p[1] - in_dir[1] * trim)
            exit_ = (p[0] + out_dir[0] * trim, p[1] + out_dir[1] * trim)
            curve = _bezier(entry, p, exit_, samples)
            if (_curve_free(curve, free_point, free_segment)
                    and (free_segment is None
                         or free_segment(result[-1], curve[0]))):
                rounded = curve
                break
            trim *= 0.62
        if rounded is None:
            result.append(p)
        else:
            result.extend(rounded)
    result.append(pts[-1])
    return _dedupe(result)


def round_ground_path(points, radius, minimum_radius, free_segment=None):
    """Bounded circular fillets, including short outward corner adjustments.

    No grid search. A rejected corner retains the original stop/pivot waypoint.
    Full-body segment checking is supplied by the existing profile router.
    """
    pts=_dedupe(points)
    if len(pts)<3:return pts
    free=free_segment or (lambda a,b:True)
    best,best_count=pts,0
    for shift in (0.0,.4,.8):
        # Shift vertices together before fitting. Adjacent arcs then share the
        # same connector tangent, including after an outward adjustment.
        adjusted=[pts[0]]
        for a,p,b in zip(pts,pts[1:],pts[2:]):
            u,v=_unit(a,p),_unit(p,b)
            adjusted.append((p[0]+shift*radius*(u[0]-v[0]),p[1]+shift*radius*(u[1]-v[1])))
        adjusted.append(pts[-1])
        out=[pts[0]];rounded_count=0;corners=0
        for i in range(1,len(adjusted)-1):
            a,p,b=adjusted[i-1:i+2];incoming,outgoing=_unit(a,p),_unit(p,b)
            angle=_wrap(math.atan2(outgoing[1],outgoing[0])-math.atan2(incoming[1],incoming[0]))
            if abs(angle)<.035 or abs(angle)>.8*math.pi:
                out.append(p);continue
            corners+=1;accepted=None;tangent=math.tan(abs(angle)/2)
            possible=.42*min(_dist(a,p),_dist(p,b))/max(tangent,1e-9)
            for wanted in (radius,.65*radius,max(1.2*minimum_radius,.4*radius)):
                r=min(wanted,possible)
                if r<1.15*minimum_radius or r<.1:continue
                trim=r*tangent;sign=1 if angle>0 else -1
                entry=(p[0]-incoming[0]*trim,p[1]-incoming[1]*trim)
                exit_=(p[0]+outgoing[0]*trim,p[1]+outgoing[1]*trim)
                center=(entry[0]-sign*incoming[1]*r,entry[1]+sign*incoming[0]*r)
                start=math.atan2(entry[1]-center[1],entry[0]-center[0])
                count=max(6,math.ceil(abs(angle)/.12))
                arc=[(center[0]+r*math.cos(start+angle*k/count),center[1]+r*math.sin(start+angle*k/count))
                     for k in range(count+1)]
                arc[0],arc[-1]=entry,exit_
                route=[out[-1]]+arc+[b]
                if all(free(x,y) for x,y in zip(route,route[1:])):accepted=arc;break
            if accepted:rounded_count+=1
            out.extend(accepted or [p])
        out.append(pts[-1]);out=_dedupe(out)
        # Localize the existing C2 fit around joins rather than letting a tiny
        # derivative at one arc bend an entire long straight connector.
        localized=[out[0]]
        for a,b in zip(out,out[1:]):
            d=_dist(a,b)
            if d>60:
                for u in (15/d,1-15/d):localized.append((a[0]+(b[0]-a[0])*u,a[1]+(b[1]-a[1])*u))
            localized.append(b)
        if rounded_count>best_count and all(free(a,b) for a,b in zip(localized,localized[1:])):
            # The runtime follows a C2 curve through these arc samples. Certify
            # that very curve here, not just its polygonal control chords.
            from continuous_motion import _samples
            fitted=_samples(localized,list(range(len(localized))))
            if any(minimum_radius and abs(s[2])>1/minimum_radius+1e-8 for s in fitted):continue
            if not all(free(a[0],b[0]) for a,b in zip(fitted,fitted[1:])):continue
            best,best_count=localized,rounded_count
            if rounded_count==corners:return best
    return best


def sharp_corners(points, threshold_deg=45.0):
    """返回折线中转角超过阈值的内部拐点（测试/诊断用）。"""
    pts = _dedupe(points)
    result = []
    for index in range(1, len(pts) - 1):
        a, p, b = pts[index - 1], pts[index], pts[index + 1]
        turn = abs(_wrap(math.atan2(b[1] - p[1], b[0] - p[0])
                         - math.atan2(p[1] - a[1], p[0] - a[0])))
        if math.degrees(turn) > threshold_deg:
            result.append((index, math.degrees(turn), p))
    return result
