"""Indexed line visibility through extruded scene polygons in metres."""
import math
from collections import defaultdict

from interop.geometry import point_in_polygon


def number(value, label):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise ValueError(label + '须为有限数值')
    return float(value)


def ring(raw):
    if not isinstance(raw, (list, tuple)) or len(raw) < 3:
        raise ValueError('遮挡轮廓至少需要三个顶点')
    result = []
    for p in raw:
        if not isinstance(p, (list, tuple)) or len(p) != 2:
            raise ValueError('遮挡顶点须为二维坐标')
        result.append((number(p[0], '坐标'), number(p[1], '坐标')))
    if result[0] == result[-1]:
        result.pop()
    area = sum(a[0]*b[1]-a[1]*b[0] for a, b in zip(result, result[1:]+result[:1]))
    if len(result) < 3 or abs(area) < 1e-10:
        raise ValueError('遮挡多边形面积须大于零')
    return result


class Volume:
    def __init__(self, raw):
        self.raw = raw
        if 'polygon' in raw:
            self.polygon = ring(raw['polygon'])
        else:
            bounds = raw.get('bounds')
            if not isinstance(bounds, (list, tuple)) or len(bounds) != 4:
                raise ValueError('遮挡体须提供多边形或矩形范围')
            x0, y0, x1, y1 = [number(v, '范围') for v in bounds]
            if x0 >= x1 or y0 >= y1:
                raise ValueError('遮挡矩形顺序无效')
            self.polygon = [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]
        self.holes = [ring(h) for h in raw.get('holes', [])]
        self.bounds = (min(p[0] for p in self.polygon), min(p[1] for p in self.polygon),
                       max(p[0] for p in self.polygon), max(p[1] for p in self.polygon))
        self.base = number(raw.get('base_z', 0), '遮挡底高')
        height = raw.get('height_m')
        self.height = None if height is None else number(height, '遮挡高度')
        if self.height is not None and self.height < 0:
            raise ValueError('遮挡高度须为非负数')
        self.top = math.inf if height is None else self.base + self.height
        self.owner = raw.get('owner_id', raw.get('id'))

    @staticmethod
    def _boundary(p, polygon):
        x, y = p
        for a, b in zip(polygon, polygon[1:]+polygon[:1]):
            cross = (b[0]-a[0])*(y-a[1])-(b[1]-a[1])*(x-a[0])
            if (abs(cross) <= 1e-8 and min(a[0], b[0])-1e-9 <= x <= max(a[0], b[0])+1e-9
                    and min(a[1], b[1])-1e-9 <= y <= max(a[1], b[1])+1e-9):
                return True
        return False

    def filled(self, point):
        return point_in_polygon(point, self.polygon) and not any(
            point_in_polygon(point, h) and not self._boundary(point, h) for h in self.holes)

    def first_hit(self, start, end):
        lo, hi = 0., 1.
        for axis, lower, upper in ((0, self.bounds[0], self.bounds[2]),
                                   (1, self.bounds[1], self.bounds[3]), (2, self.base, self.top)):
            delta = end[axis] - start[axis]
            if abs(delta) < 1e-12:
                if not lower-1e-9 <= start[axis] <= upper+1e-9:
                    return None
            else:
                a, b = (lower-start[axis])/delta, (upper-start[axis])/delta
                lo, hi = max(lo, min(a, b)), min(hi, max(a, b))
                if lo > hi + 1e-12:
                    return None
        dx, dy = end[0]-start[0], end[1]-start[1]
        cuts = [lo, hi]
        length2 = dx*dx+dy*dy
        for polygon in [self.polygon]+self.holes:
            for a, b in zip(polygon, polygon[1:]+polygon[:1]):
                sx, sy, qx, qy = b[0]-a[0], b[1]-a[1], a[0]-start[0], a[1]-start[1]
                denominator = dx*sy-dy*sx
                if abs(denominator) < 1e-12:
                    if length2 > 1e-20 and abs(qx*dy-qy*dx) < 1e-8:
                        for p in (a, b):
                            t = ((p[0]-start[0])*dx+(p[1]-start[1])*dy)/length2
                            if lo <= t <= hi:
                                cuts.append(t)
                else:
                    t, u = (qx*sy-qy*sx)/denominator, (qx*dy-qy*dx)/denominator
                    if lo-1e-12 <= t <= hi+1e-12 and -1e-12 <= u <= 1+1e-12:
                        cuts.append(max(lo, min(hi, t)))
        cuts = sorted(set(cuts))
        for i, t in enumerate(cuts):
            if self.filled((start[0]+dx*t, start[1]+dy*t)):
                return t
            if i+1 < len(cuts):
                middle = (t+cuts[i+1])/2
                if self.filled((start[0]+dx*middle, start[1]+dy*middle)):
                    return t
        return None


class VisibilityIndex:
    def __init__(self, obstacles, cell_m=64):
        self.cell_m = cell_m
        self.volumes = [Volume(dict(o, id=o.get('id') or 'OBSTACLE-'+str(i))) for i, o in enumerate(obstacles)]
        self.cells = defaultdict(list)
        self.large = []
        for i, volume in enumerate(self.volumes):
            a, b, c, d = self._cells(volume.bounds)
            if (c-a+1)*(d-b+1) > 4096:
                self.large.append(i)
            else:
                for x in range(a, c+1):
                    for y in range(b, d+1):
                        self.cells[x, y].append(i)

    def _cells(self, bounds):
        return tuple(math.floor(v/self.cell_m) for v in bounds)

    def candidates(self, bounds):
        a, b, c, d = self._cells(bounds)
        if (c-a+1)*(d-b+1) > 10000:
            ids = range(len(self.volumes))
        else:
            ids = set(self.large)
            for x in range(a, c+1):
                for y in range(b, d+1):
                    ids.update(self.cells.get((x, y), ()))
        x0, y0, x1, y1 = bounds
        return (self.volumes[i] for i in sorted(ids)
                if self.volumes[i].bounds[0] <= x1 and self.volumes[i].bounds[2] >= x0
                and self.volumes[i].bounds[1] <= y1 and self.volumes[i].bounds[3] >= y0)

    def blocker(self, start, end, ignore=()):
        ignore = {value for value in ignore if value is not None}
        bounds = (min(start[0], end[0]), min(start[1], end[1]), max(start[0], end[0]), max(start[1], end[1]))
        first = None
        for volume in self.candidates(bounds):
            if not volume.raw.get('blocks_visibility', True) or volume.owner in ignore or volume.raw.get('id') in ignore:
                continue
            t = volume.first_hit(start, end)
            if t is not None and (first is None or t < first[0]):
                first = (t, volume)
        if first is None:
            return None
        t, v = first
        return dict(id=v.raw.get('id'), owner_id=v.owner, fraction=t,
                    point=[a+(b-a)*t for a, b in zip(start, end)], height_m=v.height,
                    height_method=v.raw.get('height_method', 'unspecified'), source=v.raw.get('source', 'scenario'))


def map_obstacles(scenario, spec):
    """Use the same frozen physical geometry as the planner and map display."""
    if spec.get('use_map_geometry', True) is False:
        return [], dict(enabled=False)
    bundle = (scenario.get('_meta') or {}).get('interop') or {}
    formation = bundle.get('formation') or {}
    meta = formation.get('meta') or {}
    if not meta.get('map_id') and not meta.get('map_geometry_snapshot'):
        return [], dict(enabled=False)
    from interop.urban_maps import scene_geometry
    geometry = scene_geometry(meta)
    obstacles = []
    for key in ('buildings', 'roadside_obstacles'):
        for raw in geometry.get(key, []):
            if raw.get('blocks_visibility') is False:
                continue
            height = raw.get('height_m')
            # Water and surface-only road restrictions have no opaque body.
            if key != 'buildings' and (height is None or height <= 0) and not raw.get('blocks_visibility'):
                continue
            obstacles.append(dict(id=raw['id'], owner_id=raw.get('building_id', raw['id']),
                polygon=raw['polygon'], holes=raw.get('holes', []), base_z=raw.get('base_z', 0),
                height_m=height, height_method=raw.get('height_method', 'unspecified'), source='map:'+str(meta.get('map_id'))))
    # Physical custom walls can opt in without turning all no_go zones opaque.
    for zone in formation.get('constraints', []):
        if zone.get('blocks_visibility') is True and not str(zone.get('source', '')).startswith('urban_map:'):
            polygon = (zone.get('area') or {}).get('polygon')
            if polygon:
                obstacles.append(dict(id=zone['constraint_id'], polygon=polygon, height_m=zone.get('height_m'),
                                      base_z=zone.get('base_z', 0), source='constraint'))
    return obstacles, dict(enabled=True, map_id=meta.get('map_id'), sha256=meta.get('map_geometry_sha256', meta.get('map_sha256')),
                           volumes=len(obstacles), unknown_heights=sum(o['height_m'] is None for o in obstacles),
                           estimated_heights=sum('estimate' in o['height_method'] for o in obstacles if 'height_method' in o))
