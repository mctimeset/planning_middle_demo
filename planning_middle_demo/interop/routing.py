# -*- coding: utf-8 -*-
"""风险感知栅格 A*（吸收自 M2，内部统一用米）。

地面平台（UGV/TANK）在栅格上绕开 no_go 多边形；空中平台只遵守对空
no_go，并可按巡航高度越过有高度上限的建筑。``applies_to=all`` 的威胁区
仍会触发风险绕行。
``risk_objective`` 打开时，威胁区格子的边代价加权，路径会主动绕开威胁；
否则走最短可通行路径并做视线捷径平滑。

与 M2 的差异：显式支持 8 邻域（对角线）与 octile 启发式，路径更短、
转向更少；栅格和几何统一按米计算，输出的 path 也是米。
"""

from interop.performance import timed
import heapq
import base64
import hashlib
import math
from collections import OrderedDict
from dataclasses import dataclass
from typing import Any, Dict, List, Optional, Sequence, Tuple

from .geometry import (
    point_in_polygon,
    point_segment_distance,
    segment_intersects_polygon,
    segment_polygon_distance,
)

Point = Tuple[float, float]

DEFAULT_CELL_M = 5.0
DEFAULT_MARGIN_M = 1.0
DEFAULT_PADDING_M = 20.0
DEFAULT_THREAT_CLEARANCE_M = 4.0
THREAT_CLEARANCE_PENALTY = 1000.0

# 同一场景滚动重规划会反复建同一张栅格；按几何/分辨率缓存，避免每轮
# 重新做“格子 × 多边形”的百万次距离计算。
_GRID_CACHE = {}
_BLOCKED_CACHE = OrderedDict()
_SEARCH_CACHE = OrderedDict()


def _remember_search(key,path):
    if key is not None:
        if len(_SEARCH_CACHE)>=1024:
            _SEARCH_CACHE.popitem(last=False)
        _SEARCH_CACHE[key]=tuple(tuple(point) for point in path)
    return path


class SparseThreatGrid(dict):
    def __missing__(self, key):
        return 0.0


class NoRouteError(ValueError):
    """起点与终点之间没有可行路径。"""


@dataclass
class Route:
    path: List[Point]
    length_m: float


def _dist(a: Point, b: Point) -> float:
    return math.hypot(a[0] - b[0], a[1] - b[1])


def _path_length(path: Sequence[Point]) -> float:
    return sum(_dist(path[i], path[i + 1]) for i in range(len(path) - 1))


def _mark_edge_row(blocked, base, first_column, last_column, height,
                   first, second, x0, cell_m, threshold):
    """Rasterize one convex distance-to-segment interval with exact edge tests."""
    if first_column > last_column:
        return
    if 0 not in blocked[base+first_column:base+last_column+1]:
        return

    def hit(column):
        return point_segment_distance(
            (x0+(column+0.5)*cell_m,height),first,second) < threshold

    if last_column-first_column < 8:
        for column in range(first_column,last_column+1):
            if not blocked[base+column] and hit(column):
                blocked[base+column]=1
        return
    # A horizontal slice of a segment's capsule is a single interval. Find
    # its nearest grid centre, then locate both boundaries with the same
    # distance predicate previously evaluated at every interior cell.
    dy=second[1]-first[1]
    t=max(0.0,min(1.0,(height-first[1])/dy)) if dy else 0.5
    nearest=first[0]+t*(second[0]-first[0])
    index=(nearest-x0)/cell_m-0.5
    candidates=(max(first_column,min(last_column,math.floor(index))),
                max(first_column,min(last_column,math.ceil(index))))
    pivot=next((column for column in candidates if hit(column)),None)
    if pivot is None:
        return
    lower,upper=first_column,pivot
    while lower<upper:
        middle=(lower+upper)//2
        if hit(middle):upper=middle
        else:lower=middle+1
    left=lower
    lower,upper=pivot,last_column
    while lower<upper:
        middle=(lower+upper+1)//2
        if hit(middle):lower=middle
        else:upper=middle-1
    blocked[base+left:base+lower+1]=b'\x01'*(lower-left+1)


class Router(object):
    def __init__(self, scenario, subtasks, cell_m: Optional[float] = None,
                 margin_m: Optional[float] = None, risk_weight: float = 0.0,
                 threat_clearance_m: Optional[float] = None,
                 profile_bound: bool = False,road_clearance_m=None):
        self.scale = float(scenario.cell_size_m)
        meta = getattr(scenario, "meta", {}) or {}
        self.cell_m = float(cell_m if cell_m is not None
                            else meta.get("grid_cell_m", DEFAULT_CELL_M))
        self.margin_m = float(margin_m if margin_m is not None
                              else meta.get("grid_margin_m", DEFAULT_MARGIN_M))
        self.road_margin_m=self.margin_m if road_clearance_m is None else float(road_clearance_m)
        if self.cell_m <= 0 or self.margin_m < 0:
            raise ValueError("栅格尺寸必须为正、膨胀余量不能为负")
        self.risk_weight = max(0.0, float(risk_weight))
        self.threat_clearance_m = max(
            0.0,
            float(DEFAULT_THREAT_CLEARANCE_M
                  if threat_clearance_m is None else threat_clearance_m))
        self.ground_polygons = []
        # 空中 no_go: (polygon, max_altitude_m)。None 表示没有可靠高度，
        # 或这是显式对空禁飞区，必须对所有高度强制执行。
        self.air_obstacles = []
        self.ground_threats = []
        self.air_threats = []

        for item in scenario.constraints:
            polygon = _polygon_of(item)
            if polygon is None:
                continue
            if item.get("type") == "threat":
                applies = str(item.get("applies_to", "ground"))
                if applies not in ("ground", "air", "all"):
                    raise ValueError(
                        "threat.applies_to 只能是 ground/air/all：%s" % applies)
                if applies in ("ground", "all"):
                    self.ground_threats.append(
                        ([(x * self.scale, y * self.scale) for x, y in polygon],
                         float(item.get("intensity", 1.0))))
                if applies in ("air", "all"):
                    self.air_threats.append(
                        ([(x * self.scale, y * self.scale) for x, y in polygon],
                         float(item.get("intensity", 1.0))))
            elif item.get("type") == "no_go":
                applies = str(item.get("applies_to", "ground"))
                if applies not in ("ground", "air", "all"):
                    raise ValueError(
                        "no_go.applies_to 只能是 ground/air/all：%s" % applies)
                scaled = [(x * self.scale, y * self.scale)
                          for x, y in polygon]
                if applies in ("ground", "all"):
                    self.ground_polygons.append(scaled)
                if applies in ("air", "all"):
                    # 对空禁飞区没有“飞得更高就通过”的语义；只有空地
                    # 均作用且带物高数据的 no_go 才允许巡航高度越过。
                    max_altitude = None
                    if applies == "all" and item.get("height_m") is not None:
                        max_altitude = float(item["height_m"])
                        if max_altitude < 0:
                            raise ValueError("no_go.height_m 不能为负")
                    self.air_obstacles.append((scaled, max_altitude))

        self._ground_boxes = [
            (polygon, min(p[0] for p in polygon), min(p[1] for p in polygon),
             max(p[0] for p in polygon), max(p[1] for p in polygon))
            for polygon in self.ground_polygons]
        xs, ys = [], []
        for platform in scenario.platforms:
            xs.append(platform.position[0] * self.scale)
            ys.append(platform.position[1] * self.scale)
        obstacles = self.ground_polygons + [
            polygon for polygon, _max_altitude in self.air_obstacles]
        for polygon in obstacles + [p for p, _ in
                                    self.ground_threats + self.air_threats]:
            xs.extend(p[0] for p in polygon)
            ys.extend(p[1] for p in polygon)
        for subtask in subtasks:
            for point in _target_points(subtask.target):
                xs.append(float(point[0]) * self.scale)
                ys.append(float(point[1]) * self.scale)

        fixed_bounds = meta.get("grid_bounds_m")
        if fixed_bounds is None:
            map_bounds = meta.get('map_scene_bounds')
            if isinstance(map_bounds, (list, tuple)) and len(map_bounds) == 4:
                # The displayed map can be smaller than the operating scene.
                # Imported benchmarks legitimately place the fleet and some
                # targets outside its visible rectangle.  Use the map as the
                # authoritative obstacle domain, but retain every actual
                # endpoint in the route grid so valid missions do not become
                # "outside bounds" merely because they are off the canvas.
                fixed_bounds = [
                    min(float(map_bounds[0]) - DEFAULT_PADDING_M,
                        (min(xs) if xs else float(map_bounds[0]))
                        - DEFAULT_PADDING_M),
                    min(float(map_bounds[1]) - DEFAULT_PADDING_M,
                        (min(ys) if ys else float(map_bounds[1]))
                        - DEFAULT_PADDING_M),
                    max(float(map_bounds[2]) + DEFAULT_PADDING_M,
                        (max(xs) if xs else float(map_bounds[2]))
                        + DEFAULT_PADDING_M),
                    max(float(map_bounds[3]) + DEFAULT_PADDING_M,
                        (max(ys) if ys else float(map_bounds[3]))
                        + DEFAULT_PADDING_M),
                ]
        if (isinstance(fixed_bounds, (list, tuple))
                and len(fixed_bounds) == 4
                and float(fixed_bounds[2]) > float(fixed_bounds[0])
                and float(fixed_bounds[3]) > float(fixed_bounds[1])):
            self.x0, self.y0, self.x1, self.y1 = map(
                float, fixed_bounds
            )
        else:
            pad = DEFAULT_PADDING_M
            self.x0 = (min(xs) if xs else 0.0) - pad
            self.x1 = (max(xs) if xs else 0.0) + pad
            self.y0 = (min(ys) if ys else 0.0) - pad
            self.y1 = (max(ys) if ys else 0.0) + pad
        self.nx = int(math.ceil((self.x1 - self.x0) / self.cell_m)) + 1
        self.ny = int(math.ceil((self.y1 - self.y0) / self.cell_m)) + 1
        if self.nx * self.ny > min(25_000_000, int(meta.get('grid_max_cells', 4_000_000))):
            raise ValueError("栅格过大（%d x %d），请调大 grid_cell_m"
                             % (self.nx, self.ny))
        self.blocked = None
        self.ground_threat_grid = None
        self.air_threat_grid = None
        # Scheduler evaluations frequently ask for the same start/goal pair
        # during one plan and again after short-horizon replans.  The scenario
        # topology, footprint layers and risk parameters are immutable after
        # construction, so a route result can be reused safely.
        self._route_cache = {}
        self._no_route_cache = {}
        self._scoped_grids = {}
        self._component_grids = {}
        self._grid_identities = {}
        self.enforce_air_turns = bool(meta.get('enforce_air_turns'))
        self._scenario = scenario
        self._subtasks = subtasks
        self._air_turn_routers = {}
        self.enforce_profiles = bool(meta.get('enforce_platform_profiles'))
        from .road_surface import road_surface
        self.road_surface=road_surface(meta)
        if self.road_surface is not None and not self.enforce_profiles:
            raise ValueError('严格沿路模式需要启用平台运动合同')
        self._profile_bound = profile_bound
        self._profile_routers = {}
        self._swept_buckets = None
        self._coarse_swept_buckets = None
        self._sweep_cell_m = 32.0
        self._sweep_cache = OrderedDict()
        self._native_polygon_buffers = {}
        self.cache_stats = dict(grid_disk_hits=0,component_disk_hits=0,
                                astar_shared_hits=0,native_searches=0)
        self._class_subjects={p.platform_class:p for p in scenario.platforms}

    def _subject(self, platform):
        if isinstance(platform,str):return self._class_subjects.get(platform,platform)
        return platform

    def profile_router(self, platform):
        platform=self._subject(platform)
        from motion_contract import envelope
        kind = getattr(platform, 'platform_class', None) or getattr(platform, 'kind', None) or str(platform)
        radius = self._profile_margin(platform)
        if self._profile_bound:
            return self
        # On long inter-area drives, a route clear at half-width can still
        # clip a building as the body rotates. Reserve the turning footprint
        # on the planning grid; keep the exact swept-pose checks at runtime.
        if (self._scenario.meta.get('ground_turn_clearance')
                and self.road_surface is None and kind in ('UGV', 'TANK')):
            radius = max(radius, float(envelope(platform)['footprint_radius_m']))
        road_radius=float(envelope(self._subject(platform))['footprint_radius_m'])+self.cell_m*math.sqrt(2)/2+1e-6
        key=(radius,road_radius) if self.road_surface is not None else radius
        if key not in self._profile_routers:
            self._profile_routers[key] = Router(self._scenario,self._subtasks,
                cell_m=self.cell_m, margin_m=radius+self.cell_m*math.sqrt(2)/2+1e-6, risk_weight=self.risk_weight,
                threat_clearance_m=self.threat_clearance_m, profile_bound=True,road_clearance_m=road_radius)
        return self._profile_routers[key]

    def _profile_margin(self, platform, shape=None):
        platform=self._subject(platform)
        kind=getattr(platform,'platform_class',None) or getattr(platform,'kind',None) or str(platform)
        from motion_contract import envelope
        existing=(self._scenario.meta or {}).get('obstacle_inflation_m',0.0)
        if isinstance(existing,dict):existing=existing.get(kind,0.0)
        existing=float(existing)
        if existing<0 or not math.isfinite(existing):
            raise ValueError('obstacle_inflation_m 必须是非负有限米数')
        shape=shape or envelope(self._subject(platform))
        return max(0.0,min(shape['length_m'],shape['width_m'])/2-existing)

    def profile_segment_free(self, start, end, platform, start_z=0.0, end_z=0.0):
        """Memoize exact static queries; moving peers are checked separately."""
        from motion_contract import envelope
        kind = getattr(platform,'platform_class',None) or getattr(platform,'kind',None) or str(platform)
        start_key, end_key = tuple(start), tuple(end)
        shape = envelope(self._subject(platform))
        # Non-zero translation sweeps align the body with the segment, so the
        # previous heading is irrelevant. Point queries still depend on it.
        heading = (float(getattr(platform,'heading_rad',getattr(platform,'yaw',0.)))
                   if math.dist(start_key, end_key) <= 1e-8 else None)
        key = (start_key, end_key, kind, float(start_z), float(end_z), heading,
               self._profile_margin(self._subject(platform), shape),
               tuple(shape.values()))
        if key in self._sweep_cache:
            return self._sweep_cache[key]
        result = self._profile_segment_free_uncached(start,end,platform,start_z,end_z)
        if len(self._sweep_cache) >= 8192:
            self._sweep_cache.popitem(last=False)
        self._sweep_cache[key] = result
        return result

    def profile_turn_free(self, point, platform):
        """Certify a stationary body through every possible ground heading."""
        from motion_contract import envelope
        shape=envelope(self._subject(platform))
        key=('turn',tuple(point),tuple(shape.values()))
        if key not in self._sweep_cache:
            radius=max(float(shape['footprint_radius_m']),
                       math.hypot(shape['length_m'],shape['width_m'])/2)
            radius=radius/math.cos(math.pi/16)+1e-6
            body=[(point[0]+radius*math.cos(i*math.pi/8),
                   point[1]+radius*math.sin(i*math.pi/8)) for i in range(16)]
            if len(self._sweep_cache)>=8192:self._sweep_cache.popitem(last=False)
            self._sweep_cache[key]=self._profile_segment_free_uncached(
                point,point,platform,0,0,body)
        return self._sweep_cache[key]

    def profile_pose_free(self, before, after, platform):
        from body_geometry import swept_pose
        from motion_contract import envelope
        shape=envelope(platform)
        key=('pose',tuple(before),tuple(after),tuple(shape.values()))
        if key not in self._sweep_cache:
            if len(self._sweep_cache)>=8192:self._sweep_cache.popitem(last=False)
            self._sweep_cache[key]=self._profile_segment_free_uncached(before[:2],after[:2],platform,before[2],after[2],swept_pose(before,after,shape))
        return self._sweep_cache[key]

    def _profile_segment_free_uncached(self, start, end, platform, start_z=0.0, end_z=0.0, body=None):
        """Swept body box and vertical clearance using the existing spatial buckets."""
        from motion_contract import envelope, altitude_clearance
        from .native_navigation import segment_clear
        kind = getattr(platform,'platform_class',None) or getattr(platform,'kind',None) or str(platform)
        air = kind in ('PLANE', 'QUAV')
        if not air and self.road_surface is not None:
            ground_router=self.profile_router(platform)
            if not ground_router.segment_free(start,end):
                return False
        footprint = float(envelope(self._subject(platform))['footprint_radius_m'])
        radius = self._profile_margin(platform)
        from body_geometry import swept_box, overlap
        if body is None:body=swept_box(start,end,envelope(self._subject(platform)),getattr(platform,'heading_rad',getattr(platform,'yaw',0.)))
        if any(not(self.x0<=p[0]<=self.x1 and self.y0<=p[1]<=self.y1) for p in body):return False
        if self._swept_buckets is None:
            self._swept_buckets = {}
            self._coarse_swept_buckets = {}
            for item in self._scenario.constraints:
                polygon = _polygon_of(item)
                if item.get('type') != 'no_go' or not polygon:
                    continue
                polygon = [(p[0]*self.scale,p[1]*self.scale) for p in polygon]
                box = (min(p[0] for p in polygon),min(p[1] for p in polygon),
                       max(p[0] for p in polygon),max(p[1] for p in polygon))
                entry = (polygon,box,item.get('applies_to','ground'),item.get('height_m'))
                for cell,buckets in ((self._sweep_cell_m,self._swept_buckets),
                                     (100.0,self._coarse_swept_buckets)):
                    for ix in range(math.floor(box[0]/cell),math.floor(box[2]/cell)+1):
                        for iy in range(math.floor(box[1]/cell),math.floor(box[3]/cell)+1):
                            buckets.setdefault((ix,iy),[]).append(entry)
        box=(min(p[0] for p in body),min(p[1] for p in body),max(p[0] for p in body),max(p[1] for p in body))
        seen=set()
        # Sub-metre controls and local escape grids dominate these calls.
        # Fine buckets avoid rechecking distant buildings; long certificates
        # retain the original coarse index rather than walking many tiny bins.
        cell,buckets=((self._sweep_cell_m,self._swept_buckets)
                      if max(box[2]-box[0],box[3]-box[1])<=128.0
                      else (100.0,self._coarse_swept_buckets))
        for ix in range(math.floor(box[0]/cell),math.floor(box[2]/cell)+1):
            for iy in range(math.floor(box[1]/cell),math.floor(box[3]/cell)+1):
                for entry in buckets.get((ix,iy),[]):
                    if id(entry) in seen: continue
                    seen.add(id(entry))
                    polygon,b,scope,height=entry
                    ground_contact = min(start_z,end_z) <= float(envelope(self._subject(platform))['height_m'])/2+float(envelope(self._subject(platform))['vertical_margin_m'])
                    if (air and scope=='ground' and not ground_contact) or (not air and scope=='air'): continue
                    if air and scope=='all' and height is not None and altitude_clearance(self._subject(platform),min(start_z,end_z)) > float(height): continue
                    if b[2]<box[0] or b[0]>box[2] or b[3]<box[1] or b[1]>box[3]: continue
                    if overlap(body,polygon):return False
        return True

    # ------------------------------------------------------------------
    def _profile_grid_connector(self, point, toward, platform, child):
        blocked = child._scope_grid(False, None)[0]
        if child._free(*child._cell(point), blocked):
            return point
        base = math.atan2(toward[1]-point[1], toward[0]-point[0])
        for radius in (child.cell_m, 2*child.cell_m, 4*child.cell_m,
                       8*child.cell_m, 16*child.cell_m, 32*child.cell_m):
            options = []
            for index in range(32):
                angle = base + index*math.pi/16
                candidate = (point[0]+radius*math.cos(angle), point[1]+radius*math.sin(angle))
                if (child._free(*child._cell(candidate), blocked)
                        and self.profile_segment_free(point, candidate, platform)):
                    options.append(candidate)
            if options:
                return min(options, key=lambda candidate: _dist(candidate, toward))
        return None

    def route(self, start_m: Point, goal_m: Point, is_air: bool = False,
              altitude_m: Optional[float] = None, platform=None) -> Route:
        if platform is not None:
            platform = self._subject(platform)
        if self.enforce_profiles and platform is not None and not self._profile_bound:
            from motion_contract import altitude_clearance
            kind = getattr(platform,'platform_class',None) or getattr(platform,'kind',None)
            z=altitude_m if is_air and altitude_m is not None else 0.0
            if not self.profile_segment_free(start_m,start_m,platform,z,z) or not self.profile_segment_free(goal_m,goal_m,platform,z,z):
                raise NoRouteError('ground_road_only: 道路或障碍净空不可达' if not is_air and self.road_surface is not None else 'platform_envelope_blocked: endpoint clearance')
            altitude = altitude_clearance(self._subject(platform),altitude_m) if is_air and altitude_m is not None else altitude_m
            child = self.profile_router(platform)
            route=child.route(start_m,goal_m,is_air,altitude,platform)
            if not all(self.profile_segment_free(a,b,platform,z,z) for a,b in zip(route.path,route.path[1:])):
                # An exact pose can fit while its conservative turning grid
                # cell is blocked. Find certified short connectors instead of
                # blindly joining that pose to the nearest free cell centre.
                if not is_air:
                    first = self._profile_grid_connector(start_m, goal_m, platform, child)
                    last = self._profile_grid_connector(goal_m, start_m, platform, child)
                    if first is not None and last is not None:
                        middle = child.route(first, last, False, altitude, platform).path
                        path = [start_m] + middle + [goal_m]
                        path = [point for i, point in enumerate(path)
                                if i == 0 or _dist(point, path[i-1]) > 1e-8]
                        if all(self.profile_segment_free(a,b,platform,z,z)
                               for a,b in zip(path,path[1:])):
                            return Route(path, _path_length(path))
                raise NoRouteError('platform_envelope_blocked: route segment clearance')
            return route
        start = (float(start_m[0]), float(start_m[1]))
        goal = (float(goal_m[0]), float(goal_m[1]))
        altitude = (None if altitude_m is None
                    else float(altitude_m))
        if altitude is not None and not math.isfinite(altitude):
            raise ValueError("altitude_m 必须是有限数值")
        from vehicle_kinematics import turn_radius_for
        radius = (turn_radius_for(platform) if platform is not None
                  and (not is_air or self.enforce_air_turns) else 0.0)
        if self.enforce_profiles and platform is not None:
            from vehicle_kinematics import limits_for
            if is_air and limits_for(platform).can_pivot:
                radius = 0.0
        cache_key = (
            round(radius, 6),
            round(start[0], 6), round(start[1], 6),
            round(goal[0], 6), round(goal[1], 6),
            bool(is_air),
            None if altitude is None else round(altitude, 6),
        )
        cached = self._route_cache.get(cache_key)
        if cache_key in self._no_route_cache:
            raise NoRouteError(self._no_route_cache[cache_key])
        if cached is not None:
            path, length = cached
            return Route([list(point) for point in path], length)
        if _dist(start, goal) < 1e-9:
            route = Route([start, goal], 0.0)
            self._route_cache[cache_key] = (
                tuple(tuple(point) for point in route.path), route.length_m)
            return route
        scope = (bool(is_air), altitude)
        grid = self._scoped_grids.get(scope)
        if grid is None:
            grid = self._ensure_grid(self._obstacles_for(is_air, altitude),
                                     ground=not is_air)
            self._scoped_grids[scope] = grid
        self.blocked, self.ground_threat_grid, self.air_threat_grid = grid
        blocked = self.blocked
        threats = self.air_threats if is_air else self.ground_threats
        los_free = self._los_free(start, goal, blocked)
        if los_free and (self.risk_weight <= 1e-9
                         or not self._segment_hits_threat(start, goal,
                                                          threats)):
            # 直线既不穿障碍也不穿威胁区时直接走直线。以前只要
            # risk_weight>0 就一律跑栅格 A*，栅格化路径比直线略长，
            # 会让暴露度/风险目标在“本来就没有暴露”的场景里凭空变慢。
            route = Route([start, goal], _dist(start, goal))
            self._route_cache[cache_key] = (
                tuple(tuple(point) for point in route.path), route.length_m)
            return route
        try:
            if is_air and radius > 0:
                wide = self._air_turn_routers.get(radius)
                if wide is None:
                    wide = Router(self._scenario, self._subtasks, cell_m=self.cell_m,
                        margin_m=self.margin_m+radius, risk_weight=self.risk_weight,
                        threat_clearance_m=self.threat_clearance_m)
                    self._air_turn_routers[radius] = wide
                path = wide.route(start, goal, is_air=True, altitude_m=altitude).path
            else:
                path = self._astar(start, goal, threats, blocked)
        except NoRouteError as error:
            # Static geometry also makes a failed query reusable. Repeating a
            # full-grid search every control tick cannot make the same leg valid.
            if len(self._no_route_cache)>=4096:
                self._no_route_cache.clear()
            self._no_route_cache[cache_key]=str(error)
            raise
        if radius > 0 and is_air and len(path) > 2:
            from .air_path import round_air_path
            try:
                path = round_air_path(path, radius,
                    lambda a, b: self._clear(a, b, threats, self.risk_weight > 1e-9, blocked))
            except ValueError as error:
                self._no_route_cache[cache_key] = str(error)
                raise NoRouteError(str(error)) from error
        if radius>0 and not is_air and len(path)>2:
            from path_smoothing import smooth_corners, round_ground_path
            if (self.enforce_profiles and platform is not None and len(path)>2
                    and _dist(path[-2],path[-1])<=self.cell_m*math.sqrt(2)+1e-6
                    and self.profile_segment_free(path[-3],path[-1],platform,0,0)):
                # Drop the snapped goal-cell centre when its exact-goal
                # connector is clear; the redundant overshoot causes a U-turn.
                path=path[:-2]+[path[-1]]
            def safe_segment(a,b):
                if not self._los_free(a,b,blocked):
                    return False
                left, right = sorted((a[0], b[0]))
                bottom, top = sorted((a[1], b[1]))
                margin = self.margin_m
                for polygon, x0, y0, x1, y1 in self._ground_boxes:
                    if right<x0-margin or left>x1+margin or top<y0-margin or bottom>y1+margin:
                        continue
                    if segment_polygon_distance(a,b,polygon)<margin-1e-9:
                        return False
                return not (self.risk_weight>1e-9 and self._segment_hits_threat(a,b,threats))
            if self.enforce_profiles and platform is not None:
                from vehicle_kinematics import limits_for
                floor=limits_for(platform).min_turn_radius
                # A radius may shrink with speed, down to the configured floor.
                from .platform_profiles import turning_rule_for
                floor=turning_rule_for(getattr(platform,'platform_class',None) or getattr(platform,'kind',None))['radius_floor_m']
                def body_free(a,b):
                    return (self.profile_segment_free(a,b,platform,0,0)
                            and (not self._scenario.meta.get('ground_turn_clearance')
                                 or self._los_free(a,b,blocked))
                            and not (self.risk_weight>1e-9 and self._segment_hits_threat(a,b,threats)))
                path=round_ground_path(path,radius,floor,body_free)
            else:
                path = smooth_corners(path,radius,
                    free_point=lambda p:self._los_free(p,p,blocked),free_segment=safe_segment)
        route = Route(path, _path_length(path))
        if len(self._route_cache) >= 50000:
            self._route_cache.clear()
        self._route_cache[cache_key] = (
            tuple(tuple(point) for point in route.path), route.length_m)
        return route

    def obstacles_for(self, is_air: bool,
                      altitude_m: Optional[float] = None) -> Tuple[List[Point], ...]:
        """Public view of the obstacles active for one air/ground scope."""
        return self._obstacles_for(bool(is_air), altitude_m)

    def point_free(self, point: Point, is_air: bool = False,
                   altitude_m: Optional[float] = None) -> bool:
        """Whether a point is outside the currently active hard obstacles."""
        blocked = self._scope_grid(is_air, altitude_m)[0]
        return self._los_free(point, point, blocked)

    def segment_free(self, start: Point, end: Point, is_air: bool = False,
                     altitude_m: Optional[float] = None) -> bool:
        """Whether a straight segment stays outside active hard obstacles."""
        blocked = self._scope_grid(is_air, altitude_m)[0]
        return self._los_free(start, end, blocked)

    def nearest_free(self, point: Point, is_air: bool = False,
                     altitude_m: Optional[float] = None) -> Point:
        """Nearest centre of a grid cell outside active hard obstacles."""
        blocked = self._scope_grid(is_air, altitude_m)[0]
        i, j = self._nearest_free(point, blocked)
        return self._center(i, j)

    def _scope_grid(self, is_air, altitude_m):
        scope = (bool(is_air), altitude_m)
        if scope not in self._scoped_grids:
            self._scoped_grids[scope] = self._ensure_grid(
                self._obstacles_for(bool(is_air), altitude_m),ground=not is_air)
        return self._scoped_grids[scope]

    def _obstacles_for(self, is_air: bool,
                       altitude_m: Optional[float]) -> Tuple[List[Point], ...]:
        """选择当前平台实际受约束的硬障碍。

        地面平台始终只受地面 no_go 约束。空中平台只考虑 air/all no_go；
        对空地均作用且记录了物高的障碍，只有巡航高度不高于物高时才绕行。
        没有巡航高度时保守地把这类障碍视为仍然有效。
        """
        if not is_air:
            return tuple(self.ground_polygons)
        if altitude_m is None:
            return tuple(polygon
                         for polygon, _max_altitude in self.air_obstacles)
        return tuple(
            polygon for polygon, max_altitude in self.air_obstacles
            if max_altitude is None
            or altitude_m <= max_altitude + 1e-9)

    def _segment_hits_threat(self, start: Point, goal: Point,
                             threats=None) -> bool:
        """Whether a segment enters a threat safety corridor.

        Exposure routing is required to leave a real safety margin, not just
        avoid a mathematical overlap with the polygon.  A path placed exactly
        on the boundary looks safe in plan output but a stepwise follower
        overshoots into the threat during execution.
        """
        clearance = self.threat_clearance_m if self.risk_weight > 1e-9 else 0.0
        for polygon, _intensity in (threats if threats is not None
                                    else self.ground_threats + self.air_threats):
            if (segment_intersects_polygon(start, goal, polygon)
                    or segment_polygon_distance(start, goal, polygon)
                    <= clearance + 1e-9):
                return True
        return False

    # ------------------------------------------------------------------
    @timed('grid')
    def _ensure_grid(self, obstacles=None,ground=True):
        obstacles = (tuple(self.ground_polygons)
                     if obstacles is None else tuple(obstacles))
        from . import map_cache
        from .road_surface import RoadSurface
        from .native_navigation import rasterize_edge
        evidence = (
            (self._scenario.meta or {}).get('map_id'),
            (self._scenario.meta or {}).get('map_geometry_sha256'),
            self.road_surface.identity if ground and self.road_surface is not None else None,
            self.road_margin_m if ground and self.road_surface is not None else None,
            self.cell_m,self.margin_m,self.threat_clearance_m,
            self.nx,self.ny,self.x0,self.y0,self.x1,self.y1,
            tuple(tuple((float(p[0]),float(p[1])) for p in poly) for poly in obstacles),
            self.ground_threats,self.air_threats)
        # Geometry is independent of randomized threat polygons. Compute its
        # fingerprint once and share the blocked grid with later worker processes.
        static_key = map_cache.identity('blocked-grid', evidence[:-2], (
            Router._ensure_grid, point_segment_distance, point_in_polygon,
            RoadSurface.rows, RoadSurface.blocked, _mark_edge_row, rasterize_edge))
        key = map_cache.identity('route-grid', (static_key, evidence[-2:]))
        cached = _GRID_CACHE.get(key)
        static_blocked = _BLOCKED_CACHE.get(static_key)
        if cached is None and static_blocked is None:
            saved = map_cache.read(static_key)
            if saved is not None:
                try:
                    blocked = bytearray(base64.b64decode(saved['blocked'], validate=True))
                    if len(blocked) == self.nx*self.ny and blocked.count(0)+blocked.count(1) == len(blocked):
                        static_blocked = blocked
                        if len(_BLOCKED_CACHE) >= 16:
                            _BLOCKED_CACHE.popitem(last=False)
                        _BLOCKED_CACHE[static_key] = blocked
                except (ValueError, KeyError, TypeError):
                    pass
        if cached is None and static_blocked is not None:
            saved = map_cache.read(key)
            if saved is not None:
                try:
                    threats=[]
                    for values in (saved['ground'],saved['air']):
                        if not all(type(i) is int and 0<=i<len(static_blocked) and math.isfinite(v) for i,v in values):
                            raise ValueError('invalid cached threat grid')
                        threats.append(SparseThreatGrid(values))
                    cached=(static_blocked,*threats)
                    if len(_GRID_CACHE)>=32:_GRID_CACHE.clear()
                    _GRID_CACHE[key]=cached
                    self.cache_stats['grid_disk_hits']+=1
                except (ValueError,KeyError,TypeError,AssertionError):
                    cached=None
        if cached is not None:
            self.blocked,self.ground_threat_grid,self.air_threat_grid=cached
            self._grid_identities[id(cached[0])]=key
            if static_key not in _BLOCKED_CACHE:
                if len(_BLOCKED_CACHE) >= 16:
                    _BLOCKED_CACHE.popitem(last=False)
                _BLOCKED_CACHE[static_key] = self.blocked
            return cached
        blocked = (static_blocked if static_blocked is not None
                   else bytearray(self.nx * self.ny))
        ground_threat_grid = SparseThreatGrid()
        air_threat_grid = SparseThreatGrid()
        obstacle_boxes = [
            (
                polygon,
                min(point[0] for point in polygon) - self.margin_m,
                min(point[1] for point in polygon) - self.margin_m,
                max(point[0] for point in polygon) + self.margin_m,
                max(point[1] for point in polygon) + self.margin_m,
            )
            for polygon in (() if static_blocked is not None else obstacles)
        ]
        ground_threat_boxes = [
            (
                polygon,
                intensity,
                min(point[0] for point in polygon) - self.threat_clearance_m,
                min(point[1] for point in polygon) - self.threat_clearance_m,
                max(point[0] for point in polygon) + self.threat_clearance_m,
                max(point[1] for point in polygon) + self.threat_clearance_m,
            )
            for polygon, intensity in self.ground_threats
        ]
        air_threat_boxes = [
            (
                polygon,
                intensity,
                min(point[0] for point in polygon) - self.threat_clearance_m,
                min(point[1] for point in polygon) - self.threat_clearance_m,
                max(point[0] for point in polygon) + self.threat_clearance_m,
                max(point[1] for point in polygon) + self.threat_clearance_m,
            )
            for polygon, intensity in self.air_threats
        ]
        def cells_in_box(x0, y0, x1, y1):
            # Conservative candidate cells; retain the original exact bbox and
            # polygon-distance checks. Only the iteration order changes.
            ilo = max(0, int(math.floor((x0-self.x0)/self.cell_m))-1)
            ihi = min(self.nx-1, int(math.ceil((x1-self.x0)/self.cell_m))+1)
            jlo = max(0, int(math.floor((y0-self.y0)/self.cell_m))-1)
            jhi = min(self.ny-1, int(math.ceil((y1-self.y0)/self.cell_m))+1)
            for j in range(jlo, jhi+1):
                cy = self.y0 + (j+0.5)*self.cell_m
                if not y0 <= cy <= y1:
                    continue
                for i in range(ilo, ihi+1):
                    cx = self.x0 + (i+0.5)*self.cell_m
                    if x0 <= cx <= x1:
                        yield j*self.nx+i, (cx, cy)

        for polygon, x0, y0, x1, y1 in (() if static_blocked is not None else obstacle_boxes):
            edges = list(zip(polygon, polygon[1:] + polygon[:1]))
            first_row = max(0, int(math.floor((y0-self.y0)/self.cell_m)))
            last_row = min(self.ny-1, int(math.ceil((y1-self.y0)/self.cell_m)))
            for row in range(first_row, last_row+1):
                height = self.y0 + (row+0.5)*self.cell_m
                crossings = sorted(first[0] + (height-first[1]) *
                                   (second[0]-first[0])/(second[1]-first[1])
                                   for first, second in edges
                                   if (first[1] > height) != (second[1] > height))
                for left, right in zip(crossings[::2], crossings[1::2]):
                    first_column = max(0, math.ceil((left-self.x0)/self.cell_m-0.5))
                    last_column = min(self.nx-1, math.floor((right-self.x0)/self.cell_m-0.5))
                    if first_column <= last_column:
                        start = row*self.nx+first_column
                        blocked[start:row*self.nx+last_column+1] = b'\x01'*(last_column-first_column+1)
            for first, second in edges:
                if rasterize_edge(blocked,self.nx,self.ny,self.x0,self.y0,
                                  self.cell_m,self.margin_m,first,second):
                    continue
                edge_bottom = min(first[1], second[1])-self.margin_m
                edge_top = max(first[1], second[1])+self.margin_m
                lower_row = max(0, math.floor((edge_bottom-self.y0)/self.cell_m)-1)
                upper_row = min(self.ny-1, math.ceil((edge_top-self.y0)/self.cell_m)+1)
                delta_y = second[1]-first[1]
                for row in range(lower_row, upper_row+1):
                    height = self.y0+(row+0.5)*self.cell_m
                    if not edge_bottom <= height <= edge_top:
                        continue
                    if delta_y:
                        limits = sorted(((height-self.margin_m-first[1])/delta_y,
                                         (height+self.margin_m-first[1])/delta_y))
                        lower, upper = max(0.0, limits[0]), min(1.0, limits[1])
                        if lower > upper:
                            continue
                        positions = (first[0]+lower*(second[0]-first[0]),
                                     first[0]+upper*(second[0]-first[0]))
                    else:
                        positions = (first[0], second[0])
                    left, right = min(positions)-self.margin_m, max(positions)+self.margin_m
                    lower_column=max(0,math.floor((left-self.x0)/self.cell_m)-1)
                    upper_column=min(self.nx-1,math.ceil((right-self.x0)/self.cell_m)+1)
                    while (lower_column<=upper_column
                           and self.x0+(lower_column+0.5)*self.cell_m<left):
                        lower_column+=1
                    while (lower_column<=upper_column
                           and self.x0+(upper_column+0.5)*self.cell_m>right):
                        upper_column-=1
                    _mark_edge_row(blocked,row*self.nx,lower_column,upper_column,
                        height,first,second,self.x0,self.cell_m,self.margin_m+1e-9)
        for boxes, grid in ((ground_threat_boxes, ground_threat_grid),
                            (air_threat_boxes, air_threat_grid)):
            for polygon, intensity, x0, y0, x1, y1 in boxes:
                for index, point in cells_in_box(x0, y0, x1, y1):
                    if _polygon_distance(point, polygon) <= self.threat_clearance_m + 1e-9:
                        grid[index] = max(grid[index], intensity)
        if static_blocked is None and ground and self.road_surface is not None:
            self.road_surface.apply(blocked,(self.x0,self.y0,self.x1,self.y1),
                self.cell_m,self.nx,self.ny,self.road_margin_m)
        if static_blocked is None:
            if len(_BLOCKED_CACHE) >= 16:
                _BLOCKED_CACHE.popitem(last=False)
            _BLOCKED_CACHE[static_key] = blocked
        self.blocked = blocked
        self.ground_threat_grid = ground_threat_grid
        self.air_threat_grid = air_threat_grid
        if len(_GRID_CACHE) > 32:
            _GRID_CACHE.clear()
        result = (blocked, ground_threat_grid, air_threat_grid)
        self._grid_identities[id(blocked)]=key
        _GRID_CACHE[key] = result
        if static_blocked is None:
            map_cache.write(static_key, dict(blocked=base64.b64encode(blocked).decode('ascii')))
        map_cache.write(key, dict(ground=list(ground_threat_grid.items()), air=list(air_threat_grid.items())))
        return result

    def _cell(self, point: Point) -> Tuple[int, int]:
        return (int(math.floor((point[0] - self.x0) / self.cell_m)),
                int(math.floor((point[1] - self.y0) / self.cell_m)))

    def _center(self, i: int, j: int) -> Point:
        return (self.x0 + (i + 0.5) * self.cell_m,
                self.y0 + (j + 0.5) * self.cell_m)

    def _inside(self, i: int, j: int) -> bool:
        return 0 <= i < self.nx and 0 <= j < self.ny

    def _free(self, i: int, j: int, blocked=None) -> bool:
        blocked = self.blocked if blocked is None else blocked
        return self._inside(i, j) and not blocked[j * self.nx + i]

    def _nearest_free(self, point: Point,
                      blocked) -> Tuple[int, int]:
        i, j = self._cell(point)
        if self._free(i, j, blocked):
            return i, j
        best = None
        limit = max(self.nx, self.ny)
        for radius in range(1, limit + 1):
            for dj in range(-radius, radius + 1):
                for di in range(-radius, radius + 1):
                    if max(abs(di), abs(dj)) != radius:
                        continue
                    if not self._free(i + di, j + dj, blocked):
                        continue
                    distance = _dist(point, self._center(i + di, j + dj))
                    if best is None or distance < best[0]:
                        best = (distance, i + di, j + dj)
            if best is not None:
                return best[1], best[2]
        raise NoRouteError("起点 %.1f,%.1f 附近没有可通行栅格" % point)

    def _los_free(self, a: Point, b: Point, blocked) -> bool:
        """Whether a segment traverses only free grid cells.

        Sampling along the line is not sufficient: a short leg can start
        and end inside the same free cell while crossing the inflated corner
        of a neighbouring blocked cell.  The route shortcut then says the
        leg is clear, but the execution controller checks the very next
        control tick and rejects it, leaving a fixed-wing aircraft stopped
        against the building edge forever.  Walk every cell crossed instead.
        """
        x0, y0 = a
        x1, y1 = b
        i0 = int(math.floor((x0 - self.x0) / self.cell_m))
        j0 = int(math.floor((y0 - self.y0) / self.cell_m))
        i1 = int(math.floor((x1 - self.x0) / self.cell_m))
        j1 = int(math.floor((y1 - self.y0) / self.cell_m))
        if not self._free(i0, j0, blocked) or not self._free(i1, j1, blocked):
            return False
        dx, dy = x1 - x0, y1 - y0
        if abs(dx) < 1e-12 and abs(dy) < 1e-12:
            return True
        step_i = 1 if dx > 0 else -1
        step_j = 1 if dy > 0 else -1
        if dx != 0:
            boundary_x = self.x0 + (i0 + (1 if dx > 0 else 0)) * self.cell_m
            t_max_x = (boundary_x - x0) / dx
            t_delta_x = self.cell_m / abs(dx)
        else:
            t_max_x = float('inf')
            t_delta_x = float('inf')
        if dy != 0:
            boundary_y = self.y0 + (j0 + (1 if dy > 0 else 0)) * self.cell_m
            t_max_y = (boundary_y - y0) / dy
            t_delta_y = self.cell_m / abs(dy)
        else:
            t_max_y = float('inf')
            t_delta_y = float('inf')
        i, j = i0, j0
        for _ in range(self.nx + self.ny + 4):
            if (i, j) == (i1, j1):
                return True
            if abs(t_max_x - t_max_y) <= 1e-12:
                # The line crosses a cell corner; both diagonal neighbours
                # must be free so the path cannot squeeze through a gap.
                if not self._free(i + step_i, j, blocked):
                    return False
                if not self._free(i, j + step_j, blocked):
                    return False
                i += step_i
                j += step_j
                t_max_x += t_delta_x
                t_max_y += t_delta_y
            elif t_max_x < t_max_y:
                i += step_i
                t_max_x += t_delta_x
            else:
                j += step_j
                t_max_y += t_delta_y
            if not self._free(i, j, blocked):
                return False
        return False

    def _connected(self, first, second, blocked):
        cached = self._component_grids.get(id(blocked))
        if cached is None:
            from . import map_cache
            component_key=map_cache.identity('components',(
                self.nx,self.ny,hashlib.sha256(blocked).hexdigest()),(Router._connected,))
            saved=map_cache.read(component_key)
            if saved is not None:
                try:
                    rows,parents=saved
                    if (len(rows)!=self.ny or not all(type(label) is int and 0<=label<len(parents) for label in parents)
                            or not all(0<=left<=right<self.nx and 0<=label<len(parents) for row in rows for left,right,label in row)):
                        raise ValueError('invalid cached components')
                    cached=(blocked,rows,parents)
                    self._component_grids[id(blocked)]=cached
                    self.cache_stats['component_disk_hits']+=1
                except (ValueError,TypeError,AssertionError):
                    cached=None
        if cached is None:
            parents, sizes, rows = [], [], []

            def root(label):
                while parents[label] != label:
                    parents[label] = parents[parents[label]]
                    label = parents[label]
                return label

            previous = []
            for row in range(self.ny):
                base, limit = row*self.nx, (row+1)*self.nx
                cursor, current, previous_index = base, [], 0
                while cursor < limit:
                    begin = blocked.find(b'\x00', cursor, limit)
                    if begin < 0:
                        break
                    stop = blocked.find(b'\x01', begin, limit)
                    if stop < 0:
                        stop = limit
                    left, right, label = begin-base, stop-base-1, len(parents)
                    parents.append(label)
                    sizes.append(1)
                    current.append((left, right, label))
                    while previous_index < len(previous) and previous[previous_index][1] < left:
                        previous_index += 1
                    overlap = previous_index
                    while overlap < len(previous) and previous[overlap][0] <= right:
                        first_root, second_root = root(label), root(previous[overlap][2])
                        if first_root != second_root:
                            if sizes[first_root] < sizes[second_root]:
                                first_root, second_root = second_root, first_root
                            parents[second_root] = first_root
                            sizes[first_root] += sizes[second_root]
                        overlap += 1
                    cursor = stop
                rows.append(current)
                previous = current
            parents = [root(label) for label in range(len(parents))]
            cached = (blocked, rows, parents)
            self._component_grids[id(blocked)] = cached
            map_cache.write(component_key,[rows,parents])
        _, rows, parents = cached

        def component(point):
            column, row = point
            for left, right, label in rows[row]:
                if left <= column <= right:
                    return parents[label]
            return None

        first_component, second_component = component(first), component(second)
        return first_component is not None and first_component == second_component

    def connected_points(self, start, goal, platform):
        """Cheap reachability check against the same body-inflated grid as A*."""
        router = self.profile_router(platform) if self.enforce_profiles and not self._profile_bound else self
        is_air = bool(getattr(platform, 'is_air', False))
        altitude = getattr(platform, 'altitude_m', None) if is_air else None
        scope = (is_air, altitude)
        grid = router._scoped_grids.get(scope)
        if grid is None:
            grid = router._ensure_grid(router._obstacles_for(is_air, altitude),
                                       ground=not is_air)
            router._scoped_grids[scope] = grid
        blocked = grid[0]
        return router._connected(router._nearest_free(start, blocked),
                                 router._nearest_free(goal, blocked), blocked)

    @timed('astar')
    def _astar(self, start: Point, goal: Point, threats=None,
               blocked=None) -> List[Point]:
        """Exact A*: prefer larger travelled cost when total estimates tie."""
        blocked = (self.blocked if blocked is None
                   else blocked)
        identity=self._grid_identities.get(id(blocked))
        cache_key=None
        if (identity is not None and type(self) is Router
                and (threats is None or threats is self.air_threats
                     or threats is self.ground_threats)
                and not any(name in self.__dict__ for name in
                            ('_clear','_los_free','_los_simplify','_finish_astar'))):
            # Rolling planners construct fresh routers over the same static
            # grid. Reuse only complete, identical static search inputs;
            # smoothing and platform-envelope validation still run normally.
            cache_key=(identity,tuple(start),tuple(goal),self.risk_weight,
                self.threat_clearance_m,
                None if threats is None else threats is self.air_threats,
                Router._astar,Router._los_free,Router._clear,Router._los_simplify,
                Router._finish_astar)
            cached=_SEARCH_CACHE.get(cache_key)
            if cached is not None:
                _SEARCH_CACHE.move_to_end(cache_key)
                self.cache_stats['astar_shared_hits']+=1
                return list(cached)
        si, sj = self._nearest_free(start, blocked)
        gi, gj = self._nearest_free(goal, blocked)
        start_id = sj * self.nx + si
        goal_id = gj * self.nx + gi
        if not self._connected((si, sj), (gi, gj), blocked):
            raise NoRouteError("起点 %.1f,%.1f 到终点 %.1f,%.1f 没有可行路径" % (start + goal))
        if self.risk_weight<=1e-9:
            from .native_navigation import find_path
            native=find_path(blocked,self.nx,self.ny,start_id,goal_id)
            if native is not None:
                if not native:
                    raise NoRouteError("起点 %.1f,%.1f 到终点 %.1f,%.1f 没有可行路径" % (start + goal))
                self.cache_stats['native_searches']+=1
                cells=[(node%self.nx,node//self.nx) for node in native]
                return _remember_search(cache_key,
                    self._finish_astar(cells,start,goal,threats,blocked))
        nx, ny = self.nx, self.ny
        diagonal_delta = math.sqrt(2) - 2.0
        threat_grid = (self.air_threat_grid if threats is self.air_threats
                       else self.ground_threat_grid)

        def heuristic(i, j):
            dx = abs(i - gi)
            dy = abs(j - gj)
            return (dx + dy) + diagonal_delta * min(dx, dy)

        heap = [(heuristic(si, sj), -0.0, start_id)]
        came = {start_id: None}
        cost = {start_id: 0.0}
        neighbors = ((1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
                     (1, 1, math.sqrt(2)), (1, -1, math.sqrt(2)),
                     (-1, 1, math.sqrt(2)), (-1, -1, math.sqrt(2)))
        infinity=math.inf
        cost_get=cost.get
        push,pop=heapq.heappush,heapq.heappop
        x_distance=tuple(abs(i-gi) for i in range(nx))
        y_distance=tuple(abs(j-gj) for j in range(ny))
        risk=(self.risk_weight*THREAT_CLEARANCE_PENALTY
              if self.risk_weight>1e-9 and threat_grid is not None else 0.0)
        while heap:
            _, negative_cost, node = pop(heap)
            current = -negative_cost
            if current > cost_get(node, infinity) + 1e-9:
                continue
            if node == goal_id:
                break
            i, j = node % nx, node // nx
            base=node-i
            for di, dj, step in neighbors:
                ni, nj = i + di, j + dj
                if not (0 <= ni < nx and 0 <= nj < ny) or blocked[nj * nx + ni]:
                    continue
                # 禁止斜穿两个被挡格之间的角
                if di and dj and (blocked[base + ni] or blocked[nj * nx + i]):
                    continue
                nid = nj * self.nx + ni
                edge = step
                if risk:
                    edge += risk * threat_grid[nid] * step
                new_cost = current + edge
                if new_cost + 1e-9 < cost_get(nid, infinity):
                    cost[nid] = new_cost
                    came[nid] = node
                    dx,dy=x_distance[ni],y_distance[nj]
                    estimate=(dx+dy)+diagonal_delta*(dx if dx<dy else dy)
                    push(heap,(new_cost+estimate,-new_cost,nid))

        if goal_id not in came and goal_id != start_id:
            raise NoRouteError("起点 %.1f,%.1f 到终点 %.1f,%.1f 没有可行路径"
                               % (start + goal))

        cells = []
        node = goal_id
        while node is not None:
            cells.append((node % self.nx, node // self.nx))
            node = came.get(node)
        cells.reverse()
        return _remember_search(cache_key,
            self._finish_astar(cells,start,goal,threats,blocked))

    def _finish_astar(self,cells,start,goal,threats,blocked):
        points = [start]
        for i, j in cells:
            center = self._center(i, j)
            if _dist(points[-1], center) > 1e-6:
                points.append(center)
        # The exact goal can sit a few centimetres inside an inflated cell
        # corner even though its own cell is free.  Appending it blindly made
        # the final segment fail the profile re-check, so an otherwise valid
        # leg was reported as platform_envelope_blocked.  End at the last free
        # cell centre in that case; the caller's arrival tolerance covers the
        # sub-cell gap.
        if (_dist(points[-1], goal) > 1e-6
                and self._los_free(points[-1], goal, blocked)):
            points.append(goal)
        # 暴露度/风险目标下也要做视线捷径平滑，只是捷径不能重新穿回威胁区。
        # 以前 risk_weight>0 直接返回原始栅格点，路径比实际需要长 5% 左右，
        # 会让“本来没有暴露”的场景凭空变慢。
        return self._los_simplify(points,
                                  threats=threats,
                                  avoid_threats=self.risk_weight > 1e-9,
                                  blocked=blocked)

    def _los_simplify(self, points: List[Point],
                      threats=None,
                      avoid_threats: bool = False,
                      blocked=None) -> List[Point]:
        if len(points) <= 2:
            return points
        result = [points[0]]
        index = 1
        while index < len(points):
            far = len(points) - 1
            while far > index and not self._clear(
                    result[-1], points[far], threats, avoid_threats,
                    blocked):
                far -= 1
            result.append(points[far])
            index = far + 1
        return result

    def _clear(self, start: Point, goal: Point, threats=None,
               avoid_threats: bool = False,
               blocked=None) -> bool:
        """捷径检查：不穿障碍；avoid_threats 时也不能重新穿进威胁区。"""
        if not self._los_free(start, goal, blocked):
            return False
        return not (avoid_threats and self._segment_hits_threat(start, goal,
                                                                threats))


def _polygon_of(item: Dict) -> Optional[List[Point]]:
    area = item.get("area")
    polygon = area.get("polygon") if isinstance(area, dict) else area
    if not polygon or len(polygon) < 3:
        return None
    return [(float(p[0]), float(p[1])) for p in polygon]


def _target_points(target: Dict) -> List[Point]:
    from .message import target_points
    try:
        return target_points(target)
    except Exception:
        return []


def _polygon_distance(p: Point, polygon: Sequence[Point]) -> float:
    if point_in_polygon(p, polygon):
        return 0.0
    return min(point_segment_distance(p, polygon[i], polygon[(i + 1) % len(polygon)])
               for i in range(len(polygon)))
