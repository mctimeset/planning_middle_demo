"""Project strict-road ground task seats onto clear, distinct road targets."""

import math

from .errors import PlanningError
from .message import target_point
from .road_surface import road_surface


GROUND_CLASSES = ("UGV", "TANK")
DEFAULT_SEARCH_RADIUS_M = 250.0
MIN_SEPARATION_M = 4.5
# Traffic execution adds a body-envelope margin around every pair.  Planning
# seats that merely touch the static footprint sum leave no room for braking,
# steering or queue recovery, which repeatedly deadlocks convoys in narrow
# road corridors.  Keep this margin in both planner and runtime projections.
TRAFFIC_SEPARATION_MARGIN_M = 2.5


class _RoadTargetSpace:
    """Cached static-road candidate space shared by every seat projection."""

    def __init__(self, scenario, surface, search_radius):
        from .random_tasks import (
            _candidate_nodes,
            _point_is_clear,
            _prepare_obstacles,
        )

        meta = scenario.meta or {}
        map_id = meta.get("map_id")
        if not map_id:
            raise PlanningError("严格沿路地面目标投影缺少地图标识")
        self.nodes, _ignored, _map_bounds = _candidate_nodes(map_id)
        self.obstacles = _prepare_obstacles(
            [
                zone["area"]["polygon"]
                for zone in scenario.constraints
                if zone.get("type") == "no_go"
                and zone.get("applies_to", "ground") in ("ground", "all")
                and isinstance(zone.get("area"), dict)
                and zone["area"].get("polygon")
            ]
        )
        self.surface = surface
        from .profile_configuration import resolved_profile
        self.envelopes={kind:resolved_profile(kind,meta.get('platform_parameter_overrides'))['envelope'] for kind in GROUND_CLASSES}
        self.search_radius = float(search_radius)
        self.grid = meta.get("grid_bounds_m")
        if not (isinstance(self.grid, (list, tuple)) and len(self.grid) == 4):
            raise PlanningError("严格沿路地面目标投影缺少固定栅格范围")
        self.cell = float(meta.get("grid_cell_m", 1.0))
        if not math.isfinite(self.cell) or self.cell <= 0:
            raise PlanningError("严格沿路地面目标投影的栅格尺寸无效")
        self.columns = (
            math.ceil((float(self.grid[2]) - float(self.grid[0])) / self.cell)
            + 1
        )
        self.rows = (
            math.ceil((float(self.grid[3]) - float(self.grid[1])) / self.cell)
            + 1
        )
        if self.columns <= 0 or self.rows <= 0 \
                or self.columns * self.rows > 25_000_000:
            raise PlanningError("严格沿路地面目标投影栅格过大")
        self._point_is_clear = _point_is_clear
        self._masks = {}
        self._pools = {}

    def footprint(self, platform_class):
        return float(self.envelopes[platform_class]["footprint_radius_m"])

    def _mask(self, platform_class):
        if platform_class not in self._masks:
            radius = self.footprint(platform_class)
            self._masks[platform_class] = self.surface.blocked(
                self.grid,
                self.cell,
                self.columns,
                self.rows,
                radius + self.cell * math.sqrt(2) / 2.0 + 1e-6,
            )
        return self._masks[platform_class]

    def static_legal(self, point, platform_class):
        column = math.floor(
            (float(point[0]) - float(self.grid[0])) / self.cell
        )
        row = math.floor(
            (float(point[1]) - float(self.grid[1])) / self.cell
        )
        if not (0 <= column < self.columns and 0 <= row < self.rows):
            return False
        if self._mask(platform_class)[row * self.columns + column]:
            return False
        radius = self.footprint(platform_class)
        if not (
            float(self.grid[0]) + radius
            <= float(point[0])
            <= float(self.grid[2]) - radius
            and float(self.grid[1]) + radius
            <= float(point[1])
            <= float(self.grid[3]) - radius
        ):
            return False
        return self._point_is_clear(point, self.obstacles, radius)

    def pool(self, platform_class):
        if platform_class not in self._pools:
            self._pools[platform_class] = [
                point for point in self.nodes
                if self.static_legal(point, platform_class)
            ]
        return self._pools[platform_class]

    def separated(self, point, platform_class, used, margin_m):
        radius = self.footprint(platform_class)
        for other, other_kind in used:
            required = max(
                MIN_SEPARATION_M,
                radius
                + self.footprint(other_kind)
                + float(margin_m),
            )
            if math.dist(point, other) < required:
                return False
        return True

    def choose(
        self,
        original,
        platform_class,
        used,
        margin_m=TRAFFIC_SEPARATION_MARGIN_M,
        accept=None,
    ):
        original = (float(original[0]), float(original[1]))
        if (
            self.static_legal(original, platform_class)
            and self.separated(original, platform_class, used, margin_m)
            and (accept is None or accept(original, platform_class))
        ):
            return original
        nearby = sorted(
            (
                (math.dist(point, original), point)
                for point in self.pool(platform_class)
                if math.dist(point, original) <= self.search_radius
            ),
            key=lambda item: (item[0], item[1]),
        )
        for _distance, point in nearby:
            if (
                self.separated(point, platform_class, used, margin_m)
                and (accept is None or accept(point, platform_class))
            ):
                return point
        return None


def project_runtime_ground_target(
    router,
    platform_class,
    requested,
    used=(),
    search_radius=None,
    separation_margin_m=TRAFFIC_SEPARATION_MARGIN_M,
):
    """Project a behavior-layer ground goal onto a routeable road queue.

    Behavior logic also creates withdrawal, staging and handover points after
    planning.  Those points used to bypass the planner's strict-road
    projection and generated repeated ``ground_road_only`` failures.  This
    entry point applies the same road mask, platform footprint and pair
    clearance to runtime-generated goals.
    """
    if router is None or getattr(router, "road_surface", None) is None:
        return [float(requested[0]), float(requested[1])]
    scenario = getattr(router, "_scenario", None)
    if scenario is None:
        return [float(requested[0]), float(requested[1])]
    meta = scenario.meta or {}
    radius = (
        float(search_radius)
        if search_radius is not None
        else float(meta.get(
            "ground_target_search_radius_m", DEFAULT_SEARCH_RADIUS_M
        ))
    )
    if not math.isfinite(radius) or radius <= 0:
        raise PlanningError("strict-road runtime target search radius is invalid")
    cache = getattr(router, "_ground_target_space_cache", None)
    if cache is None:
        cache = {}
        try:
            router._ground_target_space_cache = cache
        except AttributeError:
            cache = {}
    key = (id(router.road_surface), round(radius, 6))
    space = cache.get(key)
    if space is None:
        space = _RoadTargetSpace(scenario, router.road_surface, radius)
        cache[key] = space
    chosen = space.choose(
        requested,
        platform_class,
        list(used),
        margin_m=separation_margin_m,
    )
    if chosen is None:
        raise PlanningError(
            "%s strict-road runtime target at %.1f,%.1f has no distinct "
            "road point with body and traffic clearance within %.0f m"
            % (
                platform_class,
                float(requested[0]),
                float(requested[1]),
                radius,
            )
        )
    return [round(float(chosen[0]), 6), round(float(chosen[1]), 6)]


def _platform_class(subtask, scenario):
    if subtask.pinned_class in GROUND_CLASSES:
        return subtask.pinned_class
    if subtask.pinned_unit:
        platform = scenario.platform_map.get(subtask.pinned_unit)
        if platform is not None and platform.platform_class in GROUND_CLASSES:
            return platform.platform_class
    if subtask.required_domain == "air":
        return None
    if subtask.required_domain == "ground":
        return "TANK"
    return None


def _replace_point(group, point):
    if "point" in group:
        group["point"] = [round(float(value), 6) for value in point]
        return
    if "key_point" in group:
        group["key_point"] = [round(float(value), 6) for value in point]
        return
    raise PlanningError("地面任务目标不是单点，不能投影到道路")


def project_ground_targets(scenario, subtasks):
    """Move strict-road HLD/ASL ground seats to routeable road points.

    A road-shaped mission anchor can still sit on a pavement that is narrower
    than the selected platform.  Scheduler-side nearest-cell recovery then
    silently snaps the goal outside the road, after which no path exists.  Do
    the conversion once at decomposition time, using the same body-inflated
    road surface and obstacle set as the router.
    """
    meta = scenario.meta or {}
    if meta.get("ground_road_mode", "free") != "strict":
        return subtasks
    targets = []
    for subtask in subtasks:
        if subtask.task_type not in ("T-HLD", "T-ASL"):
            continue
        platform_class = _platform_class(subtask, scenario)
        if platform_class is not None:
            targets.append((subtask, platform_class))
    if not targets:
        return subtasks

    surface = road_surface(meta)
    search_radius = float(
        meta.get("ground_target_search_radius_m", DEFAULT_SEARCH_RADIUS_M)
    )
    if not math.isfinite(search_radius) or search_radius <= 0:
        raise PlanningError("ground_target_search_radius_m 必须是正数")
    space = _RoadTargetSpace(scenario, surface, search_radius)
    reachable = _ReachabilityFilter(scenario, subtasks, space)
    used = []
    records = []

    for subtask, platform_class in targets:
        original = target_point(subtask.target)
        pinned_unit = subtask.pinned_unit or None
        if pinned_unit:
            platform = scenario.platform_map.get(pinned_unit)
            if platform is None or platform.platform_class != platform_class:
                raise PlanningError(
                    "%s 的固定平台 %s 与 %s 类地面席位不匹配"
                    % (subtask.subtask_id, pinned_unit, platform_class)
                )
        chosen = space.choose(
            original,
            platform_class,
            used,
            accept=lambda point, kind: reachable(
                point, kind, pinned_unit
            ),
        )
        if chosen is None:
            raise PlanningError(
                "%s 的地面席位 %s%s 在目标 %.1f,%.1f 周围 %.0f 米内"
                "没有满足 %s 车体净空、交通余量和最小间距的可达道路点"
                % (
                    subtask.parent_task_id,
                    subtask.subtask_id,
                    "（固定到 %s）" % pinned_unit if pinned_unit else "",
                    float(original[0]),
                    float(original[1]),
                    search_radius,
                    platform_class,
                )
            )

        _replace_point(subtask.target, chosen)
        used.append((chosen, platform_class))
        records.append(
            dict(
                parent_task_id=subtask.parent_task_id,
                subtask_id=subtask.subtask_id,
                role=subtask.role,
                platform_class=platform_class,
                pinned_unit=pinned_unit,
                before=[round(float(original[0]), 6), round(float(original[1]), 6)],
                after=[round(float(chosen[0]), 6), round(float(chosen[1]), 6)],
                offset_m=round(math.dist(original, chosen), 3),
                reachability=reachable.record(
                    chosen,
                    platform_class,
                    pinned_unit,
                ),
            )
        )

    if records:
        projection = meta.setdefault("ground_target_projection", {})
        projection.update({item["subtask_id"]: item for item in records})
    return subtasks


class _ReachabilityFilter(object):
    """Reject road points that no eligible ground platform can reach.

    A road mask answers whether a point is physically admissible, not whether
    it is in the same connected component as the assigned convoy.  Narrow
    road fragments separated by blockers can therefore survive static
    projection and fail later as ``NO_ROUTE``.  The component index used by
    the actual router is cheap after its first build, so consult that same
    contract while selecting each planning seat.
    """

    def __init__(self, scenario, subtasks, space):
        self.scenario = scenario
        self.space = space
        self.scale = float(getattr(scenario, "cell_size_m", 1.0) or 1.0)
        self.enabled = bool(getattr(scenario, "platforms", None))
        self.router = None
        self.platforms = {}
        self.cache = {}
        self.sources = {}
        if not self.enabled:
            return
        eligible = [
            platform for platform in scenario.platforms
            if getattr(platform, "platform_class", None) in GROUND_CLASSES
            and str(getattr(platform, "status", "READY")).upper() == "READY"
        ]
        for platform in eligible:
            self.platforms.setdefault(platform.platform_class, []).append(
                platform
            )
        if not self.platforms:
            self.enabled = False
            return
        from .routing import Router
        self.router = Router(scenario, subtasks)

    def __call__(self, point, platform_class, unit_id=None):
        if not self.enabled:
            return True
        key = (
            platform_class,
            unit_id,
            round(float(point[0]), 3),
            round(float(point[1]), 3),
        )
        if key in self.cache:
            return self.cache[key][0]
        sources = []
        candidates = self.platforms.get(platform_class, ())
        if unit_id:
            candidates = [
                platform for platform in candidates
                if platform.unit_id == unit_id
            ]
        for platform in candidates:
            start = (
                float(platform.position[0]) * self.scale,
                float(platform.position[1]) * self.scale,
            )
            try:
                if self.router.connected_points(start, point, platform):
                    sources.append(platform.unit_id)
                    break
            except (ValueError, RuntimeError):
                continue
        result = bool(sources)
        self.cache[key] = (result, sources)
        self.sources[(tuple(point), platform_class)] = sources
        return result

    def record(self, point, platform_class, unit_id=None):
        key = (
            platform_class,
            unit_id,
            round(float(point[0]), 3),
            round(float(point[1]), 3),
        )
        result = self.cache.get(key)
        return list(result[1]) if result is not None else []
