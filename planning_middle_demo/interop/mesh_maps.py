"""Deployment and geometry checks specific to metric SDF mesh maps."""
import math

from .geometry import point_in_polygon, point_segment_distance


def validate_positions(scenario, *, tasks=True, platforms=True, obstacle_cache=None, valid_poses=None):
    """Check task bounds and physical platform poses before state changes.

    Task geometry can overlap obstacles; actual member routes retain their
    platform-specific footprint, height and obstacle checks in the router.
    """
    if obstacle_cache is None and scenario.meta.get('map_id') not in ('overture_local', 'overture_full'):
        return
    bounds = scenario.meta['map_scene_bounds']
    margin = float(scenario.meta.get('grid_margin_m', 1.5))
    from .random_tasks import _prepare_obstacles
    scoped_obstacles = {} if obstacle_cache is None else obstacle_cache

    def check(point, label, is_air=False, altitude=0, radius=None):
        clearance=margin if radius is None else radius
        x, y = point[:2]
        edge=max(5,clearance)
        if not (bounds[0]+edge <= x <= bounds[2]-edge and bounds[1]+edge <= y <= bounds[3]-edge):
            raise ValueError(label + '超出地图运行区（边界预留5米）')
        pose = (x, y, is_air, altitude, clearance)
        if valid_poses is not None and pose in valid_poses:
            return
        # Build the 2D grid once; apply altitude and scope only to nearby
        # objects. This avoids rebuilding the same city grid at every Z.
        if 'index' not in scoped_obstacles:
            polygons, zones = [], []
            for zone in scenario.constraints:
                if zone.get('type') != 'no_go':
                    continue
                raw = zone.get('area') or {}
                polygon = raw.get('polygon') if isinstance(raw, dict) else raw
                if polygon:
                    polygons.append(polygon)
                    zones.append(zone)
            scoped_obstacles['index'] = _prepare_obstacles(polygons), zones
        index, zones = scoped_obstacles['index']
        for i in index.nearby_indices(point, clearance):
            zone = zones[i]
            polygon = index[i][0]
            scope = zone.get('applies_to', 'ground')
            if (is_air and scope == 'ground') or (not is_air and scope == 'air'):
                continue
            if is_air and scope == 'all' and zone.get('height_m') is not None and altitude > float(zone['height_m']):
                continue
            if point_in_polygon(point, polygon) or min(
                    point_segment_distance(point, a, b)
                    for a, b in zip(polygon, polygon[1:]+polygon[:1])) < clearance:
                raise ValueError('%s位于障碍或净空范围内' % label)
        if valid_poses is not None:
            valid_poses.add(pose)
    for unit in scenario.platforms if platforms else []:
        if scenario.meta.get('enforce_platform_profiles'):
            from motion_contract import envelope,altitude_clearance
            check(unit.position,'平台 %s 的位置' % unit.unit_id,unit.is_air,
                altitude_clearance(unit,unit.altitude_m) if unit.is_air else 0,
                envelope(unit)['footprint_radius_m'])
            # A live/replay snapshot is an airborne pose, not a new ground
            # pad. Height-aware body clearance is checked above; only a
            # grounded quadrotor needs the additional takeoff/landing check.
            if unit.platform_class=='QUAV' and unit.altitude_m <= 1e-6:
                check(unit.position,'四旋翼 %s 的垂直起降点' % unit.unit_id,False,0,
                    envelope(unit)['footprint_radius_m'])
        else:
            check(unit.position, '平台 %s 的位置' % unit.unit_id, unit.is_air, unit.altitude_m)
    if tasks:
        from .random_tasks import task_boundary_points
        for task in scenario.tasks:
            # Reference/target points are not physical platform poses. Keep
            # saved geometry intact and validate its map bounds only.
            raw = dict(task_id=task.task_id, task_type=task.task_type,
                       target=task.target, params=task.params,
                       min_units=task.min_units, max_units=task.max_units)
            for point in task_boundary_points(raw):
                x, y = point[:2]
                if not (bounds[0]+5 <= x <= bounds[2]-5 and bounds[1]+5 <= y <= bounds[3]-5):
                    raise ValueError('任务 %s 超出地图运行区' % task.task_id)


def _local_grid_candidates(bounds, center, radius, *, step=5.0, margin=5.0):
    """Yield the shared deployment grid inside a local square around center."""
    grid_x0 = math.ceil((float(bounds[0]) + margin) / step) * step
    grid_y0 = math.ceil((float(bounds[1]) + margin) / step) * step
    x0 = max(float(bounds[0]) + margin, center[0] - radius)
    x1 = min(float(bounds[2]) - margin, center[0] + radius)
    y0 = max(float(bounds[1]) + margin, center[1] - radius)
    y1 = min(float(bounds[3]) - margin, center[1] + radius)
    first_x = math.ceil((x0 - grid_x0) / step)
    last_x = math.floor((x1 - grid_x0) / step)
    first_y = math.ceil((y0 - grid_y0) / step)
    last_y = math.floor((y1 - grid_y0) / step)
    for ix in range(first_x, last_x + 1):
        x = round(grid_x0 + ix * step, 3)
        for iy in range(first_y, last_y + 1):
            yield x, round(grid_y0 + iy * step, 3)


def ensure_takeoff_clearance(formation, bounds, required_per_class=4):
    """Quadrotors hover on return; no takeoff/recovery pad is required."""
    return formation

def ensure_ground_recovery_clearance(formation, bounds):
    """Keep maneuvering space around parked ground members on new full-map runs."""
    from motion_contract import envelope
    from .profile_configuration import resolved_profile
    shapes={k:resolved_profile(k,(formation.get('meta') or {}).get('platform_parameter_overrides'))['envelope'] for k in ('UGV','TANK')}
    from .random_tasks import _prepare_obstacles, _point_is_clear
    units=[u for u in formation['formation']['units'] if u['platform_class'] in ('UGV','TANK')]
    zones=_prepare_obstacles([z['area']['polygon'] for z in formation.get('constraints',[])
        if z.get('type')=='no_go' and z.get('applies_to','ground') in ('ground','all')])
    largest=max((float(shapes[u['platform_class']]['footprint_radius_m']) for u in units),default=0)
    selected=[]
    for unit in units:
        radius=float(shapes[unit['platform_class']]['footprint_radius_m'])
        pad=radius+largest+1
        raw=unit['position'];home=(raw['x'],raw['y']) if isinstance(raw,dict) else tuple(raw)
        def legal(point):
            return (bounds[0]+pad<=point[0]<=bounds[2]-pad and bounds[1]+pad<=point[1]<=bounds[3]-pad
                and all(math.dist(point,q)>=2*(radius+r)+2 for q,r in selected)
                and _point_is_clear(point,zones,pad))
        chosen=home if legal(home) else None
        for distance in (40,80,160,320,640,1280):
            if chosen is not None:break
            pool=sorted(_local_grid_candidates(bounds,home,distance,step=5),
                        key=lambda p:(math.dist(p,home),p))
            chosen=next((point for point in pool if legal(point)),None)
        if chosen is None:raise ValueError('无法为%s找到保留返航通道的停车点'%unit['unit_id'])
        unit['position']=dict(x=chosen[0],y=chosen[1]);selected.append((chosen,radius))
    formation.setdefault('meta',{})['ground_recovery_deployment']={'algorithm':'free-parking-lanes-v1'}
    return formation


def deploy_fleet(formation, doc):
    """Translate a legacy template's initial fleet to distinct clear road points.

    Called only on a first switch from another map. Existing mesh-map edits and
    replay/live snapshots are never silently moved.
    """
    from .geometry import point_in_polygon, point_segment_distance
    bounds = doc['bounds']
    from .random_tasks import _prepare_obstacles, _point_is_clear
    from motion_contract import envelope
    from .profile_configuration import resolved_profile
    shapes={k:resolved_profile(k,(formation.get('meta') or {}).get('platform_parameter_overrides'))['envelope'] for k in ('UGV','TANK','PLANE','QUAV')}
    constraints = [z for z in formation['constraints']
                   if z.get('type') == 'no_go']
    zone_cache = {}

    def scoped_zones(unit):
        """Ground polygons for ground units; height-scoped ones for aircraft."""
        is_air = unit['platform_class'] in ('PLANE', 'QUAV')
        altitude = (float(unit.get('altitude_m') or 0.0)
                    if is_air else 0.0)
        key = (is_air, altitude)
        if key not in zone_cache:
            polygons = []
            for zone in constraints:
                scope = zone.get('applies_to', 'ground')
                if is_air and scope == 'ground':
                    continue
                if not is_air and scope == 'air':
                    continue
                if (is_air and scope == 'all'
                        and zone.get('height_m') is not None
                        and altitude > float(zone['height_m'])):
                    continue
                raw = zone.get('area') or {}
                polygon = raw.get('polygon') if isinstance(raw, dict) else raw
                if polygon:
                    polygons.append(polygon)
            zone_cache[key] = _prepare_obstacles(polygons)
        return zone_cache[key]

    ground_key = (False, 0.0)
    if ground_key not in zone_cache:
        polygons = []
        for zone in constraints:
            scope = zone.get('applies_to', 'ground')
            if scope not in ('ground', 'all'):
                continue
            raw = zone.get('area') or {}
            polygon = raw.get('polygon') if isinstance(raw, dict) else raw
            if polygon:
                polygons.append(polygon)
        zone_cache[ground_key] = _prepare_obstacles(polygons)
    ground_zones = zone_cache[ground_key]

    nodes = [tuple(p) for p in doc.get('nodes', ())
             if bounds[0]+5 <= p[0] <= bounds[2]-5
             and bounds[1]+5 <= p[1] <= bounds[3]-5]
    anchor = (min(nodes, key=lambda p: (math.dist(p, (-160, -160)), p))
              if nodes else ((bounds[0]+bounds[2])/2.0,
                             (bounds[1]+bounds[3])/2.0))
    nodes.sort(key=lambda point: (math.dist(point, anchor), point))
    grid_radius = max(bounds[2]-bounds[0], bounds[3]-bounds[1])
    grid = None
    # Once a location fails separation it can never become valid as this
    # deployment grows. Resume each class/altitude scan at its next candidate.
    remaining_nodes = {}
    remaining_grid = {}
    selected = {'ground': [], 'air': []}
    selected_all = []
    for unit in formation['formation']['units']:
        is_air = unit['platform_class'] in ('PLANE', 'QUAV')
        bucket = selected['air' if is_air else 'ground']
        shape=shapes[unit['platform_class']]
        # Home points must hold the real platform footprint even when a
        # legacy input has not set enforce_platform_profiles yet.  A 2 m
        # generic clearance let 11 m tanks spawn against buildings.
        radius=float(shape['footprint_radius_m'])
        zones = scoped_zones(unit)

        kind = unit['platform_class']

        def separated(point):
            return all(
                math.dist(point, old) >= max(
                    4.5,
                    radius + old_radius + 10.0,
                )
                for old, old_radius in bucket
            ) and all(
                math.dist(point, old) >= (
                    max(4.5, radius + old_radius + 0.5)
                    if 'QUAV' in (kind, old_kind) else 4.5)
                for old, old_radius, old_kind in selected_all)

        cache_key = (kind, is_air, radius, float(unit.get('altitude_m') or 0.0))
        def first_legal(candidates):
            for p in candidates:
                if (bounds[0]+radius <= p[0] <= bounds[2]-radius
                        and bounds[1]+radius <= p[1] <= bounds[3]-radius
                        and separated(p) and _point_is_clear(p, zones, radius)
                        and (kind != 'QUAV' or _point_is_clear(p, ground_zones, radius))):
                    return p
            return None

        point = first_legal(remaining_nodes.setdefault(cache_key, iter(nodes)))
        if point is None:
            if grid is None:
                grid = sorted(_local_grid_candidates(bounds, anchor, grid_radius, step=20),
                              key=lambda p: (math.dist(p, anchor), p))
            point = first_legal(remaining_grid.setdefault(cache_key, iter(grid)))
        if point is None:
            raise ValueError('合法出发点不足，无法部署全部平台')
        bucket.append((point, radius))
        selected_all.append((point, radius, kind))
        unit['position'] = dict(x=point[0], y=point[1])
    formation.setdefault('meta', {})['mesh_deployment'] = dict(
        algorithm='clear-home-footprints-v2', minimum_separation_m=4.5,
        horizontal_clearance_margin_m=10.0)
