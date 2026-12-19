"""Derive reachable task seats while preserving authored task geometry."""
import math
from .geometry import point_in_polygon
from .message import target_point
from .platform_profiles import envelope_for


def access_point(router,point,platform,region=None,limit=None,occupied=()):
    """Check bounded edge/ring candidates; connectivity uses the cached grid."""
    point=tuple(map(float,point));air=platform.is_air;z=platform.altitude_m if air else 0.0
    free=lambda p:router.profile_segment_free(p,p,platform,z,z)
    if free(point):return point
    radius=float(envelope_for(platform.platform_class)['footprint_radius_m'])
    def separated(q):
        return all(math.dist(q,p)>radius+r+router.margin_m
                   for p,r,domain in occupied if domain==air)
    clearance=max(radius,float(router.margin_m))+max(.25,float(router.cell_m)*.75)
    candidates=[]
    for polygon in router._obstacles_for(air,z if air else None):
        for a,b in zip(polygon,polygon[1:]+polygon[:1]):
            dx,dy=b[0]-a[0],b[1]-a[1];size=math.hypot(dx,dy)
            if size<1e-8:continue
            u=max(0,min(1,((point[0]-a[0])*dx+(point[1]-a[1])*dy)/(size*size)))
            q=(a[0]+u*dx,a[1]+u*dy)
            for sign in (-1,1):candidates.append((q[0]+sign*clearance*dy/size,q[1]-sign*clearance*dx/size))
    for ring in range(1,17):
        distance=clearance*ring
        for i in range(24):
            a=2*math.pi*i/24;candidates.append((point[0]+distance*math.cos(a),point[1]+distance*math.sin(a)))
    candidates.sort(key=lambda q:(math.dist(q,point),q))
    for q in candidates:
        if limit is not None and math.dist(q,point)>limit:continue
        if region and not point_in_polygon(q,region):continue
        if not free(q):continue
        scoped=router.profile_router(platform)
        q=scoped.nearest_free(q,is_air=air,altitude_m=z if air else None)
        if limit is not None and math.dist(q,point)>limit:continue
        if region and not point_in_polygon(q,region):continue
        if separated(q) and free(q) and router.connected_points(tuple(v*router.scale for v in platform.position),q,platform):return q
    return None


def project_task_access(scenario,subtasks):
    for slot in subtasks:
        for key in ('task_access_points','task_access_failures'):
            if isinstance((scenario.meta or {}).get(key),dict):scenario.meta[key].pop(slot.subtask_id,None)
    if not (scenario.meta or {}).get('enforce_platform_profiles'):return subtasks
    if (scenario.meta or {}).get('ground_road_mode')=='strict':return subtasks
    from .routing import Router
    # All candidates of a given class use the same canonical envelope here.
    # Keep only the scalar for this projection, never cache a platform instance.
    radii = {}
    def footprint(platform):
        kind = platform.platform_class
        if kind not in radii:
            radii[kind] = envelope_for(kind)['footprint_radius_m']
        return radii[kind]

    records={};occupied=[];router=getattr(scenario,'_task_access_router',None)
    for slot in subtasks:
        if not any(k in slot.target for k in ('point','key_point')):continue
        platforms=[p for p in scenario.platforms if (not slot.pinned_unit or p.unit_id==slot.pinned_unit)
            and (not slot.pinned_class or p.platform_class==slot.pinned_class)
            and (not slot.required_domain or p.is_air==(slot.required_domain=='air'))
            and p.status=='READY'
            and all(p.capabilities.get(code,0)>=level for code,level in slot.required_capabilities.items())]
        if not platforms:continue
        platform=max(platforms,key=footprint)
        if router is None:
            router=Router(scenario,[]);scenario._task_access_router=router
        point=target_point(slot.target);scaled=tuple(v*scenario.cell_size_m for v in point)
        z=platform.altitude_m if platform.is_air else 0
        if router.profile_segment_free(scaled,scaled,platform,z,z):continue
        parent=next(t for t in scenario.tasks if t.task_id==slot.parent_task_id)
        region=next((parent.target[k] for k in ('area','patrol_area','defense_area','sector') if k in parent.target),None)
        if isinstance(region,dict):region=region.get('polygon')
        if region:region=[tuple(v*scenario.cell_size_m for v in q) for q in region]
        # Exterior boundary/standoff seats retain their original outside-area role.
        if region and not point_in_polygon(scaled,region):region=None
        effect=parent.params.get('effect',{})
        kind=effect.get('kind') if isinstance(effect,dict) else effect if isinstance(effect,str) else None
        limit=(float(parent.params.get('objective_radius',8))*scenario.cell_size_m
               if parent.task_type=='T-ASL' and kind=='seize' else None)
        chosen=access_point(router,scaled,platform,region,limit,occupied)
        if chosen is None:
            scenario.meta.setdefault('task_access_failures',{})[slot.subtask_id]='原目标及任务允许范围内均无满足平台尺寸、禁行约束和连通条件的接近点'
            continue
        after=[v/scenario.cell_size_m for v in chosen]
        occupied.append((chosen,float(footprint(platform)),platform.is_air))
        slot.target=dict(slot.target,**{('point' if 'point' in slot.target else 'key_point'):after})
        records[slot.subtask_id]=dict(parent_task_id=slot.parent_task_id,role=slot.role,
            before=list(point),after=after,platform_class=platform.platform_class,policy='region_entry' if region or limit else 'external_approach')
    if records:scenario.meta.setdefault('task_access_points',{}).update(records)
    return subtasks
