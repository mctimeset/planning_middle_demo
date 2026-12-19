"""Offline corridor inspection and smooth slot changes on one reference path."""
from interop.performance import timed
import math
from bisect import bisect_right
from vehicle_kinematics import limits_for, clamp_angle
from motion_contract import envelope

MIN_SHAPE_HOLD_M = 80.0
MIN_SHAPE_HOLD_S = 12.0
RECOVERY_CLEARANCE_RATIO = 1.25
RECOVERY_OBSERVATIONS = 2


def slots(shape,count,gap,lateral,side=-1):
    result=[]
    for n in range(count):
        k=(n+1)//2
        if shape=='wedge':f,l=-k*gap,(1 if n%2 else -1)*k*lateral if n else 0
        elif shape=='line':f,l=0,(1 if n%2 else -1)*k*lateral if n else 0
        elif shape=='fingertip':
            f,l=((0,0),(-gap,-side*lateral),(-gap,side*lateral),(-2*gap,2*side*lateral))[n]
        elif shape.startswith('echelon'):f,l=-n*gap,side*n*lateral
        else:f,l=-n*gap,0
        result.append((f,l,0.0))
    return result


def corridor_width(router, agents, point, tangent, max_width, samples=6):
    """沿法线两侧二分探测可通行半宽（有界采样，不做路由搜索）。

    返回 (left_clear, right_clear)：从中心线到最近不可通行处的距离，
    上界 max_width。只调用 profile_segment_free，代价 O(samples)。
    """
    nx, ny = -math.sin(tangent), math.cos(tangent)
    probe_agent = next(iter(agents.values()))
    from formation_motion import clear

    def side_clear(sign):
        lo, hi = 0.0, max_width
        edge = (point[0] + sign * nx * hi, point[1] + sign * ny * hi)
        if clear(router, probe_agent, point, edge):
            return hi
        for _ in range(samples):
            mid = (lo + hi) * 0.5
            edge = (point[0] + sign * nx * mid, point[1] + sign * ny * mid)
            if clear(router, probe_agent, point, edge):
                lo = mid
            else:
                hi = mid
        return lo

    return side_clear(-1.0), side_clear(1.0)


@timed('adapt')
def adapt_plan(plan,agents,router,merge=None,intent=None):
    """Bounded coarse tests; no Router.route call and no per-tick inspection."""
    from formation_motion import _at, sample, clear, length, thin_path, isolate_straights
    if intent is not None:
        intent = str(intent).strip().lower()
        if intent not in ('search', 'transit'):
            raise ValueError("formation_intent 必须是 search/transit，收到 %r"
                             % intent)
    if len(agents)<2 or plan.join_searches:return plan
    order=list(plan.paths);count=len(order);reference=sample(plan.reference,8.0)
    arcs=[0.0]
    for a,b in zip(reference,reference[1:]):arcs.append(arcs[-1]+math.dist(a,b))
    total=arcs[-1];speed=plan.speed
    radius=max(envelope(a.kind)['footprint_radius_m'] for a in agents.values())
    gap=max(8.0,max(abs(v[0]) for v in plan.offsets.values())/max(1,count-1))
    lateral=max(2*radius+3.0,.65*gap)
    turn=max(limits_for(a,a.speed).min_turn_radius for a in agents.values())
    transition=max(40.0,5*speed,4*turn)
    hold=max(MIN_SHAPE_HOLD_M,MIN_SHAPE_HOLD_S*speed,transition)
    merge=max(merge or 0.0,transition,min(total*.65,count*gap*1.5))
    if total<merge+2*transition:return plan
    side=1 if sum(v[1] for v in plan.offsets.values())>0 else -1
    initial=plan.shape
    air=agents[order[0]].can_climb
    # 战术意图（可选，缺省行为不变）：'search' 优先传感器横向铺开的
    # 并排搜索线；'transit' 优先纵列通过；None 保持旧的几何偏好。
    intent=str(intent).lower() if intent else None
    sensor=max((float(getattr(a,'sensor_range_m',0.0) or 0.0)
                for a in agents.values()),default=0.0)
    if air:
        if intent=='search':
            preferred='line'
        elif intent=='transit':
            preferred='column'
        else:
            preferred='fingertip' if count==4 else 'echelon_left' if side>0 else 'echelon'
    else:
        preferred='column' if intent=='transit' else 'wedge'
    known={name:slots(name,count,gap,lateral,side) for name in ('column',preferred)}
    if not air or preferred=='line':known['line']=slots('line',count,gap,lateral,side)
    known[initial]=list(plan.offsets.values())
    checks=0; tested={}
    widths={}
    def width_at(station):
        key=round(station,3)
        if key not in widths:
            point=_at(reference,arcs,min(total,station))
            ahead=_at(reference,arcs,min(total,station+4))
            behind=_at(reference,arcs,max(0.0,station-4))
            tangent=math.atan2(ahead[1]-behind[1],ahead[0]-behind[0])
            left,right=corridor_width(router,agents,point,tangent,
                                      max(4*lateral,2*sensor or 4*lateral))
            widths[key]=(left,right)
        return widths[key]
    def point(s,f,l):
        p=_at(reference,arcs,max(0.0,min(total,s+f)))
        a=_at(reference,arcs,max(0.0,min(total,s+f-2)))
        b=_at(reference,arcs,max(0.0,min(total,s+f+2)))
        theta=math.atan2(b[1]-a[1],b[0]-a[0])
        return (p[0]-math.sin(theta)*l,p[1]+math.cos(theta)*l)
    def available(shape,s,margin=1.0):
        nonlocal checks
        if shape=='column':return True
        for d in (0.0,transition/2,transition,transition+count*gap):
            station=min(total,s+d)
            key=(shape,round(station,6),margin)
            if key in tested:
                if not tested[key]:return False
                continue
            a=_at(reference,arcs,max(0,station-8));b=_at(reference,arcs,station)
            c=_at(reference,arcs,min(total,station+8))
            bend=abs(clamp_angle(math.atan2(c[1]-b[1],c[0]-b[0])-math.atan2(b[1]-a[1],b[0]-a[0])))
            if math.dist(a,b)>1e-7 and math.dist(b,c)>1e-7 and bend>.25:
                tested[key]=False;return False
            for pid,(f,l,_) in zip(order,known[shape]):
                center=point(station,f,0);edge=point(station,f,l*margin)
                checks+=1
                if not clear(router,agents[pid],center,edge):
                    tested[key]=False;return False
            tested[key]=True
        return True
    step=max(20.0,transition/2)
    schedule=[];current=initial;last=-hold;streak=0;pending=None
    s=merge
    while s<total-transition:
        chosen=preferred
        reason_detail=None
        left,right=width_at(s)
        width=left+right
        if 'line' in known and available('line',s,1.7):
            chosen='line'
            reason_detail=dict(
                corridor_width_m=round(width,1),
                required_width_m=round(2*lateral*1.7,1),
                sensor_range_m=round(sensor,1) or None,
                rationale=('开阔走廊：横向并排铺开传感器覆盖'
                           if intent=='search' or not air
                           else '开阔走廊：并排搜索线可通行'))
        if not available(chosen,s,RECOVERY_CLEARANCE_RATIO):
            chosen='column'
            reason_detail=dict(
                corridor_width_m=round(width,1),
                required_width_m=round(2*lateral*RECOVERY_CLEARANCE_RATIO,1),
                rationale='走廊宽度不足：收拢为纵列，平台包络沿道路纵队通过')
        unsafe=not available(current,s)
        if chosen==current:streak=0;pending=None
        elif chosen=='column' and unsafe:
            schedule.append(dict(start_m=s,end_m=s+transition,from_shape=current,to_shape='column',reason='clearance',
                                 **(reason_detail or {})))
            current='column';last=s;pending=None;streak=0
        elif s-last>=hold:
            streak=streak+1 if pending==chosen else 1;pending=chosen
            if streak>=RECOVERY_OBSERVATIONS:
                schedule.append(dict(start_m=s,end_m=s+transition,from_shape=current,to_shape=chosen,reason='clearance_recovered',
                                     **(reason_detail or {})))
                current=chosen;last=s;pending=None;streak=0
        s+=step
    if not schedule:
        plan.clearance_checks=checks
        plan.layout_audit=dict(
            intent=intent,preferred=preferred,
            corridor_samples={key:dict(left_m=round(value[0],1),
                                       right_m=round(value[1],1))
                              for key,value in widths.items()},
            rationale=('保持初始队形：全程可通行' if preferred==initial
                       else '偏好队形未满足切换保持条件'))
        return plan
    def offsets_at(station):
        value=known[initial]
        for change in schedule:
            if station<change['start_m']:break
            old,new=known[change['from_shape']],known[change['to_shape']]
            u=max(0,min(1,(station-change['start_m'])/(change['end_m']-change['start_m'])))
            u=u*u*u*(10+u*(-15+6*u))
            value=[tuple(a[k]+u*(b[k]-a[k]) for k in range(3)) for a,b in zip(old,new)]
        return value
    paths={};maps={}
    # Preserve every original column corner and a bounded-density transition.
    stations=sorted(set(arcs+[min(total,x+rank*gap) for rank in range(count) for x in arcs]))
    for rank,pid in enumerate(order):
        agent=agents[pid];old_member,old_ref=plan.station_maps[pid]
        old_arcs=plan._arcs[pid]
        def original(s):
            i=min(len(old_ref)-2,max(0,bisect_right(old_ref,s)-1))
            u=max(0,min(1,(s-old_ref[i])/max(1e-9,old_ref[i+1]-old_ref[i])))
            own=old_member[i]+u*(old_member[i+1]-old_member[i])
            return _at(plan.paths[pid],old_arcs,own)
        route=[(agent.x,agent.y)];refs=[0.0]
        for station in stations[1:]:
            f,l,_=offsets_at(station)[rank]
            p=original(station) if station<=merge else point(station,f,l)
            if math.dist(route[-1],p)>1e-7:route.append(p);refs.append(station)
        if any(not clear(router,agent,a,b) for a,b in zip(route,route[1:])):
            plan.clearance_checks=checks;plan.adaptive_fallback='member_clearance'
            return plan
        reference_for={p:s for p,s in zip(route,refs)}
        route=thin_path(route,lambda a,b:clear(router,agent,a,b))
        sparse=route;expanded=isolate_straights(sparse);index=0;expanded_refs=[]
        for p in expanded:
            if p in reference_for:
                expanded_refs.append(reference_for[p])
                if index<len(sparse)-2 and p==sparse[index+1]:index+=1
                continue
            a,b=sparse[index:index+2];dx,dy=b[0]-a[0],b[1]-a[1]
            u=max(0,min(1,((p[0]-a[0])*dx+(p[1]-a[1])*dy)/max(1e-9,dx*dx+dy*dy)))
            expanded_refs.append(reference_for[a]+u*(reference_for[b]-reference_for[a]))
        route=expanded
        member=[0.0]
        for a,b in zip(route,route[1:]):member.append(member[-1]+math.dist(a,b))
        paths[pid]=route;maps[pid]=(member,expanded_refs)
    plan.paths=paths;plan.station_maps=maps
    plan.shape_schedule=schedule;plan.clearance_checks=checks;plan.preferred_shape=preferred
    plan.layout_audit=dict(
        intent=intent,preferred=preferred,
        corridor_samples={key:dict(left_m=round(value[0],1),
                                   right_m=round(value[1],1))
                          for key,value in widths.items()},
        rationale='按走廊宽度与任务意图在纵列/展开队形间切换')
    plan.slot_presets=known
    plan.__post_init__()
    return plan
