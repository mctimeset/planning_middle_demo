"""Shared transit corridors. Task decisions and completion criteria stay with behaviors.

One main reference search (or one dispatched route) per compatible transit
group. Short assembly connectors are checked once; station keeping and local
waiting never search. Task phase and region handoff both release the corridor.
"""
from interop.performance import timed
import math
from bisect import bisect_right
from dataclasses import dataclass, field
from types import SimpleNamespace

from vehicle_kinematics import limits_for, clamp_angle
from motion_contract import envelope

ASSEMBLY_LIMIT_S = 120.0
FORMATION_INTENTS = ('search', 'transit')


def _validated_intent(intent):
    """闭集校验任务意图；None 保持旧几何偏好。"""
    if intent is None:
        return None
    value = str(intent).strip().lower()
    if value not in FORMATION_INTENTS:
        raise ValueError(
            "formation_intent 必须是 %s，收到 %r"
            % ('/'.join(FORMATION_INTENTS), intent))
    return value


def length(path):
    return sum(math.dist(a, b) for a, b in zip(path, path[1:]))


def domain(agent):
    return agent.kind if agent.can_climb else 'ground'


def groups(agents):
    """Stable small crews keep fixed-offset columns usable for larger jobs."""
    result = {}
    for pid, agent in agents.items():
        result.setdefault(domain(agent), {})[pid] = agent
    batched = {}
    for key, crew in result.items():
        ordered = sorted(crew)
        # Balanced batches avoid leaving a single trailing member (5 -> 3+2).
        count = max(1, math.ceil(len(ordered)/4))
        for i in range(count):
            members = ordered[i*len(ordered)//count:(i+1)*len(ordered)//count]
            batched[key if count == 1 else '%s:%d' % (key,i+1)] = {p:crew[p] for p in members}
    return batched


def route_document(path):
    path = [list(p) for p in path]
    return dict(path=path, length=length(path), straight_length=math.dist(path[0], path[-1]),
                straight_line_ok=len(path) == 2, min_clearance=None,
                route_source='formation_route', mode='formation_route')


def plan_fields(plan):
    return dict(formation_id=plan.formation_id,leader=plan.leader,
                members=list(plan.paths),shape=plan.shape,reference_path=plan.reference,
                offsets=plan.offsets,main_searches=plan.searches,join_searches=plan.join_searches,
                preferred_shape=plan.preferred_shape,shape_schedule=plan.shape_schedule,
                layout_audit=plan.layout_audit,
                clearance_checks=plan.clearance_checks)


def sample(path, spacing=8.0):
    """Bounded-density arc samples, including every original corner."""
    out = [tuple(path[0])]
    for a, b in zip(path, path[1:]):
        d = math.dist(a, b)
        n = max(1, math.ceil(d / spacing))
        out.extend(tuple(a[k] + (b[k]-a[k])*i/n for k in range(2))
                   for i in range(1, n+1))
    return out


def prefix(path, cut):
    out = [tuple(path[0])]
    for a, b in zip(path, path[1:]):
        d = math.dist(a, b)
        if d > cut:
            out.append(tuple(a[k]+(b[k]-a[k])*cut/d for k in range(2)))
            break
        out.append(tuple(b)); cut -= d
    return out


def clear(router, agent, a, b):
    if router is None:
        return True
    check = getattr(router, 'profile_segment_free', None)
    if check:
        return check(a, b, agent, agent.z, agent.z)
    return router.segment_free(a, b)


def handoff_distance(agent):
    lim=limits_for(agent,agent.speed)
    if not lim.can_pivot:return max(2.0,agent.speed*.5)
    # Hand back before braking for a temporary corridor endpoint. The next
    # original task/recovery path then continues with the real current speed.
    v=max(0.0,getattr(agent,'ground_v',0.0))
    return max(2.0,v*v/(2*lim.max_decel)+v*.2+2.0)


def thin_path(points, free, tolerance=.15):
    """Remove redundant samples before the existing continuous-curve fitter.

    Retaining hundreds of collinear offset samples makes the fitter repeatedly
    certify the same straight corridor. Every shortened chord is revalidated.
    """
    if len(points)<=2:return points
    a,b=points[0],points[-1];dx,dy=b[0]-a[0],b[1]-a[1];d2=dx*dx+dy*dy
    worst,index=0.0,len(points)//2
    for i,p in enumerate(points[1:-1],1):
        u=max(0.0,min(1.0,((p[0]-a[0])*dx+(p[1]-a[1])*dy)/d2)) if d2 else 0
        error=math.hypot(p[0]-a[0]-u*dx,p[1]-a[1]-u*dy)
        if error>worst:worst,index=error,i
    if worst<=tolerance and free(a,b):return [a,b]
    return thin_path(points[:index+1],free,tolerance)[:-1]+thin_path(points[index:],free,tolerance)


def isolate_straights(path):
    """Keep long straight middles exactly straight in the shared quintic fitter.

    Adjacent curved knots otherwise spread tiny nonzero derivatives across a
    kilometre segment, forcing a metre-by-metre certificate of that whole leg.
    Inserted collinear points preserve the generated polyline exactly.
    """
    out=[path[0]]
    for a,b in zip(path,path[1:]):
        d=math.dist(a,b)
        if d>80:
            for u in (20/d,1-20/d):
                out.append(tuple(a[k]+(b[k]-a[k])*u for k in range(2)))
        out.append(b)
    return out


@dataclass
class FormationPlan:
    formation_id: str
    leader: str
    reference: list
    paths: dict
    offsets: dict
    speed: float
    shape: str
    searches: int = 0
    station_maps: dict = field(default_factory=dict)
    join_arcs: dict = field(default_factory=dict)
    join_searches: int = 0
    assembled: bool = True
    released: set = field(default_factory=set)
    documents: dict = field(default_factory=dict)
    _token: object = None
    _projected: dict = field(default_factory=dict)
    _hints: dict = field(default_factory=dict)
    _arcs: dict = field(default_factory=dict)
    preferred_shape: str = ''
    shape_schedule: list = field(default_factory=list)
    clearance_checks: int = 0
    shape_events: list = field(default_factory=list)
    slot_presets: dict = field(default_factory=dict)
    layout_audit: dict = field(default_factory=dict)
    _shape_cursor: int = 0

    def __post_init__(self):
        self.documents={p:route_document(path) for p,path in self.paths.items()}
        for pid,path in self.paths.items():
            arcs=[0.0]
            for a,b in zip(path,path[1:]):arcs.append(arcs[-1]+math.dist(a,b))
            self._arcs[pid]=arcs

    def project(self,pid,point):
        path=self.paths[pid];arcs=self._arcs[pid]
        hint=self._hints.get(pid,0);best=(float('inf'),hint,0.0)
        for i in range(max(0,hint-2),min(len(path)-1,hint+14)):
            a,b=path[i:i+2];dx,dy=b[0]-a[0],b[1]-a[1];d2=dx*dx+dy*dy
            u=max(0.0,min(1.0,((point[0]-a[0])*dx+(point[1]-a[1])*dy)/d2)) if d2 else 0
            err=math.hypot(point[0]-a[0]-u*dx,point[1]-a[1]-u*dy)
            if err<best[0]:best=(err,i,u)
        error,i,u=best;self._hints[pid]=i
        return arcs[i]+u*(arcs[i+1]-arcs[i]),error

    def observe(self,peers,token):
        if self._token==token:return
        self._token=token
        self._projected={pid:self.project(pid,(a.x,a.y)) for pid,a in peers.items()
                         if pid in self.paths and pid not in self.released}
        if self._projected and self.shape_schedule:
            station=min(self.common_station(p,s)[0] for p,(s,_) in self._projected.items())
            while self._shape_cursor<len(self.shape_schedule) and station>=self.shape_schedule[self._shape_cursor]['end_m']:
                change=self.shape_schedule[self._shape_cursor]
                self.shape=change['to_shape'];self._shape_cursor+=1
                self.offsets=dict(zip(self.paths,self.slot_presets.get(self.shape,self.offsets.values())))
                self.shape_events.append(dict(change,station_m=station))
        if not self.assembled and self._projected:
            stations=[self.common_station(p,s)[0] for p,(s,_) in self._projected.items()]
            self.assembled = (all(s >= self.join_arcs.get(pid, 0.0)-2.0
                                   for pid,(s,_) in self._projected.items())
                              and max(stations)-min(stations)<=max(5.0,2*self.speed))

    def common_station(self,pid,own_arc):
        member,reference=self.station_maps[pid]
        i=min(len(member)-2,max(0,bisect_right(member,own_arc)-1))
        span=max(1e-9,member[i+1]-member[i])
        u=max(0.0,min(1.0,(own_arc-member[i])/span))
        ratio=span/max(1e-9,reference[i+1]-reference[i])
        return reference[i]+u*(reference[i+1]-reference[i]),ratio

    def speed_for(self, agent, peers, token=None):
        # Compare common stations, excluding the short, independently joined
        # approach. Slow the front rather than forcing the rear above its caps.
        if token is not None:self.observe(peers,token)
        observed=self._projected or {p:self.project(p,(a.x,a.y)) for p,a in peers.items()
                                    if p in self.paths and p not in self.released}
        mapped={p:self.common_station(p,s) for p,(s,_) in observed.items()}
        progress={p:s for p,(s,_) in mapped.items()}
        if not progress:
            return agent.speed
        own = progress.get(agent.pid, 0.0)
        lag = own-min(progress.values())
        limit = limits_for(agent, agent.speed)
        reference_speed=min(peers[p].speed/max(.05,mapped[p][1]) for p in progress)
        # A parked tail slot can block the connector of a late member. Keep
        # assembly rolling slowly until all members join the common corridor.
        floor=.3 if not self.assembled else .5
        wanted = min(agent.speed,reference_speed*mapped[agent.pid][1]) * max(floor, 1.0-max(0.0,lag-2.0)/max(20.0, self.speed*3))
        return max(limit.min_continuous_speed, min(agent.speed, wanted))


def _offset_plan(agents, goals, router, formation_id, reference=None, release_m=0.0):
    """Return a validated fixed-slot corridor, or None for the existing fallback.

    Short, scattered, incompatible, or obstructed joins retain independent
    navigation. Spacing changes validate the same reference, never re-search it.
    """
    if len(agents) < 2 or len({domain(a) for a in agents.values()}) != 1:
        return None
    if any(pid not in goals for pid in agents):
        return None
    vmax = min(a.speed for a in agents.values())
    vmin = max(limits_for(a, a.speed).min_continuous_speed for a in agents.values())
    if vmax < vmin or vmax <= 0:
        return None
    center = tuple(sum(goals[p][i] for p in agents)/len(agents) for i in range(2))
    leader = min(agents, key=lambda p: (math.dist((agents[p].x, agents[p].y), center), p))
    first = agents[leader]
    start, goal = (first.x, first.y), tuple(goals[leader])
    radius = max(envelope(a)['footprint_radius_m'] for a in agents.values())
    spacing = max(8.0, 2*radius+2.0)
    if first.can_climb and limits_for(first,first.speed).can_pivot:
        # The lateral lane must exceed both bodies plus the traffic margin;
        # a barely tangent echelon is continually throttled during a turn.
        spacing=max(spacing,(2*radius+3.0)/.65)
    if not first.can_climb:
        decel=min(limits_for(a,a.speed).max_decel for a in agents.values())
        spacing=max(spacing,vmax*vmax/(2*decel)+2*radius+vmax*.1+1)
    span = max(math.dist(start, (a.x, a.y)) for a in agents.values())
    distance = math.dist(start, goal)
    if distance < max(100.0, span*2.5, spacing*len(agents)*2):
        return None
    searches = 0
    try:
        if reference and math.dist(reference[0], start) < 2.0 and math.dist(reference[-1], goal) < 5.0:
            path = list(reference)
        elif router:
            searches = 1
            path = (router.route(start, goal, first.can_climb,
                                 altitude_m=first.z, platform=first).path
                    if hasattr(router, 'route') else router.plan(start, goal, densify=0)['path'])
        else:
            path = [start, goal]
    except ValueError:
        return None
    cut = length(path)-max(0.0, release_m)
    if cut < max(50.0, span*1.5):
        return None
    path = sample(prefix(path, cut))
    if len(path) < 2:
        return None
    reference_arcs=[0.0]
    for a,b in zip(path,path[1:]):reference_arcs.append(reference_arcs[-1]+math.dist(a,b))
    heading = math.atan2(path[1][1]-path[0][1], path[1][0]-path[0][0])
    # A forward-only member must join a forward corridor. A U-turn at its
    # current pose creates a long orbit instead of a short formation join.
    if any(not limits_for(a,a.speed).can_pivot
           and abs(clamp_angle(heading-a.yaw))>math.pi/3 for a in agents.values()):
        return None
    # Order actual positions from front to rear to keep joins short.
    order = sorted(agents, key=lambda p: (-((agents[p].x-start[0])*math.cos(heading)
                   +(agents[p].y-start[1])*math.sin(heading)), p))
    if order[0] != leader:
        order.remove(leader); order.insert(0, leader)
    air = first.can_climb
    lateral = sum(-(a.x-start[0])*math.sin(heading)+(a.y-start[1])*math.cos(heading)
                  for a in agents.values())
    side = 1.0 if lateral > 0 else -1.0
    for shape, gap in ([('echelon', spacing), ('echelon', max(2*radius+.8, .8*spacing)),
                        ('column', spacing)] if air else [('column', spacing)]):
        paths, offsets, station_maps = {}, {}, {}
        for rank, pid in enumerate(order):
            agent = agents[pid]
            dx, dy = -rank*gap, side*rank*gap*.65 if shape == 'echelon' else 0.0
            initial_dx = (agent.x-start[0])*math.cos(heading)+(agent.y-start[1])*math.sin(heading)
            initial_dy = -(agent.x-start[0])*math.sin(heading)+(agent.y-start[1])*math.cos(heading)
            join = math.hypot(dx-initial_dx,dy-initial_dy)
            blend = min(cut*.65,max(20.0,join*3,
                        4*limits_for(agent,agent.speed).min_turn_radius if air else 20.0))
            shifted = []
            arc = 0.0
            for i, point in enumerate(path):
                if i:arc += math.dist(path[i-1],point)
                a = path[max(0, i-1)]; b = path[min(len(path)-1, i+1)]
                angle = math.atan2(b[1]-a[1], b[0]-a[0])
                u=min(1.0,arc/max(blend,1e-9));u=u*u*(3-2*u)
                ox=initial_dx+(dx-initial_dx)*u;oy=initial_dy+(dy-initial_dy)*u
                shifted.append((point[0]+math.cos(angle)*ox-math.sin(angle)*oy,
                                point[1]+math.sin(angle)*ox+math.cos(angle)*oy))
            route,member_arcs,ref_arcs=[(agent.x,agent.y)],[0.0],[0.0]
            for point,ref_arc in zip(shifted[1:],reference_arcs[1:]):
                d=math.dist(route[-1],point)
                if d>1e-7:
                    route.append(point);member_arcs.append(member_arcs[-1]+d);ref_arcs.append(ref_arc)
            if (join > min(150.0, .3*cut)
                    or any(not clear(router, agent, a, b) for a,b in zip(route, route[1:]))):
                break
            route=thin_path(route,lambda a,b:clear(router,agent,a,b))
            route=isolate_straights(route)
            paths[pid] = route; offsets[pid] = (dx, dy, 0.0)
            station_maps[pid]=(member_arcs,ref_arcs)
        if len(paths) == len(agents):
            plan = FormationPlan(formation_id, leader, path, paths, offsets,
                                 vmax, 'echelon_left' if shape=='echelon' and side>0 else shape, searches,
                                 station_maps=station_maps)
            return plan
    return None


def _at(path, arcs, station):
    """Arc position, with a tangent extension only before the initial knot."""
    i=min(len(path)-2,max(0,bisect_right(arcs,station)-1))
    a,b=path[i:i+2]; d=max(1e-9,arcs[i+1]-arcs[i])
    u=(station-arcs[i])/d
    return (a[0]+u*(b[0]-a[0]),a[1]+u*(b[1]-a[1]))


@timed('formation')
def build_plan(agents, goals, router, formation_id, reference=None, release_m=0.0,
               intent=None):
    """One trunk search, fixed slots, and bounded short assembly connectors.

    Ground columns use arc lag on the trunk, so an offset never cuts across
    the inside of a building corner. Air crews first try the echelon fitter.
    A failed lateral fit uses the same trunk as a column; it never re-searches
    the complete route for each member.
    """
    intent = _validated_intent(intent)
    if len(agents)<2 or len({domain(a) for a in agents.values()})!=1:
        return None
    if any(p not in goals for p in agents):return None
    speed=min(a.speed for a in agents.values())
    if speed<=0 or speed<max(limits_for(a,a.speed).min_continuous_speed for a in agents.values()):return None
    center=tuple(sum(goals[p][i] for p in agents)/len(agents) for i in range(2))
    # Plan the trunk for the widest body in a mixed ground crew.
    leader=min(agents,key=lambda p:(-envelope(agents[p])['footprint_radius_m'],
        math.dist((agents[p].x,agents[p].y),center),p))
    first=agents[leader];start=(first.x,first.y);goal=tuple(goals[leader])
    searches=0
    try:
        if reference and math.dist(reference[0],start)<2 and math.dist(reference[-1],goal)<5:
            trunk=list(reference)
        elif router:
            searches=1
            trunk=(router.route(start,goal,first.can_climb,altitude_m=first.z,platform=first).path
                   if hasattr(router,'route') else router.plan(start,goal,densify=0)['path'])
        else:trunk=[start,goal]
    except ValueError:return None
    if first.can_climb:
        fitted=_offset_plan(agents,goals,router,formation_id,reference=trunk,release_m=release_m)
        if fitted:
            fitted.searches=searches
            from adaptive_formation import adapt_plan
            return adapt_plan(fitted,agents,router,intent=intent)
    cut=length(trunk)-max(0.0,release_m)
    radius=max(envelope(a)['footprint_radius_m'] for a in agents.values())
    decel=min(limits_for(a,a.speed).max_decel for a in agents.values())
    gap=max(8.0,2*radius+2,speed*speed/(2*decel)+2*radius+speed*.1+1)
    if cut<max(50.0,gap*len(agents)+15):return None
    trunk=sample(prefix(trunk,cut));arcs=[0.0]
    for a,b in zip(trunk,trunk[1:]):arcs.append(arcs[-1]+math.dist(a,b))
    heading=math.atan2(trunk[1][1]-start[1],trunk[1][0]-start[0])
    if any(not limits_for(a,a.speed).can_pivot and abs(clamp_angle(heading-a.yaw))>math.pi/3 for a in agents.values()):return None
    order=sorted(agents,key=lambda p:(-((agents[p].x-start[0])*math.cos(heading)
        +(agents[p].y-start[1])*math.sin(heading)),p))
    order.remove(leader);order.insert(0,leader)
    span=max(math.dist(start,(a.x,a.y)) for a in agents.values())
    merge=min(cut*.65,max(40.0,span*.8,gap*len(agents)*1.5))
    paths={};offsets={};maps={};join_arcs={};join_searches=0
    for rank,pid in enumerate(order):
        a=agents[pid];lag=rank*gap
        if merge-lag<5:return None
        # Lagged sampling must include every trunk corner at (corner+lag).
        # Otherwise an 8 m chord can clip the inside of that exact corner.
        stations=sorted(set(arcs+[s+lag for s in arcs if 0<s+lag<cut]+[merge]))
        # Try a gradual merge with no additional search first.
        dx=(a.x-start[0])*math.cos(heading)+(a.y-start[1])*math.sin(heading)
        dy=-(a.x-start[0])*math.sin(heading)+(a.y-start[1])*math.cos(heading)
        route=[(a.x,a.y)];mapped=[0.0]
        for station in stations[1:]:
            u=min(1.0,station/merge);u=u*u*(3-2*u)
            along=station+dx*(1-u)-lag*u
            point=_at(trunk,arcs,along)
            v=_at(trunk,arcs,min(cut,along+1));w=_at(trunk,arcs,along-1)
            yaw=math.atan2(v[1]-w[1],v[0]-w[0])
            point=(point[0]-math.sin(yaw)*dy*(1-u),point[1]+math.cos(yaw)*dy*(1-u))
            if math.dist(route[-1],point)>1e-7:route.append(point);mapped.append(station)
        joined=0.0
        if any(not clear(router,a,x,y) for x,y in zip(route,route[1:])):
            # Scattered posts cannot be blended through intervening buildings.
            # Connect once to a slot on the already planned trunk instead.
            seat=_at(trunk,arcs,merge-lag)
            try:
                if clear(router,a,(a.x,a.y),seat):connector=[(a.x,a.y),seat]
                elif router:
                    join_searches+=1
                    connector=(router.route((a.x,a.y),seat,a.can_climb,altitude_m=a.z,platform=a).path
                               if hasattr(router,'route') else router.plan((a.x,a.y),seat,densify=0)['path'])
                else:return None
            except ValueError:return None
            joined=length(connector)
            if joined>max(400.0,cut*.75):return None
            route=list(connector);ca=[0.0]
            for x,y in zip(route,route[1:]):ca.append(ca[-1]+math.dist(x,y))
            mapped=[merge-joined+s for s in ca]
            for station in stations:
                if station>merge:
                    route.append(_at(trunk,arcs,station-lag));mapped.append(station)
            join_arcs[pid]=joined
        member=[0.0]
        for x,y in zip(route,route[1:]):member.append(member[-1]+math.dist(x,y))
        if any(not clear(router,a,x,y) for x,y in zip(route,route[1:])):return None
        paths[pid]=isolate_straights(thin_path(route,lambda x,y:clear(router,a,x,y)))
        offsets[pid]=(-lag,0.0,0.0);maps[pid]=(member,mapped)
    # If any member needs a feeder, everybody gathers at the corresponding
    # common station. Otherwise the original rolling merge keeps full speed.
    if join_arcs:
        for pid in paths:
            if pid not in join_arcs:
                member,ref=maps[pid];i=min(range(len(ref)),key=lambda j:abs(ref[j]-merge))
                join_arcs[pid]=member[i]
    plan=FormationPlan(formation_id,leader,trunk,paths,offsets,speed,'column',searches,
                         station_maps=maps,join_arcs=join_arcs,join_searches=join_searches,
                         assembled=not bool(join_arcs))
    from adaptive_formation import adapt_plan
    return adapt_plan(plan,agents,router,merge,intent=intent)


def _points(value):
    if isinstance(value, dict):
        for child in value.values():
            yield from _points(child)
    elif isinstance(value, (list, tuple)):
        if len(value) >= 2 and all(type(x) in (int, float) for x in value[:2]):
            yield tuple(value[:2])
        else:
            for child in value:
                yield from _points(child)


class IngressFormation:
    """Only override motion outside the full task envelope, one attempt only."""
    def __init__(self, runner, planned=None):
        self.runner = runner
        self.planned = planned or {}
        self.plans = []
        self.attempted = False
        self.waits = {}
        self.waited = set()
        self.states = {}
        self.fallbacks = []
        behavior = runner.behavior
        self.center = tuple(behavior.site)
        points = []
        for key in ('area', 'positions', 'waypoints', 'staging_center',
                    'staging_by_pid', 'objective_by_pid', 'assessment_post'):
            points.extend(_points(behavior.params.get(key)))
        points.extend(getattr(behavior, 'loop', []) or [])
        self.radius = max([math.dist(self.center, p) for p in points]+[20.0])

    def adopt_transfer(self, document):
        """Execute the validated wave plan that crossed the command boundary."""
        plan = FormationPlan(**document)
        runner = self.runner
        if not set(plan.paths) <= set(runner.agents):
            raise ValueError('transfer_formation_missing_members')
        for pid,path in plan.paths.items():
            agent = runner.agents[pid]
            router = runner._air_router() if agent.can_climb else getattr(runner.nav,'route_router',None)
            if not all(clear(router,agent,a,b) for a,b in zip(path,path[1:])):
                raise ValueError('transfer_formation_route_invalid: '+pid)
        self.attempted = True
        plan.started_at = runner.time
        self.plans.append(plan)
        runner.events.append(dict(kind='formation_assembly_started',t=runner.time,
            job_id=runner._job,stage='outbound',source='wave_transfer',
            formation_id=plan.formation_id,members=list(plan.paths)))

    def update(self, targets, t, done=False):
        runner = self.runner
        phases=getattr(runner.behavior,'formation_ingress_phases',None)
        task_active=phases is not None and runner.behavior.phase not in phases
        if task_active:
            self.attempted=True
        if not self.attempted and not done and not task_active:
            if not self.planned and not any(target is not None for target in targets.values()):
                return {}
            self.attempted = True
            for key, crew in groups(runner.agents).items():
                margin = max(30.0, max(a.speed for a in crew.values()))
                crew = {p:a for p,a in crew.items()
                        if (self.planned.get(p) or targets.get(p) is not None)
                        and math.dist((a.x,a.y),self.center)>self.radius+margin}
                if len(crew) < 2:
                    continue
                # Leave a short fan-out corridor before the task boundary.
                # Releasing a dense column on the boundary itself can make
                # independent search/station routes contend for the same cell.
                router = runner._air_router() if next(iter(crew.values())).can_climb else getattr(runner.nav, 'route_router', None)
                leader = min(crew, key=lambda p:(math.dist((crew[p].x,crew[p].y), self.center), p))
                # A task look-ahead can point to the next short moving leg.
                # The dispatched route ends at a stable ingress station.
                goals={p:(self.planned[p][-1] if self.planned.get(p) else targets[p]) for p in crew}
                # 任务意图透传（可选 params.formation_intent）：缺省不注入，
                # 保持旧的几何偏好；显式 'search'/'transit' 才改变布局偏好。
                intent = getattr(runner.behavior, 'params', {}).get(
                    'formation_intent')
                plan = build_plan(crew, goals, router,
                                  runner._job+':out:'+key,
                                  reference=self.planned.get(leader),
                                  release_m=self.radius+margin,
                                  intent=intent)
                if plan:
                    self.plans.append(plan)
                    plan.started_at=t
                    runner.events.append(dict(kind='formation_assembly_started',job_id=runner._job,
                        t=t,stage='outbound',formation_id=plan.formation_id,members=list(plan.paths)))
                else:
                    self.fallbacks.append(key)
                    runner.events.append(dict(kind='formation_released',job_id=runner._job,t=t,
                        stage='outbound',formation_id=runner._job+':out:'+key,
                        reason='independent_geometry_fallback',members=list(crew)))
        overrides = {}
        for plan in self.plans:
            plan.observe(runner.agents,t)
            while plan.shape_events:
                runner.events.append(dict(kind='formation_shape_changed',job_id=runner._job,t=t,
                    formation_id=plan.formation_id,stage='outbound',**plan.shape_events.pop(0)))
            if plan.assembled and not getattr(plan,'assembled_event',False):
                plan.assembled_event=True
                runner.events.append(dict(kind='formation_assembled',job_id=runner._job,t=t,
                    stage='outbound',formation_id=plan.formation_id))
                runner.events.append(dict(kind='formation_started',job_id=runner._job,t=t,
                    stage='outbound',**plan_fields(plan)))
            for pid, path in plan.paths.items():
                if pid in plan.released:
                    continue
                agent = runner.agents.get(pid)
                if (agent is None or pid not in runner.behavior.pids
                        or pid in getattr(runner.behavior,'lost_pids',())):
                    plan.released.add(pid);self.states.pop(pid,None);continue
                end = math.dist((agent.x,agent.y), path[-1])
                s, off = plan._projected[pid]
                timeout = t-getattr(plan,'started_at',0.0) > length(path)/max(plan.speed, .1)*2+45
                timeout = timeout or (not plan.assembled and t-plan.started_at>ASSEMBLY_LIMIT_S)
                if (done or task_active or end <= handoff_distance(agent)
                        or math.dist((agent.x,agent.y),self.center) <= self.radius+agent.speed
                        or timeout or off > max(30.0, agent.speed*3)):
                    plan.released.add(pid)
                    self.states.pop(pid,None)
                    runner.events.append(dict(kind='formation_released',t=t,job_id=runner._job,
                        formation_id=plan.formation_id,pid=pid,
                        reason=('task_completed' if done else 'task_phase_started' if task_active else 'bounded_fallback'
                                if timeout or off > max(30.0,agent.speed*3) else 'task_handoff')))
                    continue
                self.states[pid]=dict(formation_id=plan.formation_id,
                    stage='outbound' if plan.assembled else 'outbound_assembly')
                overrides[pid] = (path[-1], plan.documents[pid],
                                  plan.speed_for(agent,runner.agents,t)/agent.speed)
        return overrides

    def arrival_waits(self, out, t):
        """Move only members explicitly put on hold by the existing task.

        No new readiness condition is introduced. On the very first task tick
        that removes the old hold, its original target is used again.
        """
        runner=self.runner
        waiting=set(getattr(runner.behavior,'cooperative_waiting_pids',()))
        if out.get('phase') != '机动' or out.get('done'):
            waiting.clear()
        for pid in list(self.waits):
            if pid not in waiting:
                runner.events.append(dict(kind='formation_wait_finished',job_id=runner._job,
                    t=t,pid=pid,reason='task_released'))
                wait=self.waits.pop(pid);agent=runner.agents.get(pid)
                if agent is not None:wait['loop'].finish(agent)
        overrides={}
        for pid in waiting:
            agent=runner.agents.get(pid)
            if agent is None:
                continue
            if pid not in self.waited:
                self.waited.add(pid)
                router=runner._air_router() if agent.can_climb else getattr(runner.nav,'route_router',None)
                from waiting_motion import build_wait_loop, router_bounds
                loop=build_wait_loop(agent,lambda a,b:clear(router,agent,a,b),bounds=router_bounds(router),scale=2.0)
                if loop:
                    path=loop.path;loop.start(agent)
                    self.waits[pid]=dict(start=t,path=path,loop=loop,document=route_document(path))
                    runner.events.append(dict(kind='formation_wait_started',job_id=runner._job,
                        t=t,pid=pid,stage='arrival_wait',**loop.to_dict()))
            if pid in self.waits:
                wait=self.waits[pid];path=wait['path']
                overrides[pid]=(path[-1],wait['document'],
                    min(1.0,wait['loop'].speed_mps/agent.speed))
        return overrides


def waiting_path(agent, center, free, scale=None):
    """Return the cached-pattern geometry through the original helper API."""
    from waiting_motion import build_wait_loop, router_bounds
    if center is not None:return _legacy_waiting_path(agent,center,free,scale)
    loop=build_wait_loop(agent,free,scale=scale)
    return loop.path if loop else None


def _legacy_waiting_path(agent, center, free, scale=None):
    """Original safe geometry retained for callers with explicit centers."""
    lim = limits_for(agent, agent.speed)
    if not lim.can_pivot:
        # b²/a >= Rmin; sample chords outward so the controller can round them.
        a = max(1.5*lim.min_turn_radius, 80.0)
        b = math.sqrt(a*(lim.min_turn_radius+5.0))
        count = 64
        angle = agent.yaw
        if center is None:
            center = (agent.x-math.sin(angle)*b, agent.y+math.cos(angle)*b)
        points = []
        for i in range(count):
            phase = -math.pi/2+i*2*math.pi/count
            dx, dy = a*math.cos(phase), b*math.sin(phase)
            points.append((center[0]+dx*math.cos(angle)-dy*math.sin(angle),
                           center[1]+dx*math.sin(angle)+dy*math.cos(angle)))
    else:
        r = scale if scale is not None else max(3.0, 2*envelope(agent)['footprint_radius_m'])
        if center is None:
            points = [(agent.x+dx*r*math.cos(agent.yaw)-dy*r*math.sin(agent.yaw),
                       agent.y+dx*r*math.sin(agent.yaw)+dy*r*math.cos(agent.yaw))
                      for dx,dy in ((0,0),(2,0),(2,2),(0,2))]
        else:
            points = [(center[0]+dx*r, center[1]+dy*r) for dx,dy in ((-1,-1),(1,-1),(1,1),(-1,1))]
    points.append(points[0])
    if not all(free(a,b) for a,b in zip(points,points[1:])):
        return None
    # Pre-expand enough laps for the bounded wait; no per-lap route search.
    from waiting_motion import wait_speed_for
    speed=wait_speed_for(agent)
    laps=max(1,math.ceil(9*speed/max(length(points),1e-6)))
    return points[:-1]*laps+[points[0]]


class FormationReturns:
    """Bounded regrouping of an execution crew, followed by ordinary recovery.

    A reserved platform never waits for its former crew. All recovery completion,
    touchdown and final home placement remain in profile_return.step_return.
    """
    wait_limit_s = 8.0

    def __init__(self, fleet):
        self.fleet = fleet
        self.crews = []
        self.owners = {}
        self.ingresses = []
        self.started = 0
        self.fallbacks = 0
        self.waiting_members = set()
        self.searches = 0
        self.join_searches = 0

    def register(self, job_id, agents, ingress=None):
        if ingress is not None:
            self.ingresses.append(ingress)
        for key, crew in groups(agents).items():
            if len(crew) < 2:
                continue
            fid = '%s:return:%s:%d' % (job_id, key, len(self.crews))
            item = dict(id=fid, members=list(crew), started=None, plan=None,
                        agents={}, finished=False, job_id=job_id)
            self.crews.append(item)
            for pid in crew:
                self.owners[pid] = fid

    def _agent(self, pid):
        from behavior_runtime import AgentState
        st = self.fleet.platforms[pid]; profile = st['return_profile']
        agent = AgentState(pid, *st['pos'], yaw=st.get('yaw',0.0),
                           kind=profile['kind'], can_climb=profile['can_climb'], motion_spec=profile.get('motion') or {},
                           speed=profile['speed'], z=st.get('z',0.0),
                           altitude=st.get('z',0.0),
                           ground_v=st.get('_motion_v',0.0), air_v=st.get('_motion_v',0.0))
        agent.follow = SimpleNamespace(index=1, done=False)
        st['_arrive_tol']=float(getattr(agent,'arrive_tol',0.0))
        return agent

    def _router(self, agent):
        nav = self.fleet.platforms[agent.pid].get('_return_nav') or self.fleet.nav
        return ((getattr(nav,'air_motion_router',None) if agent.can_climb else None)
                or getattr(nav,'route_router',None))

    def _event(self, crew, kind, now, **fields):
        self.fleet.behavior_events.append(dict(kind=kind, formation_id=crew['id'],
            job_id=crew['job_id'], recorded_at_sim_s=now, **fields))

    def _release(self, crew, now, reason):
        crew['finished'] = True
        crew['release_reason'] = reason
        for agent in crew['agents'].values():
            loop=getattr(agent,'_waiting_loop',None)
            if loop:loop.finish(agent)
        if reason != 'return_handoff':
            self.fallbacks += 1
        for pid in crew['members']:
            state = self.fleet.return_state.get(pid) or {}
            if state.get('formation_id') == crew['id'] and state.get('status')=='returning':
                self.fleet.return_state.pop(pid, None)
            st=self.fleet.platforms.get(pid)
            if (st and not st.get('active') and not st.get('dead') and not st.get('disabled')
                    and state.get('status') not in ('lost','failed','returned','recovered')
                    and pid in self.fleet.home and st.get('return_profile')):
                agent=self._agent(pid)
                if clear(self._router(agent),agent,(agent.x,agent.y),self.fleet.home[pid]):
                    st['_formation_recovery_path']=[(agent.x,agent.y),tuple(self.fleet.home[pid])]
        self._event(crew,'formation_released',now,stage='return',reason=reason)

    def _move(self, crew, agent, now, phase, speed):
        """Use the same controllers, body sweep, budget and recorder as recovery."""
        from motion_contract import advance_stoppable, advance_fixed_wing, ConstraintViolation
        from continuous_motion import segment_checker
        from traffic_contract import (TrafficConflict, hold_for_traffic,
                                      recover_traffic, restore_motion,
                                      safe_speed, snapshot_motion)
        fleet=self.fleet; st=fleet.platforms[agent.pid]; router=self._router(agent)
        traffic=getattr(fleet,'traffic',None); budget=st.get('_mission_budget')
        stoppable=limits_for(agent,agent.speed).can_pivot
        for k in range(int(round(fleet.motion_offsets.get(agent.pid,0.0)*10)),10):
            before=(agent.x,agent.y,agent.z,agent.yaw); snapshot=snapshot_motion(agent)
            time=max(0.0,now-1.0)+k*.1
            peers=traffic.subjects(time,exclude=(agent.pid,)) if traffic else []
            try:
                from waiting_motion import update_wait_motion
                update_wait_motion(agent)
                if stoppable:
                    desired=safe_speed(agent,peers,speed,.1)
                    if (agent.kind in ('UGV', 'TANK')
                            and desired <= .05
                            and abs(agent.ground_v) <= .05):
                        agent._formation_stall_s = (
                            getattr(agent, '_formation_stall_s', 0.0) + .1)
                    else:
                        agent._formation_stall_s = 0.0
                    if agent._formation_stall_s >= self.wait_limit_s:
                        # The plan only certifies the static map.  If a live
                        # body settles across it and does not clear within the
                        # assembly grace period, hand the member back to the
                        # ordinary return controller so it can search around
                        # the obstruction without holding the whole crew for
                        # the much longer transit timeout.
                        raise ConstraintViolation(
                            'formation_return_no_progress')
                    advance_stoppable(agent,.1,desired,
                        segment_free=segment_checker(router,agent),
                        context=('formation',crew['id'],phase))
                    if agent.kind=='QUAV' and getattr(agent,'_waiting_loop',None):
                        from vehicle_kinematics import approach
                        limits=limits_for(agent,agent.speed)
                        agent.z=approach(agent.z,agent.altitude,
                            (limits.max_climb_rate if agent.altitude>=agent.z else limits.max_descent_rate)*.1)
                else:
                    advance_fixed_wing(agent,.1,speed,segment_free=segment_checker(router,agent))
                after=(agent.x,agent.y,agent.z,agent.yaw)
                if not clear(router,agent,before[:2],after[:2]):
                    raise ConstraintViolation('formation_envelope_blocked')
                if traffic:
                    try:
                        traffic.check(agent.pid,agent.kind,time,.1,before,after)
                    except TrafficConflict as exc:
                        if agent.kind != 'QUAV':
                            raise
                        # A moving lower-priority QUAV can sweep through a
                        # settled higher-priority wingman even though the
                        # static plan certificate is valid for both bodies at
                        # their start poses.  Keep the rejected tick stationary
                        # and reconnect through the shared, peer-certified local
                        # detour instead of degrading the whole return crew.
                        restore_motion(agent,snapshot)
                        if not hold_for_traffic(agent):
                            raise
                        peers=traffic.subjects(time,exclude=(agent.pid,))
                        blocker=next((peer for peer in peers
                                      if peer.pid==exc.other_pid),None)
                        priority_hold = (blocker is not None
                                         and str(agent.pid) > str(blocker.pid))
                        if priority_hold:
                            fleet.behavior_events.append(dict(
                                kind='formation_traffic_yield',
                                pid=agent.pid,other_pid=exc.other_pid,
                                formation_id=crew['id'],
                                recorded_at_sim_s=now))
                        else:
                            if not recover_traffic(agent,peers,router,time,
                                                   blocker=blocker):
                                raise
                            fleet.behavior_events.append(dict(
                                kind='formation_traffic_adjusted',
                                pid=agent.pid,other_pid=exc.other_pid,
                                formation_id=crew['id'],
                                recorded_at_sim_s=now,path=agent.path,
                                mode='local_detour'))
                        after=before
                if budget: budget.charge(time+.1,before,after,commit=False)
            except (ConstraintViolation,ValueError):
                restore_motion(agent,snapshot)
                raise
            if budget: budget.charge(time+.1,before,after)
            if traffic: traffic.commit(agent.pid,time,.1,before,after)
            st['pos'],st['z'],st['yaw']=(agent.x,agent.y),agent.z,agent.yaw
            st['_motion_v']=agent.ground_v if stoppable else agent.air_v
            st['_motion_target']=agent.path[-1]
            fleet.motion_offsets[agent.pid]=(k+1)*.1
            if fleet.motion_recorder:
                fleet.motion_recorder(agent.pid,time,.1,phase,before,after,None)
        fleet.behavior_events.append(dict(kind='return_sample',pid=agent.pid,
            recorded_at_sim_s=now,phase=phase,formation_id=crew['id'],
            pos=list(st['pos']),z=st['z'],yaw=st['yaw'],battery=st['battery']))

    def step(self, now, reserved):
        from motion_contract import ConstraintViolation
        fleet=self.fleet; handled=set()
        for crew in self.crews:
            if crew['finished']:
                continue
            members=[p for p in crew['members'] if self.owners.get(p)==crew['id']
                     and p in fleet.platforms and p in fleet.home
                     and not fleet.platforms[p].get('dead') and not fleet.platforms[p].get('disabled')
                     and fleet.return_state.get(p,{}).get('status') not in ('lost','failed','returned','recovered')
                     and (fleet.platforms[p].get('return_profile') or {}).get('enforce_profiles')]
            if (crew['plan'] and not (set(crew['plan'].paths)-crew['plan'].released).issubset(members)):
                self._release(crew,now,'membership_changed'); continue
            if (crew['plan'] is None and len(members)<2) or any(p in reserved for p in members):
                self._release(crew,now,'independent_reassignment'); continue
            ready=[p for p in members if not fleet.platforms[p].get('active')]
            if not ready:
                continue
            if crew['started'] is None:
                crew['started']=now
            if len(ready)<len(members):
                if now-crew['started']>=self.wait_limit_s:
                    self._release(crew,now,'assembly_timeout'); continue
                for pid in ready:
                    if pid not in crew['agents']:
                        crew['agents'][pid]=self._agent(pid)
                    agent=crew['agents'][pid]
                    if not agent.path:
                        from waiting_motion import build_wait_loop, router_bounds
                        loop=build_wait_loop(agent,lambda a,b:clear(self._router(agent),agent,a,b),bounds=router_bounds(self._router(agent)))
                        if not loop:
                            self._release(crew,now,'waiting_space_unavailable'); break
                        path=loop.path;loop.start(agent)
                        agent.path=path; agent.target=path[-1]
                        self.waiting_members.add(pid)
                        self._event(crew,'formation_wait_started',now,pid=pid,**loop.to_dict())
                    if agent.follow.done:
                        agent.follow=SimpleNamespace(index=1,done=False)
                    fleet.return_state[pid]=dict(status='returning',stage='formation_wait',
                        formation_id=crew['id'],home=list(fleet.home[pid]),started=crew['started'])
                    try:
                        from waiting_motion import wait_speed_for
                        self._move(crew,agent,now,'formation_wait',wait_speed_for(agent))
                        handled.add(pid)
                    except (ConstraintViolation,ValueError):
                        self._release(crew,now,'waiting_motion_fallback'); break
                continue
            if crew['plan'] is None:
                for agent in crew['agents'].values():
                    loop=getattr(agent,'_waiting_loop',None)
                    if loop:
                        loop.finish(agent)
                        self._event(crew,'formation_wait_finished',now,pid=agent.pid,reason='return_ready')
                agents={p:self._agent(p) for p in members}
                goals={p:fleet.home[p] for p in members}
                c=tuple(sum(goals[p][i] for p in members)/len(members) for i in range(2))
                home_radius=max(math.dist(c,point) for point in goals.values())
                # Leave a complete recovery turn to the existing fixed-wing
                # recovery planner; a last-second handoff can make its tangent
                # approach geometrically impossible.
                release=max(25.0,max(a.speed for a in agents.values()),
                    max(4*limits_for(a,a.speed).min_turn_radius
                        if a.kind=='PLANE' else 0.0 for a in agents.values()))
                plan=build_plan(agents,goals,self._router(next(iter(agents.values()))),
                                crew['id'],release_m=home_radius+release)
                if plan is None:
                    self._release(crew,now,'independent_geometry_fallback'); continue
                crew['plan']=plan;crew['agents']=agents
                crew['motion_started']=now
                self.started+=1;self.searches+=plan.searches;self.join_searches+=plan.join_searches
                self._event(crew,'formation_assembly_started',now,stage='return',members=members,
                    join_searches=plan.join_searches)
                for pid,agent in agents.items():
                    agent.path=plan.paths[pid];agent.target=agent.path[-1]
                    agent.continuous_patrol=True
                    fleet.return_state[pid]=dict(status='returning',stage='formation_return',
                        formation_id=crew['id'],path=agent.path,index=1,
                        home=list(fleet.home[pid]),started=now)
            plan=crew['plan']
            assembled=plan.assembled
            plan.observe(crew['agents'],now)
            while plan.shape_events:
                self._event(crew,'formation_shape_changed',now,stage='return',**plan.shape_events.pop(0))
            if plan.assembled and (not assembled or not crew.get('assembled_event')):
                crew['assembled_event']=True
                self._event(crew,'formation_assembled',now,stage='return',members=list(plan.paths))
                self._event(crew,'formation_started',now,stage='return',
                    **{k:v for k,v in plan_fields(plan).items() if k!='formation_id'})
            if not plan.assembled and now-crew['motion_started']>ASSEMBLY_LIMIT_S:
                self._release(crew,now,'assembly_timeout');continue
            for pid,agent in crew['agents'].items():
                if pid in plan.released:
                    continue
                if (agent.follow.done or math.dist((agent.x,agent.y),agent.path[-1])<handoff_distance(agent)):
                    plan.released.add(pid);fleet.return_state.pop(pid,None)
                    home=fleet.home[pid]
                    if clear(self._router(agent),agent,(agent.x,agent.y),home):
                        fleet.platforms[pid]['_formation_recovery_path']=[(agent.x,agent.y),tuple(home)]
                    self._event(crew,'formation_member_released',now,pid=pid,reason='home_handoff')
                    continue
                if now-crew['motion_started'] > length(agent.path)/max(plan.speed,.1)*2+60:
                    self._release(crew,now,'return_transit_timeout');break
                try:
                    phase='formation_return' if plan.assembled else 'formation_assembly'
                    fleet.return_state[pid]['stage']=phase
                    self._move(crew,agent,now,phase,plan.speed_for(agent,crew['agents'],now))
                    handled.add(pid)
                except (ConstraintViolation,ValueError):
                    self._release(crew,now,'return_motion_fallback');break
            if not crew['finished'] and len(plan.released)==len(plan.paths):
                self._release(crew,now,'return_handoff')
        return handled

    def summary(self):
        plans=[p for ingress in self.ingresses for p in ingress.plans]
        return_plans=[c["plan"] for c in self.crews if c.get("plan")]
        return dict(shape_switches=sum(p._shape_cursor for p in plans+return_plans),
                    planned_shape_switches=sum(len(p.shape_schedule) for p in plans+return_plans),
                    formation_clearance_checks=sum(p.clearance_checks for p in plans+return_plans),
                    enabled=self.fleet.formation_enabled,outbound_groups=len(plans),
                    outbound_assembled_groups=sum(bool(getattr(p,'assembled_event',False)) for p in plans),
                    outbound_fallbacks=sum(len(i.fallbacks) for i in self.ingresses),
                    return_groups=self.started,return_fallbacks=self.fallbacks,
                    return_assembled_groups=sum(bool(c.get('assembled_event')) for c in self.crews),
                    waiting_members=len(self.waiting_members),
                    outbound_main_searches=sum(p.searches for p in plans),
                    return_main_searches=self.searches,
                    outbound_join_searches=sum(p.join_searches for p in plans),
                    return_join_searches=self.join_searches)


def recovery_path(st, agent, goal, router):
    """Consume a short validated home connector; ordinary recovery owns the rest."""
    path=st.pop('_formation_recovery_path',None)
    if path and math.dist(path[0],(agent.x,agent.y))<1e-6:
        # Recovery may select a different empty-space orbit centre after crews
        # separate. Validate its short connector directly rather than force a
        # second grid route through a needless fixed-wing tangent corner.
        connector=[(agent.x,agent.y),tuple(goal)]
        if clear(router,agent,*connector):return connector
    return None
