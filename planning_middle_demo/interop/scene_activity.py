"""Geometry and recurring roles for local two-team scene playback."""
import math
from bisect import bisect_right

from city_nav import polygon_area, segment_distance
from .geometry import point_in_polygon, point_segment_distance
from .templates import hld_key_point, task_polygon

AREA_TASKS = ('T-HLD', 'T-SEC')


def duration(task):
    return float(task.params.get('hold_duration_s', task.params.get('duration_s', 120)))


def edges(points):
    return zip(points, points[1:] + points[:1])


def parallel_ring(points, gap):
    """Intersect adjacent shifted edges. Reject collapsed and split offsets."""
    pts = []
    for p in points:
        if not pts or math.dist(pts[-1], p) > 1e-6:
            pts.append(tuple(p))
    if len(pts)>1 and pts[0]==pts[-1]:
        pts.pop()
    if len(pts)<3 or abs(polygon_area(pts))<1e-6:
        raise ValueError('封控边界需要至少三个有效顶点')
    orientation = 1 if polygon_area(pts)>0 else -1
    normals = []
    for a,b in edges(pts):
        size = math.dist(a,b)
        normals.append((orientation*(a[1]-b[1])/size, orientation*(b[0]-a[0])/size))
    ring = []
    for i,p in enumerate(pts):
        u,v = normals[i-1],normals[i]
        denom = 1 + u[0]*v[0] + u[1]*v[1]
        if denom < 1e-6:
            raise ValueError('封控边界存在折返边')
        ring.append(tuple(p[k]+gap*(u[k]+v[k])/denom for k in (0,1)))
    for i,(a,b) in enumerate(edges(ring)):
        prev,nxt = pts[i],pts[(i+1)%len(pts)]
        if (sum((b[k]-a[k])*(nxt[k]-prev[k]) for k in (0,1)) <= 0
                or point_in_polygon(a,pts) != (gap>0)
                or any(segment_distance(a,b,c,d)<abs(gap)-1e-5 for c,d in edges(pts))
                or any(segment_distance(a,b,c,d)<1e-6 for j,(c,d) in enumerate(edges(ring))
                       if j>i+1 and not (i==0 and j==len(ring)-1))):
            raise ValueError('封控边界偏移后无法形成连续闭环，请减小间距或调整区域')
    return ring


def layout(task, kinds, bounds):
    p = task.params
    result = {}
    ground = any(k in ('UGV','TANK') for k in kinds)
    air = any(k in ('QUAV','PLANE') for k in kinds)

    def metres(key, default):
        n = p.get(key,default)
        if type(n) not in (float,int) or not math.isfinite(n) or n<=0:
            raise ValueError(f'{task.task_id} 的 {key} 须为正数')
        return n

    if task.task_type=='T-HLD':
        if not ground or 'PLANE' in kinds or kinds.count('QUAV')>1:
            raise ValueError('要点坚守须有地面平台，空中可选一台四旋翼')
        center = hld_key_point(task)
        if center is None:
            raise ValueError('要点坚守需要中心点')
        result.update(center=center, radius=metres('post_radius_m',5))
        r = result['radius']
        extent = [(center[0]-r,center[1]-r),(center[0]+r,center[1]+r)]
    else:
        area = task_polygon(task,('defense_area','area','sector'))
        if not area:
            raise ValueError('区域封控需要闭合的区域边界')
        result.update(area=area)
        if ground:
            result['inner'] = parallel_ring(area,metres('ground_inset_m',5))
        if air:
            result['outer'] = parallel_ring(area,-metres('air_offset_m',20))
        extent = result.get('outer',area)
    if bounds and any(not (bounds[0]<=x<=bounds[2] and bounds[1]<=y<=bounds[3]) for x,y in extent):
        raise ValueError(f'{task.task_id} 的活动范围超出地图，请调整位置或间距')
    return result


class Loop:
    def __init__(self, points):
        self.points = points
        self.lengths = [0.]
        for a,b in edges(points):
            self.lengths.append(self.lengths[-1]+math.dist(a,b))
        self.length = self.lengths[-1]

    def project(self, point):
        best = (math.inf,0.)
        for i,(a,b) in enumerate(edges(self.points)):
            length = self.lengths[i+1]-self.lengths[i]
            frac = max(0,min(1,sum((point[k]-a[k])*(b[k]-a[k]) for k in (0,1))/length**2))
            arc = self.lengths[i]+frac*length
            best = min(best,(math.dist(point,self.point(arc)),arc))
        return best

    def point(self, distance):
        s = distance % self.length
        i = min(len(self.points)-1,bisect_right(self.lengths,s)-1)
        a,b = self.points[i], self.points[(i+1)%len(self.points)]
        ratio = (s-self.lengths[i])/(self.lengths[i+1]-self.lengths[i])
        return tuple(a[k]+ratio*(b[k]-a[k]) for k in (0,1))


class Activity:
    def __init__(self, owner):
        self.owner = owner
        s = owner.schedule
        self.jid = owner.job_id
        self.layout = s.layouts[self.jid]
        self.hold = 'center' in self.layout
        self.ground,self.air = [],[]
        self.posts,self.loops,self.offsets = {},{},{}
        self.arrived = set()
        self.returning = set()
        self.turn_radius = {}
        for pid in owner.pids:
            kind = s.scene.models[s.ids[pid]]['kind']
            (self.air if kind in ('PLANE','QUAV') else self.ground).append(pid)
        for members, name in [(self.ground,'inner'),(self.air,'outer')]:
            if not members:
                continue
            if self.hold:
                if name=='outer':
                    continue
                x,y = self.layout['center']
                r = self.layout['radius']
                places = [(x+r*math.cos(math.tau*i/len(members)),y+r*math.sin(math.tau*i/len(members)))
                          for i in range(len(members))]
            else:
                loop = Loop(self.layout[name])
                places = [loop.point(loop.length*i/len(members)) for i in range(len(members))]
            # Prefer the saved marker or loop cursor when rebuilding a group.
            saved = s.reserves.prior_slots.get(self.jid, {})
            available = set(range(len(places)))
            ordered = sorted(members, key=lambda pid: pid not in saved)
            for pid in ordered:
                slot = saved.get(pid, {})
                previous = slot.get('post') if self.hold else (
                    loop.point(slot['offset']) if 'offset' in slot else None)
                pos = previous if previous is not None else s.position(s.ids[pid])
                i = min(available,key=lambda k:(math.dist(pos,places[k]),k))
                available.remove(i)
                if self.hold:
                    self.posts[pid] = slot.get('post', places[i])
                else:
                    self.loops[pid] = loop
                    self.offsets[pid] = slot.get('offset', loop.length*i/len(members))

        s.activities[self.jid] = self

    def _at_station(self, pid, t):
        self.arrived.add(pid)
        if pid in self.returning:
            self.returning.remove(pid)
            schedule = self.owner.schedule
            schedule._notify('restored', self.jid, self.owner.origin+t, source_car_id=schedule.ids[pid])

    def orbit(self,runner,agent):
        """Enter a closed observation path after the ordinary approach."""
        if not self.hold or agent.pid not in self.air:
            return False
        if agent.pid in self.arrived:
            return True
        x,y = self.layout['center']
        r = self.layout['radius']
        if math.dist((x+r,y),(agent.x,agent.y))>min(.15, r/2) or agent.ground_v>.1:
            return False
        radius = math.hypot(agent.x-x,agent.y-y)
        points = [(x+radius*math.cos(math.tau*i/64),y+radius*math.sin(math.tau*i/64))
                  for i in range(64)]
        if not all(runner._air_segment_clear(agent,a,b) for a,b in edges(points)):
            return False
        self.arrived.add(agent.pid)
        return True

    def advance_orbit(self,runner,agent,dt):
        if not self.hold or agent.pid not in self.air or agent.pid not in self.arrived:
            return False
        from vehicle_kinematics import limits_for
        limits = limits_for(agent,agent.speed)
        x,y = self.layout['center']
        a = math.atan2(agent.y-y,agent.x-x)
        r = math.hypot(agent.x-x,agent.y-y)
        error = math.remainder(a+math.pi/2-agent.yaw,math.tau)
        cap = limits.max_yaw_rate*dt
        if abs(error)>1e-4:
            agent.yaw += max(-cap,min(cap,error))
            agent.ground_v = 0.
            return True
        speed = min(2.,agent.speed,limits.max_speed,limits.max_yaw_rate*r,
                    agent.ground_v+limits.max_accel*dt)
        da = speed*dt/r
        dest = (x+r*math.cos(a+da),y+r*math.sin(a+da))
        if runner._air_segment_clear(agent,(agent.x,agent.y),dest):
            agent.x,agent.y = dest
            agent.yaw = math.remainder(agent.yaw+da,math.tau)
            agent.ground_v = speed
            agent.odometer += speed*dt
        return True

    def structure(self):
        return dict(scene_layout=self.layout,scene_posts=self.posts,air_pids=self.air,
                    scene_entries={p:loop.point(self.offsets[p]) for p,loop in self.loops.items()})

    def step(self, poses, t, dt):
        targets = {}
        self.owner.turning = set()
        actions = self.owner.schedule.scene.interactions
        for pid in self.owner.pids:
            pos = poses[pid][:2]
            cid = self.owner.schedule.ids[pid]
            if actions and cid in actions.excursions:
                targets[pid] = actions.excursions[cid]
                continue
            speed = self.owner.speeds[pid]
            if self.hold:
                if pid in self.posts:
                    targets[pid] = self.posts[pid]
                    if math.dist(pos,targets[pid]) <= .45:
                        self._at_station(pid,t)
                        self.owner.turning.add(pid)
                    continue
                x,y = self.layout['center']
                r = self.layout['radius']
                targets[pid] = (x+r,y)
                continue
            loop = self.loops[pid]
            dist = self.offsets[pid]
            fixed = self.owner.platform_caps[pid]['kind']=='PLANE'
            if fixed:
                if pid not in self.turn_radius:
                    from vehicle_kinematics import limits_for
                    self.turn_radius[pid] = limits_for('PLANE',speed).min_turn_radius
                r = self.turn_radius[pid]
                if pid not in self.arrived and math.dist(pos,loop.point(dist)) < max(speed*2,r):
                    self.arrived.add(pid)
                if pid in self.arrived:
                    _,cursor = loop.project(pos)
                    self.offsets[pid] = cursor
                    targets[pid] = loop.point(cursor+min(.22*loop.length,max(speed*2,r*.88)))
                else:
                    targets[pid] = loop.point(dist)
                continue
            reach = max(2.,speed*.8)
            if math.dist(pos,loop.point(dist))<=reach:
                self._at_station(pid,t)
                delta = speed*dt
                self.offsets[pid] += delta

            targets[pid] = loop.point(self.offsets[pid])
        return dict(targets=targets,phase='要点坚守' if self.hold else '边界巡游')

    def offset(self,pid,point):
        if self.hold:
            return math.dist(self.posts[pid],point)
        return min(point_segment_distance(point,a,b) for a,b in edges(self.layout['area']))
