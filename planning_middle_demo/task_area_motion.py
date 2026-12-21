"""Task station lifecycle shared by the five task implementations."""
import math
from vehicle_kinematics import limits_for,approach

# Native coverage, pursuit and patrol routes retain priority. These policies
# cover settled roles that otherwise publish an unchanged point indefinitely.
POLICIES={
 'patrol':('巡段位置调整',.8,10), 'blockade':('封控岗位巡查',.65,12),
 'recon':('观察位置调整',.45,8), 'assault':('执行位置调整',.35,12),
 'hold':('阵位局部巡行',.6,14)}


class TaskAreaMotion:
    def __init__(self,runner):
        self.runner=runner;self.watch={};self.released=set()

    def finish(self,agent):
        state=getattr(agent,'_task_motion',None)
        if state:
            loop=state.get('loop')
            if loop:loop.finish(agent)
            agent._task_motion=None;self.released.add(agent.pid)

    def _clear(self,agent,a,b):
        r=self.runner
        if agent.can_climb:return r._air_segment_clear(agent,a,b)
        router=getattr(r.nav,'route_router',None)
        return router.profile_segment_free(a,b,agent,0,0) if router else r.nav.segment_free(a,b)

    def _allowed(self,agent,q,anchor):
        b=self.runner.behavior
        if agent.kind!='PLANE' and math.dist(q,anchor)>max(.1,agent.arrive_tol):return False
        from interop.geometry import point_in_polygon
        area=getattr(b,'area',None) or b.params.get('area') or b.params.get('patrol_area')
        if isinstance(area,dict):area=area.get('polygon')
        if area and point_in_polygon(anchor,area) and not point_in_polygon(q,area):return False
        if b.kind=='hold' and agent.pid in getattr(b,'post_of_pid',{}):
            post=b.post_point[b.post_of_pid[agent.pid]]
            if math.dist(q,post)>b.post_tolerance+b.patrol_radius:return False
        if b.kind=='assault':
            radius=float(b.params.get('objective_radius',0))+float(b.params.get('arrive_tol',0))
            if radius>0 and math.dist(anchor,b.site)<=radius and math.dist(q,b.site)>radius:return False
        return True

    def update(self,targets,out,transport,t):
        r=self.runner;b=r.behavior;phase=out.get('phase') or b.phase;owned=set()
        active=(b.kind in POLICIES and not out.get('done') and phase not in ('撤离','完成'))
        for pid,a in r.agents.items():
            if a.kind == 'QUAV':
                self.finish(a)
                continue
            target=targets.get(pid);state=getattr(a,'_task_motion',None)
            if pid in transport or pid in (out.get('pursuit_pids') or ()) or not active or target is None:
                self.finish(a);self.watch.pop(pid,None);continue
            target=tuple(target[:2])
            if state:
                if phase!=state['phase'] or math.dist(target,state['target'])>max(.7,a.arrive_tol*.4):
                    self.finish(a);self.watch.pop(pid,None)
                else:
                    a.continuous_patrol=True;owned.add(pid);continue
            # Existing continuous station paths already satisfy this policy.
            if a.loiter or getattr(a,'_task_station_loop',None):continue
            pose=(a.x,a.y);watch=self.watch.get(pid)
            if watch is None or math.dist(target,watch['target'])>max(3.0,a.arrive_tol):
                self.watch[pid]=dict(target=target,pose=pose,since=t,checked=-1e9);continue
            watch['target']=target
            if math.dist(pose,watch['pose'])>.15:
                watch.update(pose=pose,since=t);continue
            if t-watch['since']<2 or t-watch['checked']<5:continue
            watch['checked']=t
            if math.dist(pose,target)>max(.1,a.arrive_tol):continue
            if a.kind=='PLANE':
                from waiting_motion import build_wait_loop,router_bounds
                router=r._air_router()
                loop=build_wait_loop(a,lambda x,y:self._clear(a,x,y),bounds=router_bounds(router))
                if not loop or not all(self._allowed(a,q,target) for q in loop.path):continue
                from formation_motion import route_document
                loop.start(a);r._set_target(a,loop.path[-1],planned_route=route_document(loop.path),force=True)
                a._task_motion=dict(mode='circuit',loop=loop,target=target,phase=phase)
                owned.add(pid);continue
            if a.kind not in ('UGV','TANK','QUAV'):continue
            limits=limits_for(a,a.speed)
            if not a.can_climb and limits.max_reverse_speed<=0:continue
            if a.ground_v>.01:continue
            label,amplitude,period=POLICIES[b.kind]
            amplitude=min(amplitude,max(.08,a.arrive_tol*.35))
            if a.kind=='TANK':amplitude*=.65;period*=1.3
            if a.kind=='QUAV':amplitude*=1.25;period*=.8
            cap=min(a.speed,limits.max_speed,limits.max_reverse_speed if not a.can_climb else limits.max_speed)
            period=max(period,math.pi*amplitude/max(cap,.001),2*math.pi*math.sqrt(amplitude/max(min(limits.max_accel,limits.max_decel),.001)))
            state=None
            for scale in (1,.6,.3):
                amp=amplitude*scale
                for sign in (1,-1):
                    heading=a.yaw;points=[]
                    for i in range(33):
                        theta=2*math.pi*i/32
                        x=sign*amp*(1-math.cos(theta))/2
                        y=amp*math.sin(theta)**2/4 if a.can_climb else 0
                        points.append((a.x+x*math.cos(heading)-y*math.sin(heading),a.y+x*math.sin(heading)+y*math.cos(heading)))
                    if not all(self._allowed(a,q,target) for q in points):continue
                    if not all(self._clear(a,x,y) for x,y in zip(points,points[1:])):continue
                    state=dict(mode='adjustment',phase=phase,target=target,origin=(a.x,a.y,a.z),
                        yaw=heading,amplitude=amp,sign=sign,period=period,elapsed=0.0,path=points)
                    break
                if state:break
            if state:
                a._task_motion=state;a.loiter=None;owned.add(pid)
                r.events.append(dict(kind='task_motion_started',t=round(t,2),job_id=b.job_id,pid=pid,
                    phase=phase,action=label,path=state['path'],period_s=period,range_m=state['amplitude']))
            else:
                mark=(phase,target)
                if getattr(a,'_task_motion_blocked',None)!=mark:
                    a._task_motion_blocked=mark
                    r.events.append(dict(kind='task_motion_space_unavailable',t=round(t,2),job_id=b.job_id,pid=pid,phase=phase,reason='local_motion_clearance_unavailable'))
        return owned

    def advance(self,agent,dt):
        state=getattr(agent,'_task_motion',None)
        if not state or state['mode']!='adjustment':return False
        state['elapsed']+=dt;theta=2*math.pi*state['elapsed']/state['period']
        amplitude=state['amplitude'];x=state['sign']*amplitude*(1-math.cos(theta))/2
        y=amplitude*math.sin(theta)**2/4 if agent.can_climb else 0
        yaw=state['yaw'];ox,oy,oz=state['origin'];before=(agent.x,agent.y)
        agent.x=ox+x*math.cos(yaw)-y*math.sin(yaw);agent.y=oy+x*math.sin(yaw)+y*math.cos(yaw)
        agent.yaw=yaw;distance=math.dist(before,(agent.x,agent.y));agent.odometer+=distance
        agent.ground_v=distance/dt
        if agent.can_climb:
            limits=limits_for(agent,agent.speed)
            height=min(.15,max(0,limits.max_altitude_agl-oz),min(limits.max_climb_rate,limits.max_descent_rate)*state['period']/math.pi)
            agent.z=oz+height*(1-math.cos(theta))/2
        return True
