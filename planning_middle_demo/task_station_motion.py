"""Bounded observation circuits for quadrotor task stations."""
import math
from waiting_motion import rounded_rectangle,WaitingLoop
from vehicle_kinematics import limits_for


def finish_station(agent):
    loop=getattr(agent,'_task_station_loop',None)
    if loop:
        loop.finish(agent)
        agent._task_station_loop=None
        agent._task_station_anchor=None
        agent._task_station_key=None
        return True
    return False


def quad_station(runner,agent,target,radius):
    target=tuple(target[:2]);phase=runner.behavior.phase
    key=(phase,target,float(radius or 0))
    if getattr(agent,'_task_station_key',None)==key and getattr(agent,'_task_station_loop',None):
        agent.continuous_patrol=True
        return True
    if math.dist((agent.x,agent.y),target)>max(1.5,agent.arrive_tol):return False
    speed=min(agent.speed,2.0)
    limits=limits_for(agent,max(speed,agent.ground_v))
    if agent.z<limits.min_altitude_agl-.1:return False
    r=max(2.0,limits.min_turn_radius*1.3+.25,speed/max(.8*limits.max_yaw_rate,.1))
    extent=float(radius or 20.0)
    attempt=(key,round(agent.x,1),round(agent.y,1),round(agent.ground_v,1))
    if getattr(agent,'_task_station_attempt',None)==attempt:return False
    agent._task_station_attempt=attempt
    area=getattr(runner.behavior,'area',None) if runner.behavior.kind=='recon' else None
    from interop.geometry import point_in_polygon
    for side in (1,-1):
        local=rounded_rectangle(r,2.0,spacing=.6)
        path=[(agent.x+x*math.cos(agent.yaw)-side*y*math.sin(agent.yaw),
               agent.y+x*math.sin(agent.yaw)+side*y*math.cos(agent.yaw)) for x,y in local]
        if any(math.dist(q,target)>extent for q in path):continue
        if area and any(not point_in_polygon(q,area) for q in path):continue
        if not all(runner._air_segment_clear(agent,a,b) for a,b in zip(path,path[1:])):continue
        length=sum(math.dist(a,b) for a,b in zip(path,path[1:]))
        loop=WaitingLoop(path,'task_observation_3d',speed,r,2.0,agent.z,
            min(1.0,max(0,limits.max_altitude_agl-agent.z)),length,
            [min(q[0] for q in path),min(q[1] for q in path),max(q[0] for q in path),max(q[1] for q in path)])
        finish_station(agent)
        loop.start(agent)
        from formation_motion import route_document
        runner._set_target(agent,path[-1],planned_route=route_document(path),force=True)
        agent.continuous_patrol=True
        agent._task_station_key=key;agent._task_station_loop=loop;agent._task_station_anchor=target
        runner.events.append(dict(t=round(runner.time,2),kind='task_station_started',job_id=runner._job,
            pid=agent.pid,phase=phase,action='局部观察巡行',path=path,speed_mps=speed))
        return True
    if getattr(agent,'_task_station_hold_mark',None)!=key:
        agent._task_station_hold_mark=key
        runner.events.append(dict(t=round(runner.time,2),kind='task_station_hold',job_id=runner._job,
            pid=agent.pid,phase=phase,action='定点观察',reason='station_space_insufficient'))
    return False
