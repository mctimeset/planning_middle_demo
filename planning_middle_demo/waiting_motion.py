"""Cached local holding circuits, sharing the existing motion controllers."""
import math
from dataclasses import dataclass
from motion_contract import envelope
from vehicle_kinematics import limits_for

QUAV_HEIGHT_AMPLITUDE_M = 1.5
WAIT_SHRINK_FACTORS = (1.0, .8, .6)


def wait_speed_for(agent):
    """Waiting circuits use the platform's own low-speed capability."""
    limits = limits_for(agent, agent.speed)
    if agent.kind == 'PLANE':
        return agent.speed
    if agent.kind == 'QUAV':
        return min(agent.speed, max(1.0, 0.5 * limits.max_speed))
    return min(agent.speed, max(1.0, 0.6 * limits.max_speed))


def _length(path):
    return sum(math.dist(a,b) for a,b in zip(path,path[1:]))


def _smooth_turn(radius,angle,spacing):
    """Circular middle with short C2 curvature ramps at the two tangencies."""
    n=max(40,math.ceil(abs(angle)*radius/spacing));edge=.15
    def progress(u):
        if u<edge:
            t=u/edge;return edge*(t**3-.5*t**4)
        if u>1-edge:return (1-edge)-progress(1-u)
        return u-edge/2
    headings=[angle*progress(i/n)/(1-edge) for i in range(n+1)]
    points=[(0.0,0.0)]
    for a,b in zip(headings,headings[1:]):
        x,y=points[-1];points.append((x+(math.cos(a)+math.cos(b))/(2*n),
                                     y+(math.sin(a)+math.sin(b))/(2*n)))
    chord=2*radius*math.sin(abs(angle)/2);factor=chord/math.hypot(*points[-1])
    return [(x*factor,y*factor) for x,y in points]


def racetrack(radius, straight, spacing=2.0):
    """Start tangent to +x; two straights and two semicircles, closed once."""
    points=[(0.0,0.0)]
    def line(end):
        start=points[-1];n=max(1,math.ceil(math.dist(start,end)/spacing))
        points.extend(tuple(start[k]+(end[k]-start[k])*i/n for k in range(2)) for i in range(1,n+1))
    line((straight,0.0))
    turn=_smooth_turn(radius,math.pi,spacing)
    points.extend((straight+x,y) for x,y in turn[1:])
    line((0.0,2*radius))
    points.extend((-x,2*radius-y) for x,y in turn[1:])
    points[-1]=points[0]
    return points


def rounded_rectangle(radius, straight, spacing=.7):
    """Four straight sections and tangent quarter-circle corners."""
    points=[(0.0,0.0)]
    def line(end):
        start=points[-1];n=max(1,math.ceil(math.dist(start,end)/spacing))
        points.extend(tuple(start[k]+(end[k]-start[k])*i/n for k in range(2)) for i in range(1,n+1))
    def arc(cx,cy,start):
        origin=points[-1];yaw=start+math.pi/2
        for x,y in _smooth_turn(radius,math.pi/2,spacing)[1:]:
            points.append((origin[0]+x*math.cos(yaw)-y*math.sin(yaw),
                           origin[1]+x*math.sin(yaw)+y*math.cos(yaw)))
    line((straight,0));arc(straight,radius,-math.pi/2)
    line((straight+radius,straight+radius));arc(straight,straight+radius,0)
    line((0,straight+2*radius));arc(0,straight+radius,math.pi/2)
    line((-radius,radius));arc(0,radius,math.pi)
    points[-1]=points[0]
    return points


@dataclass
class WaitingLoop:
    path: list
    kind: str
    speed_mps: float
    radius_m: float
    straight_m: float
    base_altitude_m: float
    height_amplitude_m: float
    length_m: float
    bounds_m: list
    start_odometer: float = 0.0
    original_altitude: float = 0.0
    laps: int = 0

    def start(self,agent):
        self.start_odometer=getattr(agent,'odometer',0.0)
        self.original_altitude=agent.altitude
        self.entry_yaw=agent.yaw
        agent._waiting_loop=self
        agent.loiter=None
        agent.heading_initialized=True
        agent.continuous_patrol=True

    def update(self,agent):
        """Only progress lookup and controller-state recycling; no route search."""
        phase=max(0.0,getattr(agent,'odometer',0.0)-self.start_odometer)/max(self.length_m,1e-9)
        if self.height_amplitude_m:
            agent.altitude=self.base_altitude_m+self.height_amplitude_m*(1-math.cos(2*math.pi*phase))/2
        curve=getattr(agent,'_curve_path',None)
        if curve and agent._curve_leg==len(curve)-1 and curve[-1].length-agent._curve_s<1e-7:
            if math.dist(curve[0].pose(0)[:2],curve[-1].pose(curve[-1].length)[:2])<1e-5:
                agent._curve_leg=0;agent._curve_s=0.0;self.laps+=1
                agent.follow.index=1;agent.follow.done=False
        if getattr(agent,'follow',None) and agent.follow.done and agent.kind=='PLANE':
            agent.follow.index=1;agent.follow.done=False;self.laps+=1

    def finish(self,agent):
        agent.altitude=self.original_altitude
        if getattr(agent,'_waiting_loop',None) is self:del agent._waiting_loop

    def to_dict(self):
        return dict(wait_type=self.kind,speed_mps=self.speed_mps,radius_m=self.radius_m,
            straight_m=self.straight_m,height_amplitude_m=self.height_amplitude_m,
            base_altitude_m=self.base_altitude_m,length_m=self.length_m,bounds_m=self.bounds_m,
            path=self.path)


def build_wait_loop(agent,free,bounds=None,scale=None):
    """At most six size/side checks; all samples include the platform envelope."""
    fixed=agent.kind=='PLANE'
    speed=wait_speed_for(agent)
    # Initial motion must also fit the turn while the controller decelerates.
    current=max(speed,getattr(agent,'ground_v',0.0),getattr(agent,'air_v',0.0))
    limits=limits_for(agent,current)
    body=envelope(agent)['footprint_radius_m']
    minimum=max(limits.min_turn_radius*1.25+1.0,2*body+1.0,speed*speed/max(limits.max_lateral_accel,.1))
    radius=max(minimum,80.0 if fixed else 4.0 if agent.kind=='QUAV' else minimum)
    straight=max(2*speed,2*radius if fixed else 8.0 if agent.kind=='QUAV' else 12.0)
    if scale is not None and not fixed:straight=max(4.0,straight*min(1.0,float(scale)/3.0))
    for factor in WAIT_SHRINK_FACTORS:
        r=max(minimum,radius*factor);leg=max(2.0,straight*factor)
        local=(racetrack(r,leg,max(1.0,min(8.0,r/12))) if agent.kind!='QUAV'
               else rounded_rectangle(r,leg))
        for side in (1,-1):
            points=[(agent.x+x*math.cos(agent.yaw)-side*y*math.sin(agent.yaw),
                     agent.y+x*math.sin(agent.yaw)+side*y*math.cos(agent.yaw)) for x,y in local]
            if bounds and any(not (bounds[0]+body<=x<=bounds[2]-body and bounds[1]+body<=y<=bounds[3]-body) for x,y in points):continue
            if not all(free(a,b) for a,b in zip(points,points[1:])):continue
            amplitude=(min(QUAV_HEIGHT_AMPLITUDE_M,max(0.0,limits.max_altitude_agl-agent.z))
                       if agent.kind=='QUAV' else 0.0)
            region=[min(x for x,y in points)-body,min(y for x,y in points)-body,
                    max(x for x,y in points)+body,max(y for x,y in points)+body]
            return WaitingLoop(points,'racetrack' if fixed else 'rounded_rectangle_3d' if agent.kind=='QUAV'
                else 'ground_shuttle',speed,r,leg,agent.z,amplitude,_length(points),region)
    return None


def update_wait_motion(agent):
    loop=getattr(agent,'_waiting_loop',None)
    if loop:loop.update(agent)


def router_bounds(router):
    if router is not None and all(hasattr(router,k) for k in ('x0','y0','x1','y1')):
        return (router.x0,router.y0,router.x1,router.y1)
    return None
