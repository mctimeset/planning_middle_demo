"""Oriented boxes and continuous translation checks derived from body dimensions."""
import math
from interop.geometry import point_in_polygon


def rectangle(point, shape, yaw):
    c,s=math.cos(yaw),math.sin(yaw)
    a,b=shape['length_m']/2,shape['width_m']/2
    return [(point[0]+c*x-s*y,point[1]+s*x+c*y) for x,y in [(-a,-b),(a,-b),(a,b),(-a,b)]]


def hull(points):
    pts=sorted(set(points))
    def cross(a,b,c):return (b[0]-a[0])*(c[1]-a[1])-(b[1]-a[1])*(c[0]-a[0])
    lower=[]
    for p in pts:
        while len(lower)>1 and cross(lower[-2],lower[-1],p)<=0:lower.pop()
        lower.append(p)
    upper=[]
    for p in reversed(pts):
        while len(upper)>1 and cross(upper[-2],upper[-1],p)<=0:upper.pop()
        upper.append(p)
    return lower[:-1]+upper[:-1]


def overlap(a,b):
    def orient(p,q,r):return (q[0]-p[0])*(r[1]-p[1])-(q[1]-p[1])*(r[0]-p[0])
    def intersects(p,q,r,s):
        if max(p[0],q[0])+1e-9<min(r[0],s[0]) or max(r[0],s[0])+1e-9<min(p[0],q[0]) or max(p[1],q[1])+1e-9<min(r[1],s[1]) or max(r[1],s[1])+1e-9<min(p[1],q[1]):return False
        return orient(p,q,r)*orient(p,q,s)<=1e-9 and orient(r,s,p)*orient(r,s,q)<=1e-9
    if any(point_in_polygon(p,b) for p in a) or any(point_in_polygon(p,a) for p in b):return True
    return any(intersects(p,q,r,s) for p,q in zip(a,a[1:]+a[:1]) for r,s in zip(b,b[1:]+b[:1]))


def swept_box(start,end,shape,yaw=0):
    if math.dist(start[:2],end[:2])>1e-8:yaw=math.atan2(end[1]-start[1],end[0]-start[0])
    return hull(rectangle(start,shape,yaw)+rectangle(end,shape,yaw))


def separated(a0,a1,ea,b0,b1,eb,air_a,air_b):
    # SAT over a shared time interval. Rotation is bounded conservatively.
    lo,hi=0.,1.
    ya=a0[3] if len(a0)>3 else 0.;yb=b0[3] if len(b0)>3 else 0.
    def turn(p,q):return abs(math.remainder((q[3] if len(q)>3 else 0)-(p[3] if len(p)>3 else 0),2*math.pi))
    pad=math.hypot(ea['length_m'],ea['width_m'])/2*turn(a0,a1)+math.hypot(eb['length_m'],eb['width_m'])/2*turn(b0,b1)
    axes=[(math.cos(y),math.sin(y)) for y in (ya,ya+math.pi/2,yb,yb+math.pi/2)]
    def interval(d,v,bound):
        nonlocal lo,hi
        if abs(v)<1e-12:return abs(d)>bound+1e-9
        first,last=sorted(((-bound-d)/v,(bound-d)/v));lo=max(lo,first);hi=min(hi,last)
        return lo>hi+1e-9
    for x,y in axes:
        def support(e,angle):return abs(x*math.cos(angle)+y*math.sin(angle))*e['length_m']/2+abs(-x*math.sin(angle)+y*math.cos(angle))*e['width_m']/2
        d=(a0[0]-b0[0])*x+(a0[1]-b0[1])*y
        v=(a1[0]-a0[0]-b1[0]+b0[0])*x+(a1[1]-a0[1]-b1[1]+b0[1])*y
        sa=support(ea,ya);sb=support(eb,yb)
        if interval(d,v,sa+sb+pad):return True
    az0,az1=(a0[2],a1[2]) if air_a else (ea['height_m']/2,)*2
    bz0,bz1=(b0[2],b1[2]) if air_b else (eb['height_m']/2,)*2
    return interval(az0-bz0,az1-az0-bz1+bz0,(ea['height_m']+eb['height_m'])/2)


def swept_pose(before,after,shape):
    turn=math.remainder(after[3]-before[3],2*math.pi)
    count=max(1,math.ceil(abs(turn)/.05))
    pad=math.hypot(shape['length_m'],shape['width_m'])/2*(1-math.cos(abs(turn)/count/2))
    expanded=dict(shape,length_m=shape['length_m']+2*pad,width_m=shape['width_m']+2*pad)
    points=[]
    for i in range(count+1):
        t=i/count
        points.extend(rectangle((before[0]+t*(after[0]-before[0]),before[1]+t*(after[1]-before[1])),expanded,before[3]+turn*t))
    return hull(points)
