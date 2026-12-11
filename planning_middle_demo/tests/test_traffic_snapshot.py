"""Fast traffic checks must retain snapshot ordering and future-stop guards."""
import math
import random
from types import SimpleNamespace
import unittest

from traffic_contract import Traffic,TrafficConflict,separated


def reference_check(traffic,pid,kind,t,dt,a,b,exclude):
    profile=traffic.fleet.platforms.get(pid,{}).get('return_profile') or {}
    subject=SimpleNamespace(kind=kind,motion_spec=profile.get('motion',{}))
    starts=traffic.subjects(t,exclude)
    ends={peer.pid:peer for peer in traffic.subjects(t+dt,exclude)}
    for other in starts:
        if other.pid==pid:continue
        end=ends[other.pid]
        first=(other.x,other.y,other.z,other.yaw)
        last=(end.x,end.y,end.z,end.yaw)
        if not separated(a,b,subject,first,last,other):return other.pid
        if kind in ('UGV','TANK'):
            finish=t+dt
            horizon=math.ceil(finish-1e-8)
            for at,duration,first,last in traffic.rows.get(other.pid,()):
                lo,hi=max(finish,at),min(horizon,at+duration)
                if hi<=lo+1e-8:continue
                p=tuple(x+(lo-at)/duration*(y-x) for x,y in zip(first,last))
                q=tuple(x+(hi-at)/duration*(y-x) for x,y in zip(first,last))
                if not separated(b,b,subject,p,q,other):return other.pid
    return None


class TrafficSnapshotTests(unittest.TestCase):
    def test_quad_broad_phase_keeps_operating_gap_with_different_altitudes(self):
        fleet=SimpleNamespace(platforms={
            'own':dict(pos=(0,0),z=30,yaw=0,
                       return_profile=dict(kind='QUAV',speed=4,enforce_profiles=True)),
            'peer':dict(pos=(8,0),z=50,yaw=0,
                        return_profile=dict(kind='QUAV',speed=4,enforce_profiles=True))})
        traffic=Traffic(fleet)
        pose=(0,0,30,0)
        self.assertEqual(reference_check(traffic,'own','QUAV',0,.1,pose,pose,()),'peer')
        with self.assertRaises(TrafficConflict):
            traffic.check('own','QUAV',0,.1,pose,pose)

    def test_custom_envelopes_and_replaced_motion_reach_direct_checks(self):
        from interop.platform_profiles import motion_spec_for
        fleet=SimpleNamespace(platforms={})
        for pid,kind,x,z in [('own','UGV',0,0),('peer','QUAV',0,300)]:
            fleet.platforms[pid]=dict(pos=(x,0),z=z,yaw=0,
                return_profile=dict(kind=kind,speed=10,enforce_profiles=True,
                                    motion=motion_spec_for(kind)))
        traffic=Traffic(fleet)
        ground=(0,0,0,0)
        traffic.check('own','UGV',0,.1,ground,ground)
        fleet.platforms['peer'].update(pos=(7,0),z=0)
        for width in (1,30,1):
            spec=motion_spec_for('QUAV')
            spec['envelope'].update(width_m=width,footprint_radius_m=width)
            fleet.platforms['peer']['return_profile']['motion']=spec
            expected=reference_check(traffic,'own','UGV',0,.1,ground,ground,())
            actual=None
            try:traffic.check('own','UGV',0,.1,ground,ground)
            except TrafficConflict as error:actual=error.other_pid
            self.assertEqual(actual,expected)

    def test_direct_checks_match_subject_snapshots_and_first_conflict(self):
        rng=random.Random(58291)
        classes=('UGV','TANK','PLANE','QUAV')
        for _ in range(50):
            fleet=SimpleNamespace(platforms={})
            traffic=Traffic(fleet)
            for i in range(20):
                kind=rng.choice(classes)
                pose=(rng.uniform(-20,20),rng.uniform(-20,20),
                      rng.choice((0,5,15,300)),rng.uniform(-math.pi,math.pi))
                fleet.platforms[str(i)]=dict(pos=pose[:2],z=pose[2],yaw=pose[3],
                    dead=i==18,disabled=i in (16,17),withdrawing=i==17,
                    return_profile=dict(kind=kind,speed=10,enforce_profiles=i!=19))
                if i%2:
                    mid=(pose[0]+1,pose[1]-1,pose[2]+1,pose[3]+.1)
                    traffic.commit(str(i),0,.5,pose,mid)
                    traffic.commit(str(i),.5,.5,mid,pose)
            for tick in range(10):
                t=tick*.1
                kind=rng.choice(classes)
                a=(rng.uniform(-20,20),rng.uniform(-20,20),rng.choice((0,10,300)),0)
                b=(a[0]+rng.uniform(-4,4),a[1]+rng.uniform(-4,4),a[2]+1,0)
                exclude=('3','7')
                expected=reference_check(traffic,'own',kind,t,.1,a,b,exclude)
                actual=None
                try:traffic.check('own',kind,t,.1,a,b,exclude)
                except TrafficConflict as error:actual=error.other_pid
                self.assertEqual(actual,expected)
