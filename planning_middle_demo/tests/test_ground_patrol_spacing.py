import math
import unittest
from behaviors import PatrolBehavior
from city_nav import NavMap
from interop.message import parse_message
from interop.routing import Router
from tests.test_interop import formation, message


def patrol():
    raw=formation(constraints=[])
    raw['meta'].update(enforce_platform_profiles=True,ground_turn_clearance=True,
                       grid_bounds_m=[-100,-100,700,600])
    router=Router(parse_message(message(),raw),[])
    nav=NavMap((-100,-100,700,600),[]);nav.route_router=router
    behavior=PatrolBehavior(dict(job_id='P',pos=[0,0]),nav,['a','b','air'],
        dict(waypoints=[[0,0],[550,0],[550,400],[0,400]],cycles=1))
    behavior.set_platform_caps({'a':dict(kind='UGV',can_climb=False),
        'b':dict(kind='UGV',can_climb=False),
        'air':dict(kind='QUAV',can_climb=True,start_z=80)})
    return behavior


def point_at(behavior,pid,fraction):
    route=behavior.ground_routes[pid]
    arc=behavior._route_arc_list(pid,route)
    wanted=(fraction%1)*behavior.ground_route_perimeters[pid]
    for index,start in enumerate(route):
        end=route[(index+1)%len(route)];length=math.dist(start,end)
        if wanted<=arc[index]+length+1e-8:
            share=(wanted-arc[index])/max(length,1e-9)
            return tuple(start[j]+share*(end[j]-start[j]) for j in (0,1))
    raise AssertionError('arc outside route')


class GroundPatrolSpacingTests(unittest.TestCase):
    def test_two_ground_members_enter_opposite_arcs_despite_air_member(self):
        b=patrol()
        first,second=(b.ground_route_entries[pid] for pid in ('a','b'))
        self.assertGreater(math.dist(first,second),500)
        for pid,phase in [('a',0),('b',.5)]:
            self.assertLess(math.dist(b.ground_route_entries[pid],point_at(b,pid,phase)),12)
            route=b.ground_routes[pid]
            self.assertEqual(b._patrol_lookahead(pid,first,route,b.idx[pid]),
                             b.ground_route_entries[pid])

    def test_patrol_waits_for_assigned_ground_entries(self):
        b=patrol();first=b.ground_route_entries['a']
        poses={'a':first,'b':first,'air':b.ground_routes['air'][0]}
        b.visits['air']=[dict(index=0,t=0)]
        b._patrol_wait_started_at=0
        b._update_patrol_arrival(poses,100)
        self.assertEqual(b.phase,'机动')
        poses['b']=b.ground_route_entries['b']
        b._update_patrol_arrival(poses,101)
        self.assertEqual(b.phase,'巡逻')

    def test_uniform_phase_does_not_slow_the_leading_member(self):
        b=patrol()
        scales,_=b._spacing_speed({'a':point_at(b,'a',.1),'b':point_at(b,'b',.6)})
        self.assertEqual(scales,{'a':1.0,'b':1.0})

    def test_wraparound_slows_the_closing_follower(self):
        b=patrol()
        scales,_=b._spacing_speed({'a':point_at(b,'a',.98),'b':point_at(b,'b',.02)})
        self.assertLess(scales['a'],.6)
        self.assertEqual(scales['b'],1)
        scales,_=b._spacing_speed({'a':point_at(b,'a',.1),'b':point_at(b,'b',.1)})
        self.assertEqual(max(scales.values()),1)
        self.assertLess(min(scales.values()),.6)

    def test_completed_member_does_not_hold_back_remaining_patrol(self):
        b=patrol();b.cycles['a']=1
        scales,_=b._spacing_speed({'a':point_at(b,'a',.1),'b':point_at(b,'b',.12)})
        self.assertEqual(scales,{'b':1})
