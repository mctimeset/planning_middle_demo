import math
from types import SimpleNamespace as NS
import unittest
from unittest.mock import patch

from behavior_runtime import AgentState
from mock_fleet import MockFleet
from motion_contract import MissionBudget, advance_fixed_wing
from traffic_contract import Traffic


class ReturnNavigationTests(unittest.TestCase):
    def test_fixed_wing_keeps_turning_room_before_switching_to_return(self):
        agent = AgentState('plane', 450, 500, yaw=0, kind='PLANE',
            z=320, can_climb=True, speed=28.3, air_v=28.3,
            path=[(450, 500), (995, 500)], follow=NS(index=1, done=False))
        positions = []
        for tick in range(800):
            if tick == 80:
                agent.path = [(agent.x, agent.y), (200, 500)]
                agent.follow = NS(index=1, done=False)
            before = (agent.x, agent.y)
            advance_fixed_wing(agent, .1, 28.3, bounds=(0, 0, 1000, 1000))
            self.assertAlmostEqual(math.dist(before, (agent.x, agent.y)), 2.83, places=7)
            self.assertTrue(0 <= agent.x <= 1000 and 0 <= agent.y <= 1000)
            positions.append((agent.x, agent.y))
            if tick > 80 and math.dist((agent.x, agent.y), (200, 500)) < 25:
                break
        self.assertLess(math.dist((agent.x, agent.y), (200, 500)), 25)
        self.assertLess(max(point[0] for point in positions), 1000)

    def test_parked_peers_do_not_trap_returning_tank(self):
        start = (-144.79023738467518, -203.64749295655062)
        home = (-120.0, -220.0)
        path = [start, (-144.61819169647094, -203.27259105960266), home]
        router = NS(profile_segment_free=lambda *args: True,
                    route=lambda *args, **kwargs: NS(path=path))
        fleet = MockFleet(motion='real', nav=NS(route_router=router),
                          home={'rover_22': home})
        fleet.platforms['rover_22'] = dict(pos=start, z=0, yaw=1.1405587878542978,
            battery=100, active=False, dead=False,
            _mission_budget=MissionBudget(5000, 100000, last_end=0),
            return_profile=dict(kind='TANK', speed=15, can_climb=False,
                                enforce_profiles=True, move_cost=0))
        for pid, point in [('rover_15', (-135.0, -205.0)),
                           ('rover_17', (-150.0, -215.0))]:
            fleet.platforms[pid] = dict(pos=point, z=0, yaw=0, _motion_v=0,
                _motion_target=point, active=False, dead=False,
                return_profile=dict(kind='UGV', speed=10, can_climb=False,
                                    enforce_profiles=True, move_cost=0))
        fleet.traffic = Traffic(fleet)
        with patch('profile_return._check_return_progress'):
            for now in range(1, 301):
                fleet.motion_offsets = {}
                fleet.traffic.reset()
                fleet.step_returns(now, set())
                if not fleet.returns_pending():
                    break
        result = fleet.return_state['rover_22']
        self.assertEqual(result['status'], 'returned', result)
        self.assertLess(math.dist(fleet.platforms['rover_22']['pos'], home), .5)


if __name__ == '__main__':
    unittest.main()
