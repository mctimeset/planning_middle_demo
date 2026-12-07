import math
import random
from types import SimpleNamespace as NS
import unittest
from unittest.mock import patch

from traffic_contract import safe_speed


class SpeedHorizonTests(unittest.TestCase):
    def test_pruning_matches_all_peer_speed_rules_exactly(self):
        rng=random.Random(61993)
        kinds=('UGV','TANK','PLANE','QUAV')
        for _ in range(2500):
            def subject(pid):
                return NS(pid=pid,kind=rng.choice(kinds),x=rng.uniform(-500,500),
                    y=rng.uniform(-500,500),z=rng.choice((0,10,300,320)),
                    yaw=rng.uniform(-math.pi,math.pi),speed=rng.uniform(.1,40),
                    ground_v=rng.uniform(-2,20),air_v=rng.uniform(0,45),
                    target=(rng.uniform(-500,500),rng.uniform(-500,500)),
                    arrive_tol=rng.choice((0,.45,6,25)))
            agent=subject('own')
            peers=[subject(str(i)) for i in range(8)]
            wanted=rng.uniform(-5,40)
            dt=rng.choice((.05,.1,.2))
            with patch('traffic_contract._outside_speed_horizon',return_value=False):
                expected=safe_speed(agent,peers,wanted,dt)
            self.assertEqual(safe_speed(agent,peers,wanted,dt),expected)
