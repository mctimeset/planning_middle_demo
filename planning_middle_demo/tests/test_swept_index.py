import random
import unittest
from types import SimpleNamespace
from unittest.mock import patch

from interop.message import parse_message
from interop.routing import Router
from tests.test_interop import formation,message


class SweptIndexTests(unittest.TestCase):
    def test_static_query_cache_retains_its_original_fifo_bound(self):
        router=Router(parse_message(message(),formation(constraints=[])),[])
        for i in range(8192):
            router.profile_segment_free((i/100,0),(i/100+.1,0),'UGV')
        first=next(iter(router._sweep_cache))
        last=next(reversed(router._sweep_cache))
        router.profile_segment_free(first[0],first[1],'UGV',first[3],first[4])
        router.profile_segment_free((90,0),(90.1,0),'UGV')
        self.assertEqual(len(router._sweep_cache),8192)
        self.assertNotIn(first,router._sweep_cache)
        self.assertIn(last,router._sweep_cache)

    def test_translation_query_reuses_heading_independent_static_clearance(self):
        router=Router(parse_message(message(),formation(constraints=[])),[])
        a=SimpleNamespace(kind='TANK',yaw=0.0,motion_spec={})
        b=SimpleNamespace(kind='TANK',yaw=1.2,motion_spec={})
        with patch.object(router,'_profile_segment_free_uncached',
                          wraps=router._profile_segment_free_uncached) as query:
            router.profile_segment_free((20,20),(40,20),a)
            router.profile_segment_free((20,20),(40,20),b)
            self.assertEqual(query.call_count,1)
            # A stationary pose still depends on body orientation.
            router.profile_segment_free((20,20),(20,20),a)
            router.profile_segment_free((20,20),(20,20),b)
            self.assertEqual(query.call_count,3)

    def test_two_level_index_matches_coarse_exact_geometry_for_every_scope(self):
        rng=random.Random(51931)
        obstacles=[]
        for i in range(60):
            x,y=rng.uniform(-150,150),rng.uniform(-150,150)
            w,h=rng.uniform(1,30),rng.uniform(1,30)
            obstacles.append(dict(type='no_go',applies_to=rng.choice(('ground','air','all')),
                height_m=rng.choice((10,300,500)),
                area=dict(polygon=[[x,y],[x+w,y],[x+w,y+h],[x,y+h]])))
        form=formation(constraints=obstacles)
        form['meta'].update(grid_bounds_m=[-200,-200,200,200],enforce_platform_profiles=True)
        scene=parse_message(message(),form)
        actual,reference=Router(scene,[]),Router(scene,[])
        reference._sweep_cell_m=100.0
        for _ in range(1800):
            start=(rng.uniform(-210,210),rng.uniform(-210,210))
            scale=rng.choice((.1,3.,30.,300.))
            end=(start[0]+rng.uniform(-scale,scale),start[1]+rng.uniform(-scale,scale))
            kind=rng.choice(('UGV','TANK','PLANE','QUAV'))
            z0,z1=rng.choice(((0,0),(10,20),(300,320),(600,600)))
            with patch('interop.native_navigation.segment_clear',return_value=False):
                expected=reference.profile_segment_free(start,end,kind,z0,z1)
            self.assertEqual(actual.profile_segment_free(start,end,kind,z0,z1),expected,
                             (start,end,kind,z0,z1))
