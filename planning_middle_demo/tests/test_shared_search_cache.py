import unittest
from unittest.mock import patch

from interop.message import parse_message
from interop.routing import Router,_SEARCH_CACHE
from tests.test_interop import formation,message


class SharedSearchCacheTests(unittest.TestCase):
    def setUp(self):
        _SEARCH_CACHE.clear()

    def scene(self,shift=0,height=None):
        obstacle=dict(type='no_go',applies_to='all',constraint_id='wall',
            area=dict(polygon=[[-5+shift,-20],[5+shift,-20],
                               [5+shift,20],[-5+shift,20]]))
        if height is not None:obstacle['height_m']=height
        form=formation(constraints=[obstacle])
        form['meta'].update(grid_bounds_m=[-80,-80,80,80],grid_cell_m=1)
        return parse_message(message(),form)

    def test_fresh_router_reuses_exact_search_without_aliasing_path(self):
        scene=self.scene()
        first=Router(scene,[])
        expected=first.route((-50,0),(50,0)).path
        second=Router(scene,[])
        actual=second.route((-50,0),(50,0)).path
        self.assertEqual(actual,expected)
        self.assertEqual(second.cache_stats['astar_shared_hits'],1)
        actual.append([123,456])
        third=Router(scene,[])
        self.assertEqual(third.route((-50,0),(50,0)).path,expected)

    def test_geometry_risk_and_exact_endpoints_do_not_share_searches(self):
        Router(self.scene(),[]).route((-50,0),(50,0))
        for scene,risk,start in ((self.scene(.00001),0,(-50,0)),
                                 (self.scene(),1,(-50,0)),
                                 (self.scene(),0,(-50.0000001,0))):
            router=Router(scene,[],risk_weight=risk)
            router.route(start,(50,0))
            self.assertEqual(router.cache_stats['astar_shared_hits'],0)

    def test_air_obstacle_height_keeps_its_own_grid(self):
        scene=self.scene(height=500)
        lower=Router(scene,[])
        low=lower.route((-50,0),(50,0),is_air=True,altitude_m=400).path
        upper=Router(scene,[])
        high=upper.route((-50,0),(50,0),is_air=True,altitude_m=600).path
        self.assertGreater(len(low),2)
        self.assertEqual(len(high),2)
        self.assertEqual(upper.cache_stats['astar_shared_hits'],0)

    def test_overridden_simplifier_keeps_its_validation_call(self):
        scene=self.scene()
        Router(scene,[]).route((-50,0),(50,0))
        router=Router(scene,[])
        with patch.object(router,'_los_simplify',wraps=router._los_simplify) as simplify:
            router.route((-50,0),(50,0))
        self.assertEqual(simplify.call_count,1)
        self.assertEqual(router.cache_stats['astar_shared_hits'],0)

    def test_search_cache_evicts_old_entries_at_its_bound(self):
        for i in range(1024):_SEARCH_CACHE[('old',i)]=((0,0),(1,1))
        Router(self.scene(),[]).route((-50,0),(50,0))
        self.assertEqual(len(_SEARCH_CACHE),1024)
        self.assertNotIn(('old',0),_SEARCH_CACHE)
