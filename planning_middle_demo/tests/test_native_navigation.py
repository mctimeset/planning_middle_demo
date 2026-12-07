import math
import os
import random
import unittest
from unittest.mock import patch

from interop.geometry import point_segment_distance,segment_polygon_distance
from interop.message import parse_message
from interop.native_navigation import _load,find_path,rasterize_edge,segment_clear
from interop.routing import Router,NoRouteError
from tests.test_interop import formation,message


def reference_edge(blocked,nx,ny,x0,y0,cell,margin,first,second):
    bottom,top=min(first[1],second[1])-margin,max(first[1],second[1])+margin
    dy=second[1]-first[1]
    for row in range(max(0,math.floor((bottom-y0)/cell)-1),
                     min(ny-1,math.ceil((top-y0)/cell)+1)+1):
        height=y0+(row+.5)*cell
        if not bottom<=height<=top:continue
        if dy:
            limits=sorted(((height-margin-first[1])/dy,(height+margin-first[1])/dy))
            lower,upper=max(0.,limits[0]),min(1.,limits[1])
            if lower>upper:continue
            positions=(first[0]+lower*(second[0]-first[0]),first[0]+upper*(second[0]-first[0]))
        else:positions=(first[0],second[0])
        left,right=min(positions)-margin,max(positions)+margin
        for col in range(max(0,math.floor((left-x0)/cell)-1),
                         min(nx-1,math.ceil((right-x0)/cell)+1)+1):
            point=(x0+(col+.5)*cell,height)
            if (left<=point[0]<=right and not blocked[row*nx+col]
                    and point_segment_distance(point,first,second)<margin+1e-9):
                blocked[row*nx+col]=1


class NativeFallbackTests(unittest.TestCase):
    def test_explicit_disable_keeps_the_python_fallback(self):
        _load.cache_clear()
        try:
            with patch.dict(os.environ,MARL_NAV_NATIVE='off'):
                self.assertIsNone(find_path(bytearray(4),2,2,0,3))
                self.assertFalse(rasterize_edge(bytearray(4),2,2,0,0,1,1,(0,0),(1,1)))
        finally:_load.cache_clear()


class NativeNavigationTests(unittest.TestCase):
    def setUp(self):
        if _load() is None:self.skipTest('Optional native library is not built')

    def test_random_searches_preserve_the_python_path_and_tie_order(self):
        rng=random.Random(72904)
        form=formation(constraints=[])
        form['meta'].update(grid_bounds_m=[0,0,26,22],grid_cell_m=1)
        scene=parse_message(message(),form)
        for _ in range(220):
            router=Router(scene,[])
            grid=bytearray(int(rng.random()<.23) for _ in range(router.nx*router.ny))
            first,last=28,len(grid)-29
            grid[first]=grid[last]=0
            start=router._center(first%router.nx,first//router.nx)
            goal=router._center(last%router.nx,last//router.nx)
            def solve():
                try:return router._astar(start,goal,blocked=grid)
                except NoRouteError as error:return str(error)
            with patch('interop.native_navigation.find_path',return_value=None):expected=solve()
            self.assertEqual(solve(),expected)

    def test_rasterized_edges_preserve_every_original_cell(self):
        rng=random.Random(81806)
        cases=[((-35,0),(35,0)),((0,-30),(0,30)),((0,0),(0,0)),
               ((-30,1e-10),(30,0)),((1e8,1e8),(1e8+20,1e8+20))]
        cases += [((rng.uniform(-45,45),rng.uniform(-35,35)),
                   (rng.uniform(-45,45),rng.uniform(-35,35))) for _ in range(160)]
        for first,second in cases:
            for margin in (0.,.5,1.5,6.1908573473):
                before=bytearray(int(rng.random()<.15) for _ in range(90*70))
                expected=bytearray(before)
                reference_edge(expected,90,70,-45,-35,1,margin,first,second)
                self.assertTrue(rasterize_edge(before,90,70,-45,-35,1,margin,first,second))
                self.assertEqual(before,expected,(first,second,margin))

    def test_risk_weighted_search_keeps_the_python_cost_model(self):
        form=formation(constraints=[])
        form['meta'].update(grid_bounds_m=[0,0,26,22],grid_cell_m=1)
        router=Router(parse_message(message(),form),[],risk_weight=1)
        grid=bytearray(router.nx*router.ny)
        with patch('interop.native_navigation.find_path',side_effect=AssertionError('native weighted search')):
            self.assertTrue(router._astar((1.5,1.5),(20.5,20.5),blocked=grid))

    def test_fast_clear_certificates_match_the_exact_polygon_predicate(self):
        rng=random.Random(40157)
        polygons=[[[-15,-12],[15,-12],[15,12],[-15,12]],
                  [[-15,-12],[15,-12],[15,-4],[-3,-4],[-3,12],[-15,12]],
                  [[0,0],[15,0],[15,15],[0,15],[0,0]]]
        certified=0
        for polygon in polygons:
            buffers={}
            for _ in range(4000):
                start=(rng.uniform(-40,40),rng.uniform(-40,40))
                end=(rng.uniform(-40,40),rng.uniform(-40,40))
                radius=rng.choice((1e-9,.5,2.133,6.1908573473))
                if segment_clear(start,end,polygon,radius,buffers):
                    certified+=1
                    self.assertGreater(segment_polygon_distance(start,end,polygon),radius)
        self.assertGreater(certified,1000)

    def test_intersections_and_threshold_uncertainty_use_the_original_check(self):
        polygon=[[-10,-10],[10,-10],[10,10],[-10,10]]
        for start,end,radius in (((-20,0),(20,0),1e-9),
                                 ((0,0),(1,1),1),
                                 ((-20,11),(20,11),1)):
            self.assertFalse(segment_clear(start,end,polygon,radius,{}))
