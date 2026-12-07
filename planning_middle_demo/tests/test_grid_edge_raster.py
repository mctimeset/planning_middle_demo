"""Capsule row filling must retain the original per-cell distance predicate."""
import random
import unittest

from interop.geometry import point_segment_distance
from interop.routing import _mark_edge_row


class GridEdgeRasterTests(unittest.TestCase):
    def test_rows_match_exhaustive_distance_with_existing_occupancy(self):
        rng=random.Random(31954)
        edges=[((-90.,0.),(90.,0.)),((0.,-90.),(0.,90.)),
               ((0.,0.),(0.,0.)),((-90.,1e-10),(90.,0.))]
        edges += [((rng.uniform(-100,100),rng.uniform(-100,100)),
                   (rng.uniform(-100,100),rng.uniform(-100,100)))
                  for _ in range(120)]
        for first,second in edges:
            for cell in (.5,1.,3.):
                for radius in (1e-9,.01,1.5,6.,20.):
                    height=rng.choice((first[1],second[1],0.,rng.uniform(-100,100)))
                    before=bytearray(rng.randrange(2) for _ in range(160))
                    expected=bytearray(before)
                    for column in range(2,158):
                        if point_segment_distance(
                                (-80+(column+.5)*cell,height),first,second)<radius:
                            expected[column]=1
                    _mark_edge_row(before,0,2,157,height,first,second,-80,cell,radius)
                    self.assertEqual(before,expected,(first,second,cell,radius,height))

    def test_exact_threshold_and_empty_column_range(self):
        for height in (-2.,-2.+1e-10,2.-1e-10,2.):
            actual=bytearray(200)
            _mark_edge_row(actual,0,0,199,height,(-100.,0.),(100.,0.),-100,1,2.)
            expected=bytearray(int(point_segment_distance(
                (-100+(i+.5),height),(-100.,0.),(100.,0.))<2.) for i in range(200))
            self.assertEqual(actual,expected)
        actual=bytearray(10)
        _mark_edge_row(actual,0,5,4,0,(0,0),(1,1),0,1,2)
        self.assertEqual(actual,bytearray(10))
