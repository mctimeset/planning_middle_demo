"""Curve evaluation must preserve the certified reference's floating results."""
import math
import random
import unittest

from continuous_motion import _at, _quintic


def reference(coefficients, t):
    p, v, a = [], [], []
    for c in coefficients:
        p.append(sum(c[j]*t**j for j in range(6)))
        v.append(sum(j*c[j]*t**(j-1) for j in range(1, 6)))
        a.append(sum(j*(j-1)*c[j]*t**(j-2) for j in range(2, 6)))
    norm = math.hypot(*v)
    curvature = (v[0]*a[1]-v[1]*a[0])/max(norm**3, 1e-15)
    return tuple(p), math.atan2(v[1], v[0]), curvature


class MotionEvaluationTests(unittest.TestCase):
    def test_random_curves_preserve_position_heading_and_curvature_exactly(self):
        rng = random.Random(73190)
        for _ in range(400):
            vectors = [(rng.uniform(-2000,2000),rng.uniform(-2000,2000))
                       for _ in range(6)]
            coefficients = _quintic(*vectors, rng.uniform(.01,2000))
            for t in (0.,1.,.5,*[rng.random() for _ in range(12)]):
                self.assertEqual(_at(coefficients,t),reference(coefficients,t))

    def test_zero_derivatives_and_signed_zero_keep_reference_heading(self):
        for value in (0.,-0.,1.,-1.):
            for coefficients in (((value,)*6,)*2,
                                  ((value,0.,0.,0.,0.,0.),)*2):
                for t in (0.,.25,.5,1.):
                    actual, expected = _at(coefficients,t),reference(coefficients,t)
                    self.assertEqual(actual,expected)
                    self.assertEqual(math.copysign(1,actual[1]),
                                     math.copysign(1,expected[1]))
