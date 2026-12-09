import math
import unittest
import numpy as np
from limo_racing.common import bicycle_step, nearest_forward_index, segment_points, wrap

class CoreTests(unittest.TestCase):
    def test_straight_car(self):
        x,y,a=bicycle_step(0,0,0,1.0,0,1.0)
        self.assertAlmostEqual(x,1.0)
        self.assertAlmostEqual(y,0.)
        self.assertAlmostEqual(a,0.)

    def test_ackermann_turn(self):
        x,y,a=bicycle_step(0,0,0,1.0,0.42,.1)
        self.assertGreater(y,0)
        self.assertGreater(a,0)
        self.assertLess(a,.2)

    def test_path_progress(self):
        t=np.linspace(0,2*math.pi,100,endpoint=False)
        p=np.column_stack((np.cos(t),np.sin(t)))
        self.assertEqual(nearest_forward_index(p,p[3],last=1),3)
        self.assertGreater(len(segment_points(p,0,.5)),3)

    def test_angles(self):
        self.assertAlmostEqual(wrap(3*math.pi),-math.pi)

if __name__=='__main__':unittest.main()
