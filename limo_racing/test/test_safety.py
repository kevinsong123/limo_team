import math
from types import SimpleNamespace
import numpy as np
from limo_racing.safety import path_curvature_safe, obstacle_speed_cap, front_obstacle_distance


def test_detour_turn_radius():
    arc=np.linspace(0.,math.pi/2,101)
    gentle=np.column_stack((0.9*np.sin(arc),0.9*(1.-np.cos(arc))))
    tight=np.column_stack((0.25*np.sin(arc),0.25*(1.-np.cos(arc))))
    assert path_curvature_safe(gentle)
    assert not path_curvature_safe(tight)


def test_front_obstacle_distance():
    scan=SimpleNamespace(ranges=[1.4,.7,math.inf,float('nan'),2.3], angle_min=-.12,angle_increment=.06,range_min=.10,range_max=12.)
    assert abs(front_obstacle_distance(scan)-.7)<1e-8
    scan.ranges=[float('nan')]*5
    assert front_obstacle_distance(scan)==0.
    scan.ranges=[math.inf]*5
    assert math.isinf(front_obstacle_distance(scan))


def test_braking_cap():
    assert abs(obstacle_speed_cap(math.inf)-0.65)<1e-9
    assert obstacle_speed_cap(.60)<.65
    assert obstacle_speed_cap(.36)<.2
    assert obstacle_speed_cap(.1)==0.
    d=np.linspace(.35,3.,30)
    limits=[obstacle_speed_cap(float(x)) for x in d]
    assert limits==sorted(limits)
