import math
import numpy as np
import pytest
from limo_racing.recovery import Breadcrumbs, GlobalBacktrack, reverse_steer, reverse_rollout


def straight_history():
    h=Breadcrumbs()
    for x in np.arange(0.0,1.55,0.06):
        h.add((x,0.0,0.0),0.4)
    return h


def test_backtrack_known_corridor():
    h=straight_history()
    target=h.previous_target(np.array([1.52,0.0,0.0]))
    assert target is not None
    assert target[0]<1.3
    assert abs(target[1])<1e-9
    assert abs(reverse_steer((1.52,0.,0.),target))<1e-6


def test_reverse_rollout_is_on_visited_straight():
    h=straight_history()
    for x,y in reverse_rollout((1.52,0.0,0.0),0.,speed=-0.14,horizon=1.):
        assert h.near_history((x,y))
        assert x <= 1.52


def test_backtrack_rejects_short_or_unvisited_history():
    h=Breadcrumbs()
    for x in (0.,0.06,0.12):h.add((x,0.,0.),0.5)
    assert h.previous_target((0.13,0.,0.)) is None
    h=straight_history()
    assert h.previous_target((5.,3.,0.)) is None
    assert not h.near_history((5.,3.))


def test_steer_reverse_target_must_be_behind():
    assert reverse_steer((0,0,0),(1.,0.)) is None
    assert abs(reverse_steer((0,0,0),(-1.,0.)))<1e-10
    assert reverse_steer((0,0,0),(-1.,0.3))>0
    assert reverse_steer((0,0,0),(-1.,-0.3))<0


def test_reverse_rollout_curves_with_steer():
    route=reverse_rollout((0.,0.,0.),0.2)
    assert route[-1][0]<0
    assert route[-1][1]>0


def test_no_add_during_reverse():
    h=Breadcrumbs()
    assert not h.add((0.,0.,0.),-0.12)
    assert not h.poses


def test_trim_history_after_backing_up():
    h=straight_history()
    h.trim_to_pose((0.95,0.,0.))
    assert h.poses[-1][0]<1.05
    assert h.previous_target((0.95,0.,0.)) is not None


def test_localization_jump_breaks_the_recorded_corridor():
    h = straight_history()
    assert h.add((4., 2., 0.), .20)
    assert len(h.poses) == 1
    assert not h.near_history((1.5, 0.))


def test_open_backtrack_clips_to_traveled_arc_length():
    trail = [(x, 1.) for x in np.arange(0., .25, .05)]
    ref = GlobalBacktrack(trail, distance=.35, closed=False)
    assert ref.begin((.20, 1., 0.))
    assert ref.distance == pytest.approx(.20)
    assert ref.target() == pytest.approx((0., 1.))
    assert ref.point_at(-.3) == pytest.approx((0., 1.))
    assert ref.update((.08, 1., 0.)) == pytest.approx(.12)
    assert not ref.on_corridor((.08, 1.35))
