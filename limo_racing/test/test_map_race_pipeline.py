import math
from types import SimpleNamespace as NS

import numpy as np
import pytest

from limo_racing.hybrid_detour import hybrid_detour
from limo_racing.live_console import launch_args
from limo_racing.map_geometry import choose_racing_candidate, load_occupancy_grid, plan_raster
from limo_racing.map_tf import project_returns
from limo_racing.route_timing import estimated_route_time
from limo_racing.world_parser import grid_to_world, world_to_grid


def make_grid(values, resolution=.05):
    height, width = values.shape
    return NS(header=NS(frame_id='map'), data=values[::-1].ravel().tolist(),
              info=NS(height=height, width=width, resolution=resolution,
                      origin=NS(position=NS(x=-2., y=-3.),
                                orientation=NS(x=0., y=0., z=0., w=1.))))


def test_map_topic_is_default_and_yaml_is_optional():
    assert not any(arg.startswith('map_file:=') for arg in launch_args('race', '', .34, .43))
    assert 'map_file:=/tmp/map.yaml' in launch_args('race', '/tmp/map.yaml', .34, .43)


def test_grid_rows_origin_and_unknown_are_preserved():
    msg = make_grid(np.array([[100, 0, -1], [-1, 25, 0]]))
    raster, free = load_occupancy_grid(msg)
    np.testing.assert_array_equal(free, [[False, True, False], [False, False, True]])
    assert world_to_grid(*grid_to_world(2, 1, raster), raster) == (1, 2)
    msg.info.origin.orientation.z = .5
    with pytest.raises(ValueError, match='axis-aligned'):
        load_occupancy_grid(msg)


def test_time_ranking_still_enforces_requested_wall_margin():
    fast_but_close = (None, None, 4., (.33, .4, .6), 'below min')
    fastest_valid = (None, None, 5., (.35, .4, .6), 'fast')
    slowest = (None, None, 6., (.42, .5, .7), 'slow')
    assert choose_racing_candidate([slowest, fast_but_close, fastest_valid], .34, True)[0] == fastest_valid
    with pytest.raises(RuntimeError, match='minimum wall clearance'):
        choose_racing_candidate([fast_but_close], .34, True)


def test_scan_projects_lidar_yaw_and_offset():
    scan = NS(angle_min=0., angle_increment=0., ranges=[1., float('inf'), .1], range_min=.1, range_max=8.)
    tf = NS(translation=NS(x=2., y=3., z=0.),
            rotation=NS(x=0., y=0., z=math.sqrt(.5), w=math.sqrt(.5)))
    np.testing.assert_allclose(project_returns(scan, tf, 4.), [[2., 4.]])


def test_open_route_time_includes_acceleration_and_prefers_equal_endpoints():
    direct = np.array([[0., 0.], [2., 0.], [4., 0.]])
    detour = np.array([[0., 0.], [1., .5], [2., .9], [3., .5], [4., 0.]])
    assert estimated_route_time(direct, 1., 1.) == pytest.approx(4.)
    assert 4. < estimated_route_time(direct, 1., 0.) < estimated_route_time(detour, 1., 0.)


def test_ring_grid_produces_closed_racing_line():
    rr, cc = np.indices((195, 195))
    dist = np.hypot(rr-97, cc-97)
    msg = make_grid(np.where((dist > 50) & (dist < 79), 0, 100))
    path, speeds, lap_time, _, raster, _ = plan_raster(*load_occupancy_grid(msg), prefer_time=True)
    assert len(path) == len(speeds) >= 100
    assert np.linalg.norm(path[0] - path[-1]) < .18
    assert np.all(speeds > 0.) and np.max(speeds) <= 1.
    assert np.isfinite(lap_time)
    assert all(raster.structural_grid[world_to_grid(*point, raster)] == 0 for point in path)


def test_lidar_obstacle_blocks_straight_line_but_allows_ackermann_detour():
    raster, walk = load_occupancy_grid(make_grid(np.zeros((80, 140), dtype=int)))
    start, goal = np.array([-.5, -1.]), np.array([3.5, -1.])
    rr, cc = np.indices(walk.shape)
    row, col = world_to_grid(1.3, -1.0, raster)
    walk &= np.hypot(rr-row, cc-col) > 7
    assert not walk[row, col]
    route = hybrid_detour([*start, 0.], goal, 0., walk, raster)
    assert route is not None and np.linalg.norm(route[-1] - goal) < .25
    assert np.max(np.abs(route[:, 1] - start[1])) >= .35
    assert all(walk[world_to_grid(*point, raster)] for point in route)
