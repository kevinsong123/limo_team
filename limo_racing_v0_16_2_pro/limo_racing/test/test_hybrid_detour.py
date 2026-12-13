from types import SimpleNamespace
import numpy as np
from limo_racing.hybrid_detour import hybrid_detour, _point_free


def corridor(half_width):
    resolution=.05
    h,w=80,160
    r=SimpleNamespace(origin_x=0.,origin_y=-2.,resolution=resolution)
    grid=np.zeros((h,w),dtype=np.uint8)
    for row in range(h):
        y=-2.+(h-1-row+.5)*resolution
        if abs(y)<half_width:grid[row,10:150]=1
    # Obstacle centered on the nominal global racing line.
    yy,xx=np.ogrid[:h,:w]
    cx=int(2./resolution)
    cy=h-1-int((0.-r.origin_y)/resolution)
    grid[((xx-cx)**2+(yy-cy)**2)<=(.29/resolution)**2]=0
    return grid.astype(bool),r


def test_bicycle_detour_goes_around_real_obstacle():
    walk,r=corridor(.7)
    path=hybrid_detour((.8,0.,0.),(4.,0.),0.,walk,r)
    assert path is not None and len(path)>8
    assert min(np.abs(path[:,1]))<.1
    assert np.max(np.abs(path[:,1]))>.2
    assert np.linalg.norm(path[-1]-np.array([4.,0.]))<.24
    assert all(_point_free(x,y,walk,r) for x,y in path)


def test_no_path_through_too_narrow_corridor():
    walk,r=corridor(.24)
    assert hybrid_detour((.8,0.,0.),(4.,0.),0.,walk,r) is None
