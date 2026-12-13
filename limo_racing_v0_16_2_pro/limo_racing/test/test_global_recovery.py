import math
import numpy as np
from limo_racing.recovery import GlobalBacktrack, FailedRouteMemory, reverse_steer, reverse_rollout


def circle(r=2.5, n=400):
    a=np.linspace(0,2*math.pi,n,endpoint=False)
    return np.column_stack((r*np.cos(a),r*np.sin(a)))


def tangent_at(theta):
    return theta+math.pi/2


def test_reverse_exact_global_arc_length_and_lap_wrap():
    path=circle()
    ref=GlobalBacktrack(path,distance=.50)
    start_theta=.02
    start=(2.5*math.cos(start_theta),2.5*math.sin(start_theta),tangent_at(start_theta))
    assert ref.begin(start)
    assert np.linalg.norm(ref.target()-ref.point_at(ref.start_s-.22)) < .001
    for travelled in np.linspace(0,.5,21):
        theta=start_theta-travelled/2.5
        pose=(2.5*math.cos(theta),2.5*math.sin(theta),tangent_at(theta))
        progress=ref.update(pose)
        assert progress is not None
        assert abs(progress-travelled)<.002
    assert abs(progress-.5)<.002
    assert np.linalg.norm(ref.target()-ref.point_at(ref.start_s-.5))<1e-9


def test_reverse_reference_rejects_far_from_global_or_wrong_heading():
    p=circle()
    assert not GlobalBacktrack(p).begin((5.,5.,0.))
    assert not GlobalBacktrack(p).begin((2.5,0.,-math.pi/2))
    ref=GlobalBacktrack(p)
    assert ref.begin((2.5,0.,math.pi/2))
    assert ref.update((6.,5.,math.pi/2)) is None


def test_rear_steering_tracks_curved_global_corridor():
    r=3.0;path=circle(r)
    ref=GlobalBacktrack(path)
    pose=(r,0.,math.pi/2)
    assert ref.begin(pose)
    steer=reverse_steer(pose,ref.target())
    assert steer is not None
    assert abs(steer)<.42
    for x,y in reverse_rollout(pose,steer,speed=-.14,horizon=.6):
        assert ref.on_corridor((x,y),tolerance=.20)


def test_failed_route_memory_never_accepts_immediate_same_corridor():
    m=FailedRouteMemory()
    failed=np.column_stack((np.linspace(0.,4.,70),np.zeros(70)))
    assert m.add(failed)
    repeated=np.column_stack((np.linspace(-.5,3.5,70),np.zeros(70)))
    assert not m.different(repeated)
    x=np.linspace(-.5,3.5,80)
    y=.52*np.sin(np.clip((x-.1)/1.5,0,1)*math.pi)
    different=np.column_stack((x,y))
    assert m.different(different)
    m.clear()
    assert m.different(repeated)


def test_failed_route_memory_checks_all_recent_failures():
    m=FailedRouteMemory()
    p=np.column_stack((np.linspace(0,3,60),np.zeros(60)))
    assert m.add(p)
    p2=p+np.array([0.,.5])
    assert m.add(p2)
    assert not m.different(p)
    assert not m.different(p2)


def test_failed_corridor_penalty_finds_opposite_safe_detour():
    """A previously used side of an obstacle should be discouraged."""
    import cv2
    from types import SimpleNamespace
    from limo_racing.hybrid_detour import hybrid_detour, _point_free
    res=.05;h,w=80,160
    raster=SimpleNamespace(origin_x=0.,origin_y=-2.,resolution=res)
    walk=np.zeros((h,w),dtype=np.uint8)
    for row in range(h):
        y=-2.+(h-1-row+.5)*res
        if abs(y)<.7:
            walk[row,10:150]=1
    yy,xx=np.ogrid[:h,:w]
    walk[((xx-40)**2+(yy-39)**2)<=(.29/res)**2]=0
    walk=walk.astype(bool)
    clearance=cv2.distanceTransform(walk.astype(np.uint8),cv2.DIST_L2,5)
    start=(.8,0.,0.);goal=(4.,0.)
    first=hybrid_detour(start,goal,0.,walk,raster,clearance=clearance)
    assert first is not None
    memory=FailedRouteMemory()
    assert memory.add(first)
    marks=np.ones((h,w),dtype=np.uint8)*255
    for x,y in first:
        row=h-1-int(math.floor((y-raster.origin_y)/res))
        col=int(math.floor((x-raster.origin_x)/res))
        cv2.circle(marks,(col,row),2,0,-1)
    penalty=np.exp(-cv2.distanceTransform(marks,cv2.DIST_L2,5)*res/.28)
    second=hybrid_detour(start,goal,0.,walk,raster,clearance=clearance,
                         avoid_penalty=penalty)
    assert second is not None
    assert memory.different(second)
    assert all(_point_free(x,y,walk,raster) for x,y in second)
