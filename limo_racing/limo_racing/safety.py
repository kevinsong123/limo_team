"""Pure geometry and obstacle-approach safety helpers (ROS-independent).

These checks are conservative approximations, not a collision-proof vehicle model.
"""
import math
import numpy as np


def path_curvature_safe(points, wheelbase=0.24, max_steer=0.42, spacing=0.20):
    """Reject detours with turns sharper than a bicycle model can follow.

    Checks a *smoothed* polyline sampled at ~0.2 m intervals. This cannot
    guarantee feasibility, but avoids sending obvious A* right-angle turns
    to the controller.
    """
    p=np.asarray(points,dtype=float)
    if p.ndim!=2 or p.shape[1]!=2 or len(p)<2 or not np.all(np.isfinite(p)):
        return False
    ds=np.linalg.norm(np.diff(p,axis=0),axis=1)
    if not np.any(ds>1e-6):return False
    s=np.r_[0.,np.cumsum(ds)]
    keep=np.r_[True, np.diff(s)>1e-6]
    p=p[keep];s=s[keep]
    if len(p)<2 or s[-1]<0.35:return False
    count=max(3,int(math.ceil(s[-1]/spacing))+1)
    query=np.linspace(0.,s[-1],count)
    q=np.column_stack([np.interp(query,s,p[:,j]) for j in range(2)])
    a=q[1:-1]-q[:-2]
    b=q[2:]-q[1:-1]
    c=q[2:]-q[:-2]
    denominator=np.linalg.norm(a,axis=1)*np.linalg.norm(b,axis=1)*np.linalg.norm(c,axis=1)
    cross=np.abs(a[:,0]*b[:,1]-a[:,1]*b[:,0])
    curvature=np.divide(2.*cross,denominator,out=np.full_like(cross,np.inf),where=denominator>1e-8)
    # Slightly relax a sampled polyline for discretization error, not the
    # vehicle's real steering limit: the controller verifies rollouts again.
    allowable=math.tan(max_steer)/wheelbase * 1.06
    return bool(np.all(curvature<=allowable))


def front_obstacle_distance(scan, half_angle_deg=15., sensor_yaw=0.):
    """Distance to closest valid return in front cone, infinity if no hit.

    Return zero for entirely corrupt NaN front beams, causing a safe stop.
    Positive inf signifies a valid no-return beam.
    """
    if scan is None:return 0.
    ranges=np.asarray(scan.ranges,dtype=float)
    if ranges.size==0:return 0.
    angles=float(scan.angle_min)+np.arange(ranges.size)*float(scan.angle_increment)+sensor_yaw
    wrapped=(angles+math.pi)%(2.*math.pi)-math.pi
    front=np.abs(wrapped)<math.radians(half_angle_deg)
    if not np.any(front):return 0.
    r=ranges[front]
    valid=(np.isposinf(r)|((np.isfinite(r))&(r>=max(0.,float(scan.range_min)))&(r<=float(scan.range_max))))
    if not np.any(valid):return 0.
    return float(np.min(r[valid]))


def obstacle_speed_cap(distance, maximum_speed=0.65, reaction_time=0.30,
                       brake_decel=1.6, front_clearance=0.35):
    """Limit speed so a conservative braking model stops before an obstacle.

    v*reaction_time + v²/(2*brake_decel) <= distance-front_clearance.
    """
    if not np.isfinite(distance):return float(maximum_speed)
    free=max(0.,float(distance)-float(front_clearance))
    v=-brake_decel*reaction_time+math.sqrt((brake_decel*reaction_time)**2+2*brake_decel*free)
    return max(0.,min(float(maximum_speed),v))
