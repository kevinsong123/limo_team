"""ROS-independent forward speed selection for LIMO Ackermann control.

Goal: cruise at the 1.0 m/s limit whenever a collision-checked rollout can
track the selected path. Smaller commands are used only when speed, geometry,
turn-rate or obstacle limits require them. This is not a guarantee that the
actual robot can always travel at its commanded speed.
"""
import math
import numpy as np

from .common import bicycle_step, wrap


def accelerate_with_safety_cap(desired, previous, dt, accel_limit, safe_cap):
    """Ramp acceleration; apply a *hard* safety cap to braking commands.

    Previous v0.7 implementation could command ABOVE safe_cap while trying to
    honor a per-tick deceleration bound; that can delay emergency braking.
    The actual achievable braking deceleration must still be verified on LIMO.
    """
    values=(desired,previous,dt,accel_limit,safe_cap)
    if not all(math.isfinite(float(v)) for v in values):
        return 0.0
    if desired<=0. or safe_cap<=0.:
        return 0.0
    return max(0.0,min(float(desired),float(safe_cap),
                       max(0.0,float(previous))+max(0.0,float(accel_limit))*max(0.0,float(dt))))


def fastest_safe_command(path, pose, speed_cap, steer_ref, prev_steer,
                         is_safe_xy, wheelbase=.24, max_steer=.42,
                         max_yaw_rate=1.55, rollout_s=1.3):
    """Pick fastest feasible forward command; optimize steering within each speed.

    All rollouts must remain inside the inflated live safety grid, satisfy
    Ackermann yaw constraints and end close and aligned to the reference path.
    Slower candidates only compete after faster candidates prove infeasible.
    """
    path=np.asarray(path,dtype=float)
    if (path.ndim!=2 or path.shape[1]!=2 or len(path)<2 or
            not np.all(np.isfinite(path)) or not np.all(np.isfinite(pose)) or
            not math.isfinite(float(speed_cap)) or float(speed_cap)<.08 or
            not math.isfinite(float(steer_ref)) or wheelbase<=0 or
            max_yaw_rate<=0 or max_steer<=0):
        return None
    vmax=min(1.0,float(speed_cap))  # immutable physical speed ceiling
    speeds=sorted(set(min(vmax,v) for v in (.20,.30,.42,.55,.70,.85,1.0)
                      if min(vmax,v)>=.08),reverse=True)
    steers=sorted(set(float(np.clip(steer_ref+d,-max_steer,max_steer))
                      for d in (-.25,-.17,-.10,-.05,0.,.05,.10,.17,.25))
                  | {-float(max_steer),0.,float(max_steer)})
    x,y,yaw=[float(z) for z in pose]
    dt=.10
    steps=max(9,int(math.ceil(rollout_s/dt)))
    segment_vectors=np.diff(path,axis=0)
    cumulative=np.r_[0.,np.cumsum(np.linalg.norm(segment_vectors,axis=1))]
    for speed in speeds:
        candidate=None;candidate_score=float('inf')
        # At full speed track the path closely. When geometry forces slower
        # motion, allow a wider tracking corridor to recover alignment.
        if speed>=.75:
            max_error,max_heading=.23,.48
        elif speed>=.50:
            max_error,max_heading=.30,.65
        else:
            max_error,max_heading=.42,.85
        for steer in steers:
            if abs(speed*math.tan(steer)/wheelbase)>max_yaw_rate+1e-7:
                continue
            # Avoid demanding abrupt steering at near-maximal speed.
            if speed>=.75 and abs(steer-prev_steer)>.18:
                continue
            px,py,heading=x,y,yaw
            clear=True
            for _ in range(steps):
                px,py,heading=bicycle_step(px,py,heading,speed,steer,dt,wheelbase)
                if not is_safe_xy(px,py):
                    clear=False;break
            if not clear:
                continue
            diffs=path-np.array([px,py])
            d2=np.sum(diffs*diffs,axis=1)
            nearest=int(np.argmin(d2))
            error=math.sqrt(float(d2[nearest]))
            tangent=(path[min(len(path)-1,nearest+3)]-
                     path[max(0,nearest-2)])
            if np.linalg.norm(tangent)<1e-7:
                continue
            heading_error=abs(wrap(math.atan2(float(tangent[1]),float(tangent[0]))-heading))
            if error>max_error or heading_error>max_heading:
                continue
            # Same speed: prefer clean path tracking, minimal steering effort.
            # Progress cost is mild because speed is already prioritized.
            score=(5.0*error+1.3*heading_error+
                   .8*abs(steer-steer_ref)+.4*abs(steer-prev_steer)-
                   .08*float(cumulative[nearest]))
            if score<candidate_score:
                candidate_score=score;candidate=(float(speed),float(steer))
        if candidate is not None:
            return candidate
    return None
