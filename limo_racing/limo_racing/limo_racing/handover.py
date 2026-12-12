"""ROS-independent handover policy for a completed LOCAL planning frame."""
import numpy as np


def reanchor_route(route, pose_xy, max_error=.23):
    """Trim plan at a newer pose, only if that pose is still on the route.

    Caller MUST collision-check the complete output on a fresh safety grid.
    """
    route=np.asarray(route,dtype=float)
    xy=np.asarray(pose_xy,dtype=float)
    if (route.ndim!=2 or route.shape[1]!=2 or len(route)<2 or
            xy.shape!=(2,) or not np.all(np.isfinite(route)) or
            not np.all(np.isfinite(xy)) or max_error<=0):
        return None
    nearest=int(np.argmin(np.sum((route-xy)**2,axis=1)))
    if nearest>=len(route)-1 or np.linalg.norm(route[nearest]-xy)>max_error:
        return None
    return np.vstack((xy,route[nearest:]))


def local_plan_cap(vmax, local_age, grace_after=.65, grace_speed=.35):
    """Race speed on fresh plans; cautious crawl during bounded plan delay."""
    if local_age>grace_after:
        return min(float(vmax),float(grace_speed))
    return float(vmax)
