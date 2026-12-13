"""Path-continuity helpers without ROS dependencies.

A LOCAL planning delay is *not* proof of an obstacle. Keep candidate route
selection separate from the safety check: each candidate must pass a current
LiDAR-grid bicycle rollout before the controller may publish motion.
"""
import math
import numpy as np


def route_priority(strategy, selector_active, local_valid, recovering=False,
                   cached_valid=False, must_rejoin=False):
    """Which path sources may be considered, in preference order.

    GLOBAL never switches to a LOCAL route in ordinary driving. During an
    explicit recovery it can temporarily follow a newly proven LOCAL detour.
    """
    if strategy not in ('global', 'race'):
        raise ValueError('strategy must be global or race')
    local_allowed = strategy == 'race' or bool(recovering)
    seeking_detour = local_allowed and (selector_active == 'LOCAL' or must_rejoin)
    if not seeking_detour:
        return ('GLOBAL',)
    priority = []
    if local_valid:
        priority.append('LOCAL')
    if cached_valid:
        priority.append('LOCAL_GRACE')
    if not must_rejoin:
        priority.append('GLOBAL')
    return tuple(priority)


def needs_local_rejoin(pose, segment, distance_limit=.30, heading_limit=.65):
    """Require a checked connector when the car has left the racing line."""
    if len(segment) < 2:
        return True
    offset = np.linalg.norm(np.asarray(pose[:2]) - segment[0])
    tangent = segment[min(4, len(segment)-1)] - segment[0]
    error = (math.atan2(tangent[1], tangent[0]) - pose[2] + math.pi) % (2*math.pi) - math.pi
    return bool(offset > distance_limit or abs(error) > heading_limit)


def reanchor_recent_route(path, car_xy, max_distance=.43):
    """Trim a briefly cached path to the car, rejecting disconnected paths.

    This is NOT a safety certificate. A subsequent fresh-grid forward rollout
    is mandatory, as cached paths may contain newly appearing obstacles.
    """
    route = np.asarray(path, dtype=float)
    xy = np.asarray(car_xy, dtype=float)
    if (route.ndim != 2 or route.shape[1] != 2 or len(route) < 2 or
            xy.shape != (2,) or not np.all(np.isfinite(route)) or
            not np.all(np.isfinite(xy)) or max_distance <= 0):
        return None
    distances = np.linalg.norm(route - xy, axis=1)
    index = int(np.argmin(distances))
    if distances[index] > max_distance or index >= len(route)-1:
        return None
    # Never modify the stored original. The controller's new pose is the
    # beginning, so a stale timestamp alone never authorizes a blind move.
    result = np.vstack((xy, route[index+1:]))
    if len(result) < 2 or np.linalg.norm(result[-1]-xy) < .10:
        return None
    return result


def select_validated_route(candidates, validate):
    """Return the first currently validated candidate; do not fake safety.

    candidates: (label, path, speed_cap). validate(path, cap) returns either
    None (infeasible) or the checked (speed, steering) command.
    """
    for label, path, cap in candidates:
        route = np.asarray(path, dtype=float)
        if (route.ndim != 2 or route.shape[1] != 2 or len(route) < 2 or
                not np.all(np.isfinite(route)) or not np.isfinite(cap) or cap < .09):
            continue
        command = validate(route, float(cap))
        if command is not None:
            return label, route, float(cap), command
    return None


def recent_transform_ok(age, max_age=.15):
    """Permit a single short TF lookup gap, never prolonged localization loss."""
    return (math.isfinite(float(age)) and math.isfinite(float(max_age)) and
            0 <= float(age) <= float(max_age) and max_age > 0)


def display_local_path(strategy, recovering=False):
    """Ordinary GLOBAL driving should not look like LOCAL route following."""
    if strategy not in ('global','race'):
        return False
    return strategy == 'race' or bool(recovering)
