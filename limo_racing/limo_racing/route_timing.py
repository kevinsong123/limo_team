"""Estimate travel time over an open detour and its return to the racing line."""
import numpy as np

from .planner_core import path_curvature, resample_open


def estimated_route_time(points, speed_limit, entry_speed, accel=1.3, brake=1.6):
    points = resample_open(points, .18)
    if len(points) < 3:
        return float('inf')
    curvature = np.abs(path_curvature(points))
    curvature[0], curvature[-1] = curvature[1], curvature[-2]
    curvature = np.maximum(curvature, 1e-4)
    speeds = np.minimum(speed_limit, np.minimum(np.sqrt(3. / curvature), 1.55 / curvature))
    ds = np.linalg.norm(np.diff(points, axis=0), axis=1)
    speeds[0] = min(speeds[0], max(0., entry_speed))
    for i, distance in enumerate(ds):
        speeds[i+1] = min(speeds[i+1], np.sqrt(speeds[i]**2 + 2*accel*distance))
    for i in range(len(ds)-1, -1, -1):
        speeds[i] = min(speeds[i], np.sqrt(speeds[i+1]**2 + 2*brake*ds[i]))
    return float(np.sum(2*ds / np.maximum(speeds[:-1] + speeds[1:], .01)))
