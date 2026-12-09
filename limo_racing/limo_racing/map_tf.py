"""Small SE(2) helper to place Gazebo odometry into the AMCL map frame."""
import math
import numpy as np
from .common import yaw_from_quat,wrap


def odom_pose_to_map(odom_pose, transform):
    t=transform.transform.translation
    theta=yaw_from_quat(transform.transform.rotation)
    c,s=math.cos(theta),math.sin(theta)
    x,y,yaw=odom_pose
    return np.array([t.x+c*x-s*y,t.y+s*x+c*y,wrap(yaw+theta)],dtype=float)


def project_returns(scan, transform, scan_range):
    ranges = np.asarray(scan.ranges, dtype=float)
    angles = scan.angle_min + np.arange(ranges.size) * scan.angle_increment
    mask = (np.isfinite(ranges) & np.isfinite(angles)
            & (ranges >= max(.21, float(scan.range_min)))
            & (ranges <= min(float(scan.range_max), scan_range)))
    x = ranges[mask] * np.cos(angles[mask])
    y = ranges[mask] * np.sin(angles[mask])
    t, q = transform.translation, transform.rotation
    return np.column_stack((
        t.x + (1 - 2*(q.y*q.y + q.z*q.z))*x + 2*(q.x*q.y - q.z*q.w)*y,
        t.y + 2*(q.x*q.y + q.z*q.w)*x + (1 - 2*(q.x*q.x + q.z*q.z))*y,
    ))

