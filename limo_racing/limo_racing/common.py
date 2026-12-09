"""Shared ROS-agnostic trajectory and bicycle helpers."""
import math
import numpy as np


def yaw_from_quat(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y*q.y + q.z*q.z))


def wrap(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def nearest_forward_index(path, xy, last=None, window=95):
    n = len(path)
    if not n:
        raise ValueError('empty path')
    if last is None:
        return int(np.argmin(np.sum((path - xy)**2, axis=1)))
    ix = np.arange(last - 8, last + window, dtype=np.int64) % n
    local = np.sum((path[ix] - xy)**2, axis=1)
    k = int(ix[np.argmin(local)])
    if local.min() > 2.0**2:
        k = int(np.argmin(np.sum((path - xy)**2, axis=1)))
    return k


def segment_points(path, start, distance=4.0):
    """Returns a forward, wrap-around segment without duplicating its start."""
    n = len(path)
    chosen = [path[start % n]]
    run = 0.0
    for j in range(1, min(n, 240)):
        p = path[(start+j) % n]
        run += float(np.linalg.norm(p - chosen[-1]))
        chosen.append(p)
        if run >= distance:
            break
    return np.asarray(chosen, dtype=float)


def path_to_ros(path, frame, now):
    from nav_msgs.msg import Path
    from geometry_msgs.msg import PoseStamped
    msg = Path()
    msg.header.frame_id = frame
    msg.header.stamp = now
    for i, p in enumerate(path):
        t = path[min(i+1, len(path)-1)] - path[max(0, i-1)]
        yaw = math.atan2(t[1], t[0]) if np.linalg.norm(t) > 1e-8 else 0.0
        pose = PoseStamped()
        pose.header = msg.header
        pose.pose.position.x = float(p[0])
        pose.pose.position.y = float(p[1])
        pose.pose.orientation.z = math.sin(0.5*yaw)
        pose.pose.orientation.w = math.cos(0.5*yaw)
        msg.poses.append(pose)
    return msg


def path_from_ros(msg):
    return np.asarray([(p.pose.position.x,p.pose.position.y) for p in msg.poses],dtype=float).reshape(-1,2)


def latched_qos():
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
    return QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,
                      durability=DurabilityPolicy.TRANSIENT_LOCAL)


def bicycle_step(x, y, yaw, v, steer, dt, wheelbase=0.24):
    yaw_rate = v * math.tan(steer) / wheelbase
    if abs(yaw_rate) < 1e-6:
        return x + v*dt*math.cos(yaw), y+v*dt*math.sin(yaw), wrap(yaw+yaw_rate*dt)
    next_yaw = yaw+yaw_rate*dt
    return (x + v/yaw_rate * (math.sin(next_yaw)-math.sin(yaw)),
            y - v/yaw_rate * (math.cos(next_yaw)-math.cos(yaw)), wrap(next_yaw))
