"""Use recent raw LiDAR independently of the local planner before sending motion."""

import math
import time

import numpy as np
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import TransformException

from race_dynamics import LATERAL_ACCELERATION, MAX_CURVATURE, scan_speed_limit


class LidarBrake:
    SCAN_TIMEOUT = 0.35

    def __init__(self, node):
        self.node = node
        self.points = np.empty((0, 2))
        self.received = None
        node.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)

    def on_scan(self, scan):
        self.received = None
        stamp = scan.header.stamp.sec * 10**9 + scan.header.stamp.nanosec
        age = (self.node.get_clock().now().nanoseconds - stamp) / 1e9
        if not scan.header.frame_id or stamp <= 0 or not -0.05 <= age <= self.SCAN_TIMEOUT:
            return
        if (not all(map(math.isfinite, (scan.angle_min, scan.angle_increment, scan.range_min, scan.range_max)))
                or scan.angle_increment == 0 or not 0 <= scan.range_min < scan.range_max):
            return
        try:
            transform = self.node.tf_buffer.lookup_transform('base_link', scan.header.frame_id, Time()).transform
        except TransformException:
            return
        q = transform.rotation
        offset_yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        if not all(map(math.isfinite, (offset_yaw, transform.translation.x, transform.translation.y))):
            return
        distances = np.asarray(scan.ranges, dtype=float)
        angles = scan.angle_min + np.arange(len(distances)) * scan.angle_increment + offset_yaw
        frontal_angle = np.arctan2(np.sin(angles), np.cos(angles))
        hits = np.isfinite(distances) & (distances >= scan.range_min) & (distances <= scan.range_max)
        valid = hits | np.isposinf(distances)
        for lower, upper in ((-0.65, -0.20), (-0.20, 0.20), (0.20, 0.65)):
            if np.count_nonzero(valid & (frontal_angle >= lower) & (frontal_angle < upper)) < 3:
                return
        self.points = np.column_stack((
            transform.translation.x + distances[hits] * np.cos(angles[hits]),
            transform.translation.y + distances[hits] * np.sin(angles[hits]),
        ))
        self.received = time.monotonic() - max(0.0, age)

    def limit(self, speed, yaw_rate, steering_gain):
        if not all(map(math.isfinite, (speed, yaw_rate))) or speed <= 0.0:
            return 0.0, 0.0
        if self.received is None or time.monotonic() - self.received > self.SCAN_TIMEOUT:
            self.node.get_logger().warning('최신 전방 LiDAR/TF가 없어 정지합니다.', throttle_duration_sec=1.0)
            return 0.0, 0.0
        turn = float(np.clip(yaw_rate / speed, -MAX_CURVATURE, MAX_CURVATURE))
        target = min(speed, math.sqrt(LATERAL_ACCELERATION / max(abs(turn), 1e-6)))
        measured_speed = self.node.odom_speed
        measured_yaw = self.node.odom_omega
        if not all(map(math.isfinite, (measured_speed, measured_yaw))):
            return 0.0, 0.0
        measured_turn = measured_yaw / max(0.08, measured_speed)
        bounded = scan_speed_limit(self.points, target, turn, max(0.0, measured_speed), measured_turn)
        output_turn = float(np.clip(turn * steering_gain, -MAX_CURVATURE, MAX_CURVATURE))
        if bounded > 0.0 and abs(output_turn - turn) > 0.1:
            bounded = min(bounded, scan_speed_limit(
                self.points, bounded, output_turn, max(0.0, measured_speed), measured_turn
            ))
        if bounded == 0.0:
            self.node.get_logger().warning('LiDAR 제동 구역에 장애물이 있어 정지합니다.', throttle_duration_sec=1.0)
        return bounded, turn * bounded
