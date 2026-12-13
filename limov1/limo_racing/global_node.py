"""Build a closed racing line from the localized occupancy map."""
import math
import time
from concurrent.futures import ThreadPoolExecutor

import numpy as np
import rclpy
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from std_msgs.msg import Float32MultiArray
from tf2_ros import Buffer, TransformException, TransformListener

from .common import latched_qos, path_to_ros, yaw_from_quat
from .map_geometry import DEFAULT_MAP, plan_raster
from .map_input import RaceMap
from .map_tf import odom_pose_to_map
from .planner_core import _speed_profile
from .world_parser import world_to_grid


class LiveGlobal(Node):
    def __init__(self):
        super().__init__('live_global')
        self.declare_parameter('map_file', DEFAULT_MAP)
        self.declare_parameter('max_speed', 1.0)
        self.declare_parameter('wheelbase', .24)
        self.declare_parameter('max_steer', .42)
        self.declare_parameter('wall_min_clearance', .34)
        self.declare_parameter('wall_target_clearance', .43)
        self.declare_parameter('auto_orient', True)
        self.declare_parameter('prefer_time', True)
        self.declare_parameter('lite', False)
        self.odom = None
        self.odom_seen = 0.
        self.raster = None
        self.known_free = None
        self.sent = False
        self.plan = None
        self.future = None
        self.planning_failed = False
        self.worker = ThreadPoolExecutor(max_workers=1, thread_name_prefix='global_plan')
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_subscription(Odometry, '/odom', self.on_odom, qos_profile_sensor_data)
        self.pub = self.create_publisher(Path, '/live/global_path', latched_qos())
        self.spub = self.create_publisher(Float32MultiArray, '/live/global_speed', latched_qos())
        self.map_input = RaceMap(self, self.on_map)
        self.create_timer(.25, self.tick)

    def on_map(self, raster, known_free):
        self.raster = raster
        self.known_free = known_free

    def on_odom(self, msg):
        pose = msg.pose.pose
        self.odom = (pose.position.x, pose.position.y, yaw_from_quat(pose.orientation))
        self.odom_seen = time.monotonic()

    def localized_pose(self):
        if self.odom is None or time.monotonic() - self.odom_seen > .5:
            return None
        try:
            transform = self.tf_buffer.lookup_transform('map', 'odom', Time())
        except TransformException:
            self.get_logger().warning('Waiting for map->odom: set RViz 2D Pose Estimate.',
                                      throttle_duration_sec=5.)
            return None
        pose = odom_pose_to_map(self.odom, transform)
        if np.all(np.isfinite(pose)):
            row, col = world_to_grid(float(pose[0]), float(pose[1]), self.raster)
            if (0 <= row < self.raster.height and 0 <= col < self.raster.width
                    and self.known_free[row, col]):
                return pose
        self.get_logger().warning('Localized vehicle pose is outside known free space.',
                                  throttle_duration_sec=5.)
        return None

    def tick(self):
        if self.sent or self.raster is None or self.planning_failed:
            return
        if self.future is not None and self.future.done():
            try:
                self.plan = self.future.result()
            except (RuntimeError, ValueError) as exc:
                self.get_logger().error(f'Global planning failed: {exc}')
                self.planning_failed = True
                return
            self.future = None
        pose = self.localized_pose()
        if pose is None:
            return
        max_speed = float(self.get_parameter('max_speed').value)
        if self.plan is None:
            if self.future is None:
                self.get_logger().info('Located on the map. Preparing a validated full lap.')
                self.future = self.worker.submit(
                    plan_raster, self.raster, self.known_free, max_speed=max_speed,
                    wall_min_clearance=float(self.get_parameter('wall_min_clearance').value),
                    wall_target_clearance=float(self.get_parameter('wall_target_clearance').value),
                    prefer_time=bool(self.get_parameter('prefer_time').value),
                    lite=bool(self.get_parameter('lite').value),
                    start_hint=pose[:2].copy(),
                    wheelbase=float(self.get_parameter('wheelbase').value),
                    max_steer=float(self.get_parameter('max_steer').value))
            return
        points, speeds, lap, notes, _, _ = self.plan
        distances = np.linalg.norm(points - pose[:2], axis=1)
        idx = int(np.argmin(distances))
        if distances[idx] > 1.25:
            self.get_logger().warning('Localized pose is farther than 1.25 m from the loop.',
                                      throttle_duration_sec=5.)
            return
        tangent = points[(idx+3) % len(points)] - points[(idx-3) % len(points)]
        heading = np.array([math.cos(pose[2]), math.sin(pose[2])])
        if np.dot(heading, tangent) < 0 and self.get_parameter('auto_orient').value:
            points = points[::-1].copy()
            speeds, _, lap = _speed_profile(points, max_speed, 3., 1.3, 1.6, 1.55)
        self.spub.publish(Float32MultiArray(data=speeds.tolist()))
        self.pub.publish(path_to_ros(points, 'map', self.get_clock().now().to_msg()))
        self.sent = True
        self.get_logger().info(f'GLOBAL READY: {len(points)} points, estimated lap {lap:.2f} s.')
        for note in notes:
            self.get_logger().info(note)

    def destroy_node(self):
        self.worker.shutdown(wait=False, cancel_futures=True)
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = LiveGlobal()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
