"""Independent LiDAR safety-grid publisher at 10 Hz.

Unlike previous local_node.tick(), this process does not run A*/Hybrid A*.
It keeps the controller's costmap fresh while route planning is expensive.
It must not publish an apparently fresh grid if scan, pose or TF is stale.
"""
import math
import time
from collections import deque
from array import array

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener, TransformException
from geometry_msgs.msg import PointStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from sensor_msgs.msg import LaserScan
from limo_racing.world_parser import world_to_grid
from .common import yaw_from_quat
from .map_geometry import DEFAULT_MAP
from .map_input import RaceMap, static_corridor
from .scan_projection import ScanProjection
from .map_tf import odom_pose_to_map


class LiveSafety(Node):
    def __init__(self):
        super().__init__('live_safety')
        self.declare_parameter('map_file', DEFAULT_MAP)
        self.declare_parameter('wall_margin', .19)
        self.declare_parameter('obstacle_radius', .25)
        self.declare_parameter('scan_range', 4.)
        self.declare_parameter('persist_sec', .9)
        self.declare_parameter('recovery_block_radius', .27)
        self.declare_parameter('recovery_block_ttl', 30.)
        self.declare_parameter('max_scan_age', .35)
        self.declare_parameter('max_pose_age', .50)
        self.declare_parameter('safety_rate', 10.)
        self.declare_parameter('disable_wall_filter', False)
        self.pose = None
        self.pose_seen = 0.
        self.observations = deque(maxlen=20)
        self.recovery_blocks = deque(maxlen=25)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.projector = ScanProjection(self.tf_buffer)
        self.raster = None
        self.static_ok = None
        self.wall_distance = None
        self.map_input = RaceMap(self, self.on_map)
        self.create_subscription(Odometry, '/odom', self.on_odom, qos_profile_sensor_data)
        self.create_subscription(LaserScan, '/scan', self.projector.on_scan, qos_profile_sensor_data)
        self.create_subscription(PointStamped, '/live/recovery_block', self.on_recovery_block, 10)
        self.grid_pub = self.create_publisher(OccupancyGrid, '/live/safety_grid', 1)
        self.static_grid_pub = self.create_publisher(OccupancyGrid, '/live/static_grid', 1)
        self.create_timer(1./max(2., float(self.get_parameter('safety_rate').value)), self.tick)

    def on_odom(self, msg):
        p = msg.pose.pose
        odom = (p.position.x, p.position.y, yaw_from_quat(p.orientation))
        try:
            transform = self.tf_buffer.lookup_transform('map', 'odom', Time())
            self.pose = odom_pose_to_map(odom, transform)
            self.pose_seen = time.monotonic()
        except TransformException:
            self.pose = None

    def on_map(self, raster, known_free):
        self.static_ok, self.wall_distance = static_corridor(
            raster, known_free, float(self.get_parameter('wall_margin').value))
        self.raster = raster
        self.get_logger().info(f'Independent safety grid ready ({raster.width}x{raster.height})')

    def on_recovery_block(self, msg):
        if msg.header.frame_id != 'map':
            return
        x, y = float(msg.point.x), float(msg.point.y)
        if math.isfinite(x) and math.isfinite(y):
            self.recovery_blocks.append((time.monotonic(), x, y))

    def _publish_grid(self, walk, publisher):
        r = self.raster
        x, y = self.pose[:2]
        size = 5.
        top, left = world_to_grid(x-size, y+size, r)
        bottom, right = world_to_grid(x+size, y-size, r)
        r0, r1 = max(0, min(top, bottom)), min(r.height, max(top, bottom)+1)
        c0, c1 = max(0, min(left, right)), min(r.width, max(left, right)+1)
        if r0 >= r1 or c0 >= c1:
            return
        grid = OccupancyGrid()
        grid.header.frame_id = 'map'
        grid.header.stamp = self.get_clock().now().to_msg()
        grid.info.resolution = float(r.resolution)
        grid.info.width = int(c1-c0)
        grid.info.height = int(r1-r0)
        grid.info.origin.position.x = float(r.origin_x+c0*r.resolution)
        grid.info.origin.position.y = float(r.origin_y+(r.height-r1)*r.resolution)
        grid.info.origin.orientation.w = 1.
        packed = np.where(walk[r0:r1, c0:c1][::-1], np.int8(0), np.int8(100))
        grid.data = array('b', packed.tobytes())
        publisher.publish(grid)

    def tick(self):
        now = time.monotonic()
        max_scan_age = float(self.get_parameter('max_scan_age').value)
        if self.raster is not None:
            self.observations.extend(self.projector.observations(
                now, self.raster, self.wall_distance, float(self.get_parameter('scan_range').value),
                not self.get_parameter('disable_wall_filter').value, max_scan_age))
        if (self.raster is None or self.pose is None or
                now-self.pose_seen > float(self.get_parameter('max_pose_age').value) or
                now-self.projector.last_seen > max_scan_age):
            self.get_logger().warning('SAFETY GRID HOLD: scan / odom / TF missing or stale',
                                      throttle_duration_sec=3.)
            return
        walk = self.static_ok.astype(np.uint8).copy()
        ttl = float(self.get_parameter('persist_sec').value)
        observations = [xy for stamp, xy in self.observations if now-stamp < ttl and len(xy)]
        if observations:
            pts = np.vstack(observations)
            pts = pts[np.sum((pts-self.pose[:2])**2, axis=1) < 25.][::3]
            radius = max(1, int(math.ceil(float(self.get_parameter('obstacle_radius').value)/self.raster.resolution)))
            for x, y in pts:
                row, col = world_to_grid(float(x), float(y), self.raster)
                if 0 <= row < walk.shape[0] and 0 <= col < walk.shape[1]:
                    cv2.circle(walk, (col, row), radius, 0, -1)
        block_ttl = float(self.get_parameter('recovery_block_ttl').value)
        block_radius = max(1, int(math.ceil(float(self.get_parameter('recovery_block_radius').value)/self.raster.resolution)))
        for stamp, x, y in self.recovery_blocks:
            if now-stamp >= block_ttl:
                continue
            row, col = world_to_grid(x, y, self.raster)
            if 0 <= row < walk.shape[0] and 0 <= col < walk.shape[1]:
                cv2.circle(walk, (col, row), block_radius, 0, -1)
        walk = walk.astype(bool)
        self._publish_grid(walk, self.grid_pub)
        self._publish_grid(self.static_ok, self.static_grid_pub)


def main(args=None):
    rclpy.init(args=args)
    node = LiveSafety()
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
