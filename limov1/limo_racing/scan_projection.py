"""Transform scans into the map at their acquisition time."""
from collections import deque
import time

import numpy as np
from rclpy.time import Time
from tf2_ros import TransformException

from .map_tf import project_returns


class ScanProjection:
    def __init__(self, tf_buffer):
        self.tf_buffer = tf_buffer
        self.pending = deque(maxlen=6)
        self.last_seen = 0.

    def on_scan(self, scan):
        self.pending.append((time.monotonic(), scan))

    def observations(self, now, raster, wall_distance, scan_range, wall_filter, max_age):
        """Process scans after TF is available. Missing TF never renews freshness."""
        retry = deque(maxlen=self.pending.maxlen)
        output = []
        for received, scan in self.pending:
            if received <= self.last_seen or now-received > max_age:
                continue
            if not scan.header.frame_id or not (scan.header.stamp.sec or scan.header.stamp.nanosec):
                continue
            try:
                tf = self.tf_buffer.lookup_transform(
                    'map', scan.header.frame_id, Time.from_msg(scan.header.stamp))
            except TransformException:
                retry.append((received, scan))
                continue
            xy = project_returns(scan, tf.transform, scan_range)
            cols = np.floor((xy[:, 0]-raster.origin_x)/raster.resolution).astype(int)
            rows = raster.height-1-np.floor((xy[:, 1]-raster.origin_y)/raster.resolution).astype(int)
            inside = ((rows >= 0) & (rows < raster.height) & (cols >= 0) & (cols < raster.width))
            if wall_filter:
                accepted = np.flatnonzero(inside)
                accepted = accepted[wall_distance[rows[accepted], cols[accepted]] > .21]
                xy = xy[accepted]
            else:
                xy = xy[inside]
            output.append((received, xy[::2].copy()))
            self.last_seen = received
        self.pending = retry
        return output
