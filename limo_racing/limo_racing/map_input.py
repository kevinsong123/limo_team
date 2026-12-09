"""Load one consistent map per race session."""
import cv2
import numpy as np
from nav_msgs.msg import OccupancyGrid

from .common import latched_qos
from .map_geometry import identify_corridor, load_occupancy_grid, load_saved_map


class RaceMap:
    def __init__(self, node, on_ready):
        self.node = node
        self.on_ready = on_ready
        self.ready = False
        map_file = node.get_parameter('map_file').value
        if map_file:
            self._load(load_saved_map, map_file)
        else:
            self.subscription = node.create_subscription(
                OccupancyGrid, '/map', self._on_map, latched_qos())
            node.get_logger().info('Waiting for the localized occupancy map on /map.')

    def _on_map(self, msg):
        if not self.ready:
            self._load(load_occupancy_grid, msg)

    def _load(self, loader, source):
        try:
            self.on_ready(*loader(source))
        except (OSError, RuntimeError, ValueError, cv2.error) as exc:
            self.node.get_logger().error(f'Race map unavailable: {exc}', throttle_duration_sec=5.)
            return
        self.ready = True


def static_corridor(raster, known_free, wall_margin):
    corridor, _ = identify_corridor(raster)
    wall_distance = cv2.distanceTransform(known_free.astype(np.uint8), cv2.DIST_L2, 5) * raster.resolution
    track_distance = cv2.distanceTransform(corridor.astype(np.uint8), cv2.DIST_L2, 5) * raster.resolution
    return corridor & (wall_distance >= wall_margin) & (track_distance >= .09), wall_distance
