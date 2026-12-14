import math
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

import numpy as np
from PIL import Image
import yaml

from race_dynamics import ACCELERATION, BRAKING, LapSpeedProfile, forward_speed, scan_speed_limit, stopping_distance
from race_map import RaceMap, prepare, read_route


class RaceDynamicsTests(unittest.TestCase):
    def test_forward_command_has_minimum_without_overriding_lower_safety_limit(self):
        self.assertEqual(forward_speed(0.0, 1.0, 0.05), 0.5)
        self.assertEqual(forward_speed(1.0, 0.8, 0.05), 0.8)
        self.assertEqual(forward_speed(0.8, 0.5, 0.05), 0.5)
        self.assertEqual(forward_speed(0.5, 0.49, 0.05), 0.0)
        self.assertEqual(forward_speed(0.5, math.nan, 0.05), 0.0)

    def test_speed_profile_accelerates_on_straights_and_brakes_at_lap_seam(self):
        angle = np.linspace(0, math.tau, 96, endpoint=False)
        points = np.column_stack((3.0 * np.cos(angle), np.sin(angle)))
        for direction in (1, -1):
            with self.subTest(direction=direction):
                profile = LapSpeedProfile(points, 0.9, direction)
                self.assertGreater(profile.speeds.max() - profile.speeds.min(), 0.1)
                change = np.roll(profile.speeds, -1) ** 2 - profile.speeds ** 2
                self.assertTrue(np.all(change <= 2 * ACCELERATION * profile.lengths + 1e-9))
                self.assertTrue(np.all(-change <= 2 * BRAKING * profile.lengths + 1e-9))
                self.assertEqual(profile.limit_at(12.0, 12.0, 0.4), 0.0)

    def test_braking_and_clear_detour(self):
        obstacle = np.array([[0.70, 0.0]])
        safe_speed = scan_speed_limit(obstacle, 0.9, 0.0)
        self.assertGreater(safe_speed, 0.0)
        self.assertLessEqual(stopping_distance(safe_speed), 0.70 - 0.20)
        self.assertEqual(scan_speed_limit(obstacle, 0.9, 0.0, 0.9), 0.0)
        self.assertEqual(scan_speed_limit(obstacle, 0.9, 2.0, 0.9, 0.0), 0.0)
        self.assertGreater(scan_speed_limit(obstacle, 0.9, 2.0), safe_speed)
        self.assertEqual(scan_speed_limit(np.empty((0, 2)), 0.9, 0.0), 0.9)


class RaceMapTests(unittest.TestCase):
    def test_generated_route_cache_includes_map_content_and_rejects_blocked_track(self):
        with TemporaryDirectory() as directory:
            folder = Path(directory)
            image = folder / 'track.pgm'
            grid = np.full((100, 100), 205, dtype=np.uint8)
            y, x = np.indices(grid.shape)
            radius = np.hypot(y - 50, x - 50)
            grid[radius <= 42] = 254
            grid[radius <= 23] = 0
            Image.fromarray(grid).save(image)
            metadata = folder / 'track.yaml'
            metadata.write_text(yaml.safe_dump(dict(image=image.name, resolution=0.05, origin=[0, 0, 0])))
            cache = folder / 'cache'
            _, generated = prepare(metadata, cache_root=cache)
            self.assertEqual(generated, prepare(metadata, cache_root=cache)[1])
            self.assertGreater(len(read_route(generated.read_bytes())), 30)
            self.assertFalse(RaceMap(metadata).free[0, 0])
            grid[48:53, 50:93] = 0
            Image.fromarray(grid).save(image)
            with self.assertRaisesRegex(ValueError, '닫힌 경로'):
                prepare(metadata, cache_root=cache)
            with self.assertRaisesRegex(ValueError, '겹칩니다'):
                prepare(metadata, explicit_route=generated, cache_root=cache)


if __name__ == '__main__':
    unittest.main()
