"""Prepare map-bound routes for the LIMO Pro, without reusing another map's CSV."""

import csv
import hashlib
import io
import math
import os
from pathlib import Path
import tempfile

import numpy as np
from PIL import Image
from scipy import ndimage
import yaml

from race_dynamics import (
    FOOTPRINT_MARGIN, FRONT, HALF_WIDTH, LATERAL_ACCELERATION, MAX_CURVATURE, MAX_SPEED,
    MIN_FORWARD_SPEED, REAR,
    LapSpeedProfile, curvature, resample_loop,
)


class RaceMap:
    def __init__(self, yaml_path):
        self.yaml_path = yaml_path
        self.metadata = yaml.safe_load(yaml_path.read_text())
        if not isinstance(self.metadata, dict) or self.metadata.get('mode', 'trinary') != 'trinary':
            raise ValueError('ROS map_saver의 trinary YAML과 PGM 또는 PNG를 사용하세요.')
        image_path = yaml_path.parent / self.metadata['image']
        self.resolution = float(self.metadata['resolution'])
        self.origin = np.asarray(self.metadata['origin'], dtype=float)
        if (not math.isfinite(self.resolution) or self.resolution <= 0 or
                self.origin.shape != (3,) or not np.isfinite(self.origin).all()):
            raise ValueError('지도 해상도 또는 원점이 올바르지 않습니다.')
        # The original AMCL scan comparison and local map assume an axis-aligned image.
        if abs(math.remainder(self.origin[2], math.tau)) > 1e-6:
            raise ValueError('지도 원점의 회전을 0으로 변환한 뒤 사용하세요.')
        self.image_bytes = image_path.read_bytes()
        with Image.open(io.BytesIO(self.image_bytes)) as image:
            data = np.asarray(image.convert('L'))[::-1]
            opaque = np.asarray(image.convert('RGBA').getchannel('A'))[::-1] == 255
        if int(self.metadata.get('negate', 0)):
            occupancy = data / 255.0
        else:
            occupancy = (255 - data) / 255.0
        free_threshold = float(self.metadata.get('free_thresh', 0.25))
        occupied_threshold = float(self.metadata.get('occupied_thresh', 0.65))
        if not 0 < free_threshold < occupied_threshold < 1:
            raise ValueError('지도 점유·빈 공간 임계값이 올바르지 않습니다.')
        self.free = opaque & (occupancy < free_threshold) & (data != 205)
        self.occupied = opaque & (occupancy > occupied_threshold)
        padded = np.pad(self.free, 1)
        self.clearance = ndimage.distance_transform_edt(padded)[1:-1, 1:-1] * self.resolution

    def world(self, pixels):
        return (np.asarray(pixels) + 0.5) * self.resolution + self.origin[:2]

    def check_route(self, points):
        edge_length = np.linalg.norm(np.roll(points, -1, axis=0) - points, axis=1)
        # The generated track is closed by its last edge. Reject a large unobserved seam in supplied CSVs.
        positive = edge_length[edge_length > 1e-7]
        if not positive.size or positive.max() > max(0.50, 3 * np.median(positive)):
            raise ValueError('CSV에 큰 경로 간격이 있습니다. 닫힌 트랙의 촘촘한 경로가 필요합니다.')
        route = resample_loop(points, step=min(0.04, self.resolution))
        tangent = np.roll(route, -2, axis=0) - np.roll(route, 2, axis=0)
        yaw = np.arctan2(tangent[:, 1], tangent[:, 0])
        cosine, sine = np.cos(yaw), np.sin(yaw)
        m = FOOTPRINT_MARGIN
        probe_step = min(0.06, self.resolution)
        forward, lateral = np.meshgrid(
            np.linspace(-REAR - m, FRONT + m, math.ceil((FRONT + REAR + 2 * m) / probe_step) + 1),
            np.linspace(-HALF_WIDTH - m, HALF_WIDTH + m, math.ceil(2 * (HALF_WIDTH + m) / probe_step) + 1),
        )
        x = route[:, 0, None] + cosine[:, None] * forward.ravel() - sine[:, None] * lateral.ravel()
        y = route[:, 1, None] + sine[:, None] * forward.ravel() + cosine[:, None] * lateral.ravel()
        col = np.floor((x - self.origin[0]) / self.resolution).astype(int)
        row = np.floor((y - self.origin[1]) / self.resolution).astype(int)
        height, width = self.free.shape
        if ((col < 0) | (col >= width) | (row < 0) | (row >= height)).any() or not self.free[row, col].all():
            raise ValueError('경로에서 차체가 벽, 미관측 구역 또는 지도 밖과 겹칩니다.')
        # Smooth spatial curvature for calibration-sized checks; isolated pixel corners remain subject to the footprint check.
        profile_points = resample_loop(points)
        curvature_limit = min(1.2 * MAX_CURVATURE, LATERAL_ACCELERATION / MIN_FORWARD_SPEED ** 2)
        if np.abs(curvature(profile_points, span=3)).max() > curvature_limit:
            raise ValueError('경로 곡률이 실측 조향 범위를 넘습니다.')
        area = float(np.sum(route[:, 0] * np.roll(route[:, 1], -1) - route[:, 1] * np.roll(route[:, 0], -1))) * 0.5
        if abs(area) < 0.15:
            raise ValueError('한 바퀴 도는 충분한 크기의 경로가 필요합니다.')
        ordered = route if area > 0 else route[::-1]
        stored = np.round(resample_loop(ordered), 6)
        if any(LapSpeedProfile(stored, MAX_SPEED, direction).speeds.min() < MIN_FORWARD_SPEED
               for direction in (1, -1)):
            raise ValueError('일부 코너에서 최소 전진 속도를 유지할 수 없습니다.')
        return ordered

    def generate_route(self):
        from contourpy import contour_generator

        # Offset enclosed islands rather than guessing a loop in an open corridor.
        enclosed = ndimage.binary_fill_holes(self.free) & ~self.free
        components, count = ndimage.label(enclosed)
        areas = np.bincount(components.ravel(), minlength=count + 1)
        islands = [i for i in np.argsort(areas[1:])[::-1] + 1
                   if areas[i] * self.resolution ** 2 >= 0.12][:5]
        field = self.clearance - ndimage.distance_transform_edt(~self.free) * self.resolution
        gy, gx = np.gradient(ndimage.gaussian_filter(field, 1.2), self.resolution)
        for island in islands:
            levels = contour_generator(z=ndimage.distance_transform_edt(components != island) * self.resolution)
            candidates = []
            for offset in np.arange(0.22, 1.58, max(0.05, self.resolution)):
                for curve in levels.lines(float(offset)):
                    if len(curve) < 12 or not np.allclose(curve[0], curve[-1]):
                        continue
                    world = resample_loop(self.world(curve))
                    smooth = ndimage.gaussian_filter1d(world, sigma=3.0, axis=0, mode='wrap')
                    for iteration in range(76):
                        if iteration % 25 == 0:
                            try:
                                checked = self.check_route(smooth)
                            except ValueError:
                                pass
                            else:
                                model = LapSpeedProfile(checked, MAX_SPEED)
                                candidates.append((model.lap_seconds(), checked))
                                break
                        # Move only the tight sections away from the walls and smooth the approach.
                        coords = ((smooth - self.origin[:2]) / self.resolution - 0.5).T[::-1]
                        clearance = ndimage.map_coordinates(field, coords, order=1, mode='nearest')
                        gradient = np.column_stack((
                            ndimage.map_coordinates(gx, coords, order=1, mode='nearest'),
                            ndimage.map_coordinates(gy, coords, order=1, mode='nearest'),
                        ))
                        magnitude = np.maximum(np.linalg.norm(gradient, axis=1), 0.15)
                        correction = 0.3 * np.clip(0.31 - clearance, 0.0, 0.10) / magnitude
                        smooth = ndimage.gaussian_filter1d(
                            smooth + correction[:, None] * gradient, sigma=0.55, axis=0, mode='wrap'
                        )
            if candidates:
                return min(candidates, key=lambda candidate: candidate[0])[1]
        raise ValueError('차폭과 조향 범위에 맞는 닫힌 경로를 찾지 못했습니다. 지도나 같은 지도의 CSV를 확인하세요.')

    def normalized_map(self, directory):
        with io.BytesIO() as image_file:
            pixels = np.where(self.free, 254, np.where(self.occupied, 0, 128)).astype(np.uint8)
            Image.fromarray(pixels[::-1]).save(image_file, format='PPM')
            atomic_write(directory / 'race_map.pgm', image_file.getvalue())
        params = dict(self.metadata, image='race_map.pgm', negate=0, mode='trinary',
                      free_thresh=0.20, occupied_thresh=0.65)
        yaml_path = directory / 'race_map.yaml'
        atomic_write(yaml_path, yaml.safe_dump(params).encode())
        return yaml_path


def atomic_write(path, data):
    with tempfile.NamedTemporaryFile(dir=path.parent, delete=False) as stream:
        temporary = Path(stream.name)
        try:
            stream.write(data)
            stream.flush()
            temporary.replace(path)
        finally:
            temporary.unlink(missing_ok=True)


def read_route(data):
    points = []
    for row in csv.reader(io.StringIO(data.decode('utf-8-sig'))):
        if not row or not row[0].strip() or row[0].lstrip().startswith('#'):
            continue
        if row[0].strip().lower() in ('x', 'x_m'):
            continue
        if len(row) < 2:
            raise ValueError('CSV에는 각 점의 x와 y 좌표가 필요합니다.')
        points.append((float(row[0]), float(row[1])))
    if len(points) < 3 or not np.isfinite(points).all():
        raise ValueError('CSV에 유효한 경로 좌표가 부족합니다.')
    return np.asarray(points)


def prepare(map_yaml, explicit_route=None, cache_root=None):
    grid = RaceMap(map_yaml)
    paired = map_yaml.with_name(map_yaml.stem + '_global_path.csv')
    if map_yaml.stem == 'q2_map' and not paired.is_file():
        paired = map_yaml.with_name('global_path.csv')
    route_path = explicit_route if explicit_route is not None else paired if paired.is_file() else None
    raw_route = route_path.read_bytes() if route_path is not None else b''
    checksum = hashlib.sha256(b'limov4-route-v4')
    for piece in (grid.image_bytes, map_yaml.read_bytes(), raw_route):
        checksum.update(len(piece).to_bytes(8, 'big'))
        checksum.update(piece)
    base = cache_root or Path(os.environ.get('XDG_CACHE_HOME') or Path.home() / '.cache') / 'limov4'
    directory = base / checksum.hexdigest()
    directory.mkdir(parents=True, exist_ok=True)
    generated = directory / 'global_path.csv'

    if generated.is_file():
        grid.check_route(read_route(generated.read_bytes()))
    else:
        if route_path is None:
            points = grid.generate_route()
        else:
            points = grid.check_route(read_route(raw_route))
        output = io.StringIO()
        np.savetxt(output, resample_loop(points), delimiter=',', fmt='%.6f')
        atomic_write(generated, output.getvalue().encode())
    return grid.normalized_map(directory), generated
