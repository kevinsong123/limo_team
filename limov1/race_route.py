"""Bind a reference CSV to the map used by the real launch."""

import csv
import math
from pathlib import Path


def paired_route(map_yaml):
    map_yaml = Path(map_yaml)
    candidates = [map_yaml.with_name(map_yaml.stem + '_global_path.csv')]
    if map_yaml.stem == 'q2_map':
        candidates.append(map_yaml.with_name('global_path.csv'))
    return next((path for path in candidates if path.is_file()), None)


def load_route_points(csv_path):
    points = []
    with open(csv_path, newline='') as source:
        for line, row in enumerate(csv.reader(source), 1):
            if not row or not any(cell.strip() for cell in row) or row[0].lstrip().startswith('#'):
                continue
            if not points and [cell.strip().lower() for cell in row[:2]] in (['x', 'y'], ['x_m', 'y_m']):
                continue
            try:
                point = float(row[0]), float(row[1])
            except (IndexError, ValueError) as exc:
                raise ValueError(f'{csv_path}:{line}: x, y 좌표를 읽을 수 없습니다.') from exc
            if not all(math.isfinite(value) for value in point):
                raise ValueError(f'{csv_path}:{line}: 유한한 x, y 좌표가 필요합니다.')
            if not points or math.hypot(point[0] - points[-1][0], point[1] - points[-1][1]) > 1e-6:
                points.append(point)
    if len(points) >= 2 and math.hypot(points[0][0] - points[-1][0], points[0][1] - points[-1][1]) <= 1e-6:
        points.pop()
    if len(points) < 3:
        raise ValueError(f'{csv_path}: 닫힌 경로에 필요한 좌표가 부족합니다.')
    return points


def validate_route_on_map(map_yaml, csv_path):
    import numpy as np
    from PIL import Image
    import yaml

    map_yaml = Path(map_yaml)
    with map_yaml.open() as source:
        metadata = yaml.safe_load(source)
    if not isinstance(metadata, dict):
        raise ValueError(f'{map_yaml}: 지도 YAML 형식을 확인하세요.')
    scale = float(metadata['resolution'])
    origin_x, origin_y, origin_yaw = map(float, metadata['origin'])
    if not math.isfinite(scale) or scale <= 0 or not all(map(math.isfinite, (origin_x, origin_y, origin_yaw))):
        raise ValueError('지도 해상도 또는 좌표 원점을 확인하세요.')
    image_path = map_yaml.parent / metadata['image']
    with Image.open(image_path) as image:
        pixels = np.asarray(image.convert('L'))
    occupancy = pixels / 255. if int(metadata.get('negate', 0)) else (255 - pixels) / 255.
    free = (occupancy < float(metadata.get('free_thresh', .196))) & (pixels != 205)
    points = np.asarray(load_route_points(csv_path))
    steps = np.roll(points, -1, axis=0) - points
    lengths = np.linalg.norm(steps, axis=1)
    if lengths.max() > max(.8, 4. * np.median(lengths)):
        raise ValueError(f'{csv_path}: 경로 중간 또는 마지막과 시작 사이에 큰 간격이 있습니다.')
    rotation = np.array([[math.cos(origin_yaw), -math.sin(origin_yaw)],
                         [math.sin(origin_yaw), math.cos(origin_yaw)]])
    for point, delta, length in zip(points, steps, lengths):
        count = max(2, math.ceil(length / min(.025, scale / 2.)) + 1)
        samples = point + np.linspace(0., 1., count)[:, None] * delta
        grid = ((samples - (origin_x, origin_y)) @ rotation) / scale
        col, row_from_bottom = np.floor(grid).astype(int).T
        row = pixels.shape[0] - 1 - row_from_bottom
        inside = (row >= 0) & (row < pixels.shape[0]) & (col >= 0) & (col < pixels.shape[1])
        if not np.all(inside) or not np.all(free[row, col]):
            raise ValueError(f'{csv_path}: ({point[0]:.2f}, {point[1]:.2f}) 부근에서 지도 밖, 벽 또는 미관측 칸을 지납니다.')
    return len(points)
