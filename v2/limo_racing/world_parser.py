#!/usr/bin/env python3
"""
Gazebo/SDF .world -> 2D geometry parser.

The parser separates:
  - structural geometry: track/map/walls used to extract the closed track
  - obstacle geometry: everything else that can block the car

Supported collision geometry:
  box, cylinder, sphere
Optional:
  mesh (uses trimesh if installed; otherwise a conservative fallback footprint)

The parser uses collision geometry, not visual geometry.
"""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
import math
import os
import xml.etree.ElementTree as ET

import cv2
import numpy as np


@dataclass
class Pose2D:
    x: float = 0.0
    y: float = 0.0
    yaw: float = 0.0
    z: float = 0.0


@dataclass
class Footprint:
    polygon: np.ndarray            # Nx2 world coordinates
    model_name: str
    link_name: str
    collision_name: str
    kind: str
    structural: bool = False


@dataclass
class ParsedWorld:
    footprints: list[Footprint]
    structural: list[Footprint]
    obstacles: list[Footprint]
    warnings: list[str]


@dataclass
class RasterWorld:
    origin_x: float
    origin_y: float
    resolution: float
    width: int
    height: int
    structural_grid: np.ndarray    # uint8: 255 = occupied
    full_grid: np.ndarray          # uint8: 255 = occupied


def parse_pose(text: str | None) -> Pose2D:
    if not text:
        return Pose2D()
    values = [float(x) for x in text.split()]
    values += [0.0] * (6 - len(values))
    return Pose2D(values[0], values[1], values[5], values[2])


def compose_pose(a: Pose2D, b: Pose2D) -> Pose2D:
    """SE(2) compose a ⊕ b, while simply adding z."""
    c = math.cos(a.yaw)
    s = math.sin(a.yaw)
    return Pose2D(
        x=a.x + c * b.x - s * b.y,
        y=a.y + s * b.x + c * b.y,
        yaw=a.yaw + b.yaw,
        z=a.z + b.z,
    )


def transform_polygon(poly: np.ndarray, pose: Pose2D) -> np.ndarray:
    c = math.cos(pose.yaw)
    s = math.sin(pose.yaw)
    rot = np.array([[c, -s], [s, c]], dtype=np.float64)
    return poly @ rot.T + np.array([pose.x, pose.y], dtype=np.float64)


def local_box_polygon(size_x: float, size_y: float) -> np.ndarray:
    hx = 0.5 * size_x
    hy = 0.5 * size_y
    return np.array(
        [[-hx, -hy], [hx, -hy], [hx, hy], [-hx, hy]],
        dtype=np.float64,
    )


def local_circle_polygon(radius: float, samples: int = 24) -> np.ndarray:
    angles = np.linspace(0.0, 2.0 * math.pi, samples, endpoint=False)
    return np.column_stack([radius * np.cos(angles), radius * np.sin(angles)])


class WorldParser:
    def __init__(self):
        self.warnings: list[str] = []

    @staticmethod
    def _name_is_floor(name: str) -> bool:
        n = name.lower()
        return any(k in n for k in ('floor', 'ground_plane', 'ground'))

    @staticmethod
    def _model_is_obstacle(name: str) -> bool:
        n = name.lower()
        keys = (
            'obstacle', 'cone', 'barrel', 'block', 'box_obstacle',
            'barrier_obstacle', 'bollard',
        )
        return any(k in n for k in keys)

    @staticmethod
    def _model_is_structural_by_name(name: str) -> bool:
        n = name.lower()
        keys = ('map', 'track', 'circuit', 'wall')
        return any(k in n for k in keys)

    def _mesh_polygon(self, uri: str, scale: np.ndarray, base_dir: Path) -> np.ndarray:
        path = self._resolve_uri(uri, base_dir)
        if path is not None:
            try:
                import trimesh  # optional
                mesh = trimesh.load(str(path), force='mesh')
                bounds = np.asarray(mesh.bounds, dtype=np.float64)
                sx = max(0.02, (bounds[1, 0] - bounds[0, 0]) * scale[0])
                sy = max(0.02, (bounds[1, 1] - bounds[0, 1]) * scale[1])
                return local_box_polygon(sx, sy)
            except Exception as exc:
                self.warnings.append(
                    f'Mesh {uri}: exact bounds unavailable ({exc}); '
                    'using conservative fallback.'
                )

        # Conservative generic fallback. This should not be used for the
        # normal roboracer wall boxes, but prevents an unknown mesh from
        # silently disappearing.
        sx = max(0.40, 0.50 * abs(float(scale[0])))
        sy = max(0.40, 0.50 * abs(float(scale[1])))
        return local_box_polygon(sx, sy)

    @staticmethod
    def _resolve_uri(uri: str, base_dir: Path) -> Path | None:
        if not uri:
            return None

        if uri.startswith('file://'):
            p = Path(uri[7:])
            return p if p.exists() else None

        if uri.startswith('model://'):
            rel = uri[len('model://'):]
            model, _, rest = rel.partition('/')
            search_roots = []

            for env_name in ('GAZEBO_MODEL_PATH', 'IGN_GAZEBO_RESOURCE_PATH'):
                for raw in os.environ.get(env_name, '').split(':'):
                    if raw:
                        search_roots.append(Path(raw))

            search_roots.extend([
                Path.home() / '.gazebo' / 'models',
                Path('/usr/share/gazebo-11/models'),
            ])

            for root in search_roots:
                p = root / model / rest
                if p.exists():
                    return p
            return None

        p = Path(uri)
        if not p.is_absolute():
            p = base_dir / p
        return p if p.exists() else None

    def _collision_footprint(
        self,
        collision: ET.Element,
        world_pose: Pose2D,
        model_name: str,
        link_name: str,
        structural_hint: bool,
        base_dir: Path,
    ) -> Footprint | None:

        collision_name = collision.attrib.get('name', 'collision')

        if self._name_is_floor(collision_name):
            return None

        geometry = collision.find('geometry')
        if geometry is None:
            return None

        collision_pose = compose_pose(
            world_pose,
            parse_pose(collision.findtext('pose')),
        )

        local_poly = None
        kind = 'unknown'
        top_z = collision_pose.z + 0.10

        box = geometry.find('box')
        cylinder = geometry.find('cylinder')
        sphere = geometry.find('sphere')
        mesh = geometry.find('mesh')

        if box is not None:
            vals = [float(x) for x in box.findtext('size', '0 0 0').split()]
            vals += [0.0] * (3 - len(vals))
            sx, sy, sz = vals[:3]

            if sx <= 0.0 or sy <= 0.0:
                return None

            top_z = collision_pose.z + 0.5 * sz
            # Large, flat floor-like boxes should not become walls.
            if sz <= 0.08 and sx * sy > 4.0:
                return None

            local_poly = local_box_polygon(sx, sy)
            kind = 'box'

        elif cylinder is not None:
            radius = float(cylinder.findtext('radius', '0'))
            length = float(cylinder.findtext('length', '0'))
            if radius <= 0.0:
                return None
            top_z = collision_pose.z + 0.5 * length
            local_poly = local_circle_polygon(radius)
            kind = 'cylinder'

        elif sphere is not None:
            radius = float(sphere.findtext('radius', '0'))
            if radius <= 0.0:
                return None
            top_z = collision_pose.z + radius
            local_poly = local_circle_polygon(radius)
            kind = 'sphere'

        elif mesh is not None:
            uri = mesh.findtext('uri', '')
            scale_vals = [float(x) for x in mesh.findtext('scale', '1 1 1').split()]
            scale_vals += [1.0] * (3 - len(scale_vals))
            local_poly = self._mesh_polygon(
                uri, np.asarray(scale_vals[:3], dtype=np.float64), base_dir
            )
            kind = 'mesh'

        else:
            self.warnings.append(
                f'Unsupported geometry in {model_name}/{link_name}/{collision_name}'
            )
            return None

        # Ignore collision geometry that is entirely below the driving plane.
        if top_z < 0.02:
            return None

        polygon = transform_polygon(local_poly, collision_pose)

        structural = (
            structural_hint
            or 'wall' in collision_name.lower()
        )

        return Footprint(
            polygon=polygon,
            model_name=model_name,
            link_name=link_name,
            collision_name=collision_name,
            kind=kind,
            structural=structural,
        )

    def parse(self, world_file: str | Path) -> ParsedWorld:
        world_file = Path(world_file).expanduser().resolve()
        tree = ET.parse(str(world_file))
        root = tree.getroot()
        base_dir = world_file.parent

        footprints: list[Footprint] = []

        # World may be root <sdf><world> or directly <world>.
        world = root.find('world') if root.tag != 'world' else root
        if world is None:
            world = root.find('.//world')
        if world is None:
            raise ValueError('No <world> element found in SDF/world file.')

        for model in world.findall('model'):
            model_name = model.attrib.get('name', 'model')
            model_pose = parse_pose(model.findtext('pose'))

            links = model.findall('link')
            collision_count = sum(len(link.findall('collision')) for link in links)

            structural_hint = (
                self._model_is_structural_by_name(model_name)
                or collision_count >= 10
            )
            if self._model_is_obstacle(model_name):
                structural_hint = False

            for link in links:
                link_name = link.attrib.get('name', 'link')
                link_pose = compose_pose(
                    model_pose,
                    parse_pose(link.findtext('pose')),
                )

                for collision in link.findall('collision'):
                    fp = self._collision_footprint(
                        collision,
                        link_pose,
                        model_name,
                        link_name,
                        structural_hint,
                        base_dir,
                    )
                    if fp is not None:
                        footprints.append(fp)

        structural = [f for f in footprints if f.structural]
        obstacles = [f for f in footprints if not f.structural]

        if not structural:
            # Last-resort fallback: consider all parsed collisions structural.
            self.warnings.append(
                'No structural track model was confidently detected; '
                'treating all collision geometry as structural.'
            )
            for fp in footprints:
                fp.structural = True
            structural = list(footprints)
            obstacles = []

        return ParsedWorld(
            footprints=footprints,
            structural=structural,
            obstacles=obstacles,
            warnings=list(self.warnings),
        )

    @staticmethod
    def rasterize(
        parsed: ParsedWorld,
        resolution: float = 0.05,
        padding: float = 2.0,
    ) -> RasterWorld:

        if not parsed.footprints:
            raise ValueError('World contains no usable collision footprints.')

        all_points = np.vstack([fp.polygon for fp in parsed.footprints])

        min_x = float(np.min(all_points[:, 0]) - padding)
        max_x = float(np.max(all_points[:, 0]) + padding)
        min_y = float(np.min(all_points[:, 1]) - padding)
        max_y = float(np.max(all_points[:, 1]) + padding)

        width = max(20, int(math.ceil((max_x - min_x) / resolution)))
        height = max(20, int(math.ceil((max_y - min_y) / resolution)))

        structural_grid = np.zeros((height, width), dtype=np.uint8)
        full_grid = np.zeros((height, width), dtype=np.uint8)

        def poly_to_pixels(poly: np.ndarray) -> np.ndarray:
            cols = np.round((poly[:, 0] - min_x) / resolution).astype(np.int32)
            rows = np.round((poly[:, 1] - min_y) / resolution).astype(np.int32)
            rows = (height - 1) - rows
            return np.column_stack([cols, rows]).reshape((-1, 1, 2))

        for fp in parsed.footprints:
            pix = poly_to_pixels(fp.polygon)
            cv2.fillPoly(full_grid, [pix], 255)
            if fp.structural:
                cv2.fillPoly(structural_grid, [pix], 255)

        return RasterWorld(
            origin_x=min_x,
            origin_y=min_y,
            resolution=resolution,
            width=width,
            height=height,
            structural_grid=structural_grid,
            full_grid=full_grid,
        )


def inflate_grid(grid: np.ndarray, radius_m: float, resolution: float) -> np.ndarray:
    pixels = max(0, int(math.ceil(radius_m / resolution)))
    if pixels <= 0:
        return grid.copy()

    k = pixels * 2 + 1
    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (k, k))
    return cv2.dilate(grid, kernel, iterations=1)


def grid_to_world(col: float, row: float, raster: RasterWorld) -> tuple[float, float]:
    x = raster.origin_x + (col + 0.5) * raster.resolution
    y_from_bottom = (raster.height - 1 - row) + 0.5
    y = raster.origin_y + y_from_bottom * raster.resolution
    return x, y


def world_to_grid(x: float, y: float, raster: RasterWorld) -> tuple[int, int]:
    col = int(math.floor((x - raster.origin_x) / raster.resolution))
    row_from_bottom = int(math.floor((y - raster.origin_y) / raster.resolution))
    row = raster.height - 1 - row_from_bottom
    return row, col
