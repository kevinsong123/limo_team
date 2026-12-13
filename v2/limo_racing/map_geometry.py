"""Map-server YAML/PGM -> track corridor; never inspect Gazebo .world.

Only confirmed free pixels may be driven on. Unknown pixels are treated as
occupied. The user maps an obstacle-free Q1 loop before using Q2 dynamic LiDAR.
"""
from pathlib import Path
import math
import cv2
import numpy as np
import yaml

from limo_racing.world_parser import RasterWorld
from .clearance_policy import (clearance_stats, push_to_clearance_center,
                               choose_clearance_first)
from .erin_track import distance_centerline, require_clear_loop, select_erin_corridor
from limo_racing.planner_core import (_pair_boundaries_to_centerline,
                                      _fastest_valid_global_line, _vehicle_tracking_envelope_is_free,
                                      _candidate_is_dynamically_trackable, path_segments_are_free,
                                      smooth_closed, resample_closed, _speed_profile)

DEFAULT_MAP = '/home/lcb/LIMO_GAZEBO/ws_limo_humble/maps/testmap.yaml'


def load_saved_map(yaml_file):
    yaml_file=Path(yaml_file).expanduser().resolve()
    if not yaml_file.is_file():
        raise FileNotFoundError(f'Map YAML missing: {yaml_file}')
    data=yaml.safe_load(yaml_file.read_text(encoding='utf-8'))
    if not isinstance(data, dict):
        raise ValueError('Map YAML must contain a mapping with an image, resolution and origin')
    for key in ('image','resolution','origin'):
        if key not in data:
            raise ValueError(f'Map YAML is missing {key!r}')
    resolution=float(data['resolution'])
    origin=[float(x) for x in data['origin']]
    if len(origin)<3 or abs(origin[2])>1e-5:
        raise ValueError('Map origin yaw != 0 unsupported; do not silently misalign map coordinates.')
    if not 0.01 <= resolution <= 0.30:
        raise ValueError(f'Unexpected map resolution {resolution}')
    img_path=Path(str(data['image']))
    if not img_path.is_absolute():img_path=yaml_file.parent/img_path
    gray=cv2.imread(str(img_path),cv2.IMREAD_GRAYSCALE)
    if gray is None:raise FileNotFoundError(f'Map raster is missing/unreadable: {img_path}')
    if bool(int(data.get('negate',0))):
        occupancy=gray.astype(np.float32)/255.
    else:
        occupancy=(255.0-gray.astype(np.float32))/255.
    free_thresh=float(data.get('free_thresh',0.196))
    occupied_thresh=float(data.get('occupied_thresh',0.65))
    if not (0 <= free_thresh < occupied_thresh <= 1):
        raise ValueError('Map YAML free/occupied thresholds are invalid')
    # Unknown and occupied are BOTH forbidden; no shortcut through unobserved map.
    # ROS map_saver commonly uses gray 205 for UNKNOWN.  Some YAML threshold
    # settings would classify 205 as free: veto it explicitly for safety.
    unknown_gray=(gray.astype(np.int16)>=200)&(gray.astype(np.int16)<=210)
    known_free=(occupancy<free_thresh)&(~unknown_gray)
    if data.get('mode','trinary')=='raw':
        raise ValueError('Raw-mode map requires explicit conversion; expected slam_toolbox trinary/scale PGM')
    return raster_from_free(known_free, resolution, origin[:2])


def raster_from_free(known_free, resolution, origin):
    if not 0.01 <= resolution <= 0.30 or not np.isfinite(origin).all():
        raise ValueError('Unsupported map resolution or origin')
    obstacle = np.where(known_free, 0, 255).astype(np.uint8)
    height, width = obstacle.shape
    raster = RasterWorld(origin_x=origin[0], origin_y=origin[1], resolution=resolution,
                         width=width, height=height, structural_grid=obstacle,
                         full_grid=obstacle.copy())
    return raster, known_free


def load_occupancy_grid(msg):
    """Convert a Nav2 map into the planner's image-row convention."""
    info = msg.info
    origin = info.origin
    q = origin.orientation
    if (msg.header.frame_id != 'map' or
            not math.isclose(abs(q.w), 1.0, abs_tol=1e-5) or
            not np.allclose((q.x, q.y, q.z), 0.0, atol=1e-5)):
        raise ValueError('Expected an axis-aligned occupancy grid in the map frame')
    if not info.width or not info.height or len(msg.data) != info.width * info.height:
        raise ValueError('Invalid occupancy grid dimensions')
    # ROS rows start at the bottom. Reject unknown and all nonzero occupancy.
    free = (np.asarray(msg.data).reshape(info.height, info.width)[::-1] == 0)
    return raster_from_free(free, float(info.resolution),
                            (float(origin.position.x), float(origin.position.y)))


def identify_corridor(raster):
    return select_erin_corridor(raster)


def validate_race_map(raster, wall_margin):
    corridor, boundaries = identify_corridor(raster)
    require_clear_loop(raster, corridor, boundaries, wall_margin)


def plan_saved_map(yaml_file, max_speed=1.0, wall_min_clearance=0.34,
                   wall_target_clearance=0.43):
    return plan_raster(*load_saved_map(yaml_file), max_speed=max_speed,
                       wall_min_clearance=wall_min_clearance,
                       wall_target_clearance=wall_target_clearance)


def choose_racing_candidate(candidates, requested_min, prefer_time):
    if not prefer_time:
        return choose_clearance_first(candidates, requested_min=requested_min,
                                      fallback_min=.25)
    eligible = [candidate for candidate in candidates if candidate[3][0] >= requested_min]
    if not eligible:
        raise RuntimeError('No drivable loop meets the minimum wall clearance. Check the map or configured clearance.')
    return min(eligible, key=lambda candidate: (candidate[2], -candidate[3][1])), False


def plan_raster(raster, known_free, max_speed=1.0, wall_min_clearance=0.34,
                wall_target_clearance=0.43, prefer_time=False, start_hint=None,
                wheelbase=.24, max_steer=.42, lite=False):
    """Rank complete Ackermann loops after checking the body and mapped walls."""
    corridor, boundaries = identify_corridor(raster)
    midline = distance_centerline if lite else _pair_boundaries_to_centerline
    centerline = midline(raster, boundaries, sample_count=240)
    clear = cv2.distanceTransform(known_free.astype(np.uint8), cv2.DIST_L2, 5)*raster.resolution
    far = np.full(clear.shape, 999., dtype=np.float32)
    wall_min_clearance = float(wall_min_clearance)
    wall_target_clearance = float(wall_target_clearance)
    if not .25 <= wall_min_clearance <= .90 or wall_target_clearance < wall_min_clearance:
        raise ValueError('Expected 0.25 <= wall_min_clearance <= 0.90 and target >= min')

    walk = corridor & (clear >= (wall_min_clearance if prefer_time else .24))
    curvature_limit = min(2.15, math.tan(max_steer) / wheelbase)

    def valid(path, speeds, curvature):
        body_ok, _ = _vehicle_tracking_envelope_is_free(path, raster, corridor)
        dyn_ok, _ = _candidate_is_dynamically_trackable(
            curvature, speeds, 1.55, hard_curvature_limit=curvature_limit)
        # Require every interpolated segment to be inside an inflated mapped
        # corridor (not merely its discrete path vertices).
        return body_ok and dyn_ok and path_segments_are_free(path, raster, walk)

    candidates = []
    def consider(path, speed, curvature, time_sec, tag):
        if not valid(path, speed, curvature):
            return
        stats = clearance_stats(path, clear, raster)
        if stats[0] >= .25:
            candidates.append((path, speed, float(time_sec), stats, tag))

    # A robust base line through track center, plus clearance-gradient refinements.
    # Smoothed candidates are validated in full, including curved road geometry.
    smoothing = (5, 8, 3, 1, 2, 10, 12, 15) if lite else (1, 2, 3, 5, 8, 10, 12, 15)
    for passes in smoothing:
        base = resample_closed(smooth_closed(centerline, passes=passes, window=7), 600)
        for nudge in (0, 4, 9):
            trial = (base if nudge == 0 else push_to_clearance_center(
                base, corridor, raster, iterations=nudge,
                step=.035, max_drift=.28))
            v, k, t = _speed_profile(trial, max_speed=float(max_speed),
                                     max_lateral_accel=3., max_accel=1.3,
                                     max_brake=1.6, max_yaw_rate=1.55)
            consider(trial, v, k, t, f'centerline smooth={passes} push={nudge}')
            if lite and candidates and candidates[-1][3][0] >= wall_min_clearance:
                break
        if lite and candidates and candidates[-1][3][0] >= wall_min_clearance:
            break

    if not lite or not any(candidate[3][0] >= wall_min_clearance for candidate in candidates):
        try:
            optimized, _, _, _, _, _ = _fastest_valid_global_line(
                centerline, raster, corridor, clear, far,
                base_wall_clearance=wall_min_clearance,
                base_obstacle_clearance=.24,
                max_speed=float(max_speed), max_lateral_accel=3., max_accel=1.3,
                max_brake=1.6, max_yaw_rate=1.55, start_hint=start_hint,
                wall_clearance_floor=wall_min_clearance if prefer_time else 0.)
            speed, curvature, lap = _speed_profile(optimized, float(max_speed), 3., 1.3, 1.6, 1.55)
            consider(optimized, speed, curvature, lap, 'optimized racing line')
        except (RuntimeError, ValueError):
            pass  # A centered route can still be valid without the time optimizer.

    selected, degraded = choose_racing_candidate(candidates, wall_min_clearance, prefer_time)
    path, speed, lap, stats, tag = selected
    notes = [f'Wall-aware GLOBAL: {tag}; minimum wall distance {stats[0]:.3f} m, '
             f'15%-ile {stats[1]:.3f} m, mean {stats[2]:.3f} m; '
             f'min requested {wall_min_clearance:.2f} m, target {wall_target_clearance:.2f} m']
    if degraded:
        notes.append('WARNING: narrow track forced lower wall clearance than requested! '
                     'Inspect map and widen corridor; no unsafe speed override.')
    if stats[1] < wall_target_clearance:
        notes.append('Wall target is not reached over at least 15% of route; '
                     'map geometry limits clearance. Inspect RViz walls.')
    return path, speed, lap, notes, raster, corridor
