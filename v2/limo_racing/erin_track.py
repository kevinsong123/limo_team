"""Erin's wall-gap, distance-midline, and lateral-offset ideas for saved maps.

Adapted from team code in erin/limo_racing/limo_racing/make_raceline.py and
racing_core.py. Uses the main stack's occupancy semantics and route validators.
"""

import math

import cv2
import numpy as np

from .planner_core import resample_closed, resample_open
from .world_parser import grid_to_world


def _loop_component(mask, resolution, island_anchor=None):
    count, labels, stats, _ = cv2.connectedComponentsWithStats(mask, connectivity=4)
    height, width = mask.shape
    for label in np.argsort(-stats[1:count, cv2.CC_STAT_AREA]) + 1:
        x, y, w, h, area = stats[label]
        if x == 0 or y == 0 or x + w == width or y + h == height or area * resolution**2 < .5:
            continue
        component = labels == label
        contours, hierarchy = cv2.findContours(component.astype(np.uint8), cv2.RETR_CCOMP,
                                                cv2.CHAIN_APPROX_NONE)
        if hierarchy is None:
            continue
        for index in sorted(range(len(contours)), key=lambda i: cv2.contourArea(contours[i]), reverse=True):
            parent = hierarchy[0, index, 3]
            hole = contours[index]
            if parent >= 0 and cv2.contourArea(hole) * resolution**2 >= .5:
                if island_anchor is not None and cv2.pointPolygonTest(hole, island_anchor, False) < 0:
                    continue
                return component, (contours[parent], hole)
    return None


def select_erin_corridor(raster):
    """Bridge wall gaps by expanding blocked cells for topology. Keep all unknown cells blocked."""
    known = (raster.structural_grid == 0).astype(np.uint8)
    radii = dict.fromkeys(max(1, round(gap / raster.resolution)) for gap in (.10, .15, .20, .25, .30))
    for radius in radii:
        kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * radius + 1, 2 * radius + 1))
        result = _loop_component(cv2.erode(known, kernel), raster.resolution)
        if result is not None:
            return result
    raise RuntimeError('Could not identify the enclosed racing corridor from wall geometry.')


def _filled(shape, boundary):
    return cv2.drawContours(np.zeros(shape, np.uint8), [boundary], 0, 1, cv2.FILLED)


def require_clear_loop(raster, corridor, boundaries, wall_margin):
    """Reject a pinched track before launch if the reserved center clearance breaks the loop."""
    free = (raster.structural_grid == 0).astype(np.uint8)
    clearance = cv2.distanceTransform(np.pad(free, 1), cv2.DIST_L2, 5)[1:-1, 1:-1] * raster.resolution
    inner = _filled(free.shape, boundaries[1])
    row, col = np.unravel_index(np.argmax(cv2.distanceTransform(inner, cv2.DIST_L2, 5)), inner.shape)
    walkable = (corridor & (clearance >= wall_margin)).astype(np.uint8)
    if _loop_component(walkable, raster.resolution, (float(col), float(row))) is None:
        raise RuntimeError(f'코스는 검출됐지만 벽과 {wall_margin:.2f} m 이상 떨어진 한 바퀴 통로가 없습니다. '
                           '지도에서 끊긴 구간이나 좁게 기록된 구간을 확인하세요.')


def distance_centerline(raster, boundaries, sample_count):
    """Trace the locus equidistant from the inner and outer walls."""
    shape = raster.height, raster.width
    outer = _filled(shape, boundaries[0])
    inner = _filled(shape, boundaries[1])
    outer_dist = cv2.distanceTransform(outer, cv2.DIST_L2, 5)
    inner_dist = cv2.distanceTransform(1 - inner, cv2.DIST_L2, 5)
    midpoint = ((outer != 0) & (inner_dist <= outer_dist)).astype(np.uint8)
    contours, _ = cv2.findContours(midpoint, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
    if not contours:
        raise RuntimeError('No track midline at equal distance from the two walls.')
    contour = max(contours, key=cv2.contourArea)[:, 0]
    xy = np.asarray([grid_to_world(col, row, raster) for col, row in contour])
    return resample_closed(xy, sample_count)


def lateral_rejoin_candidates(segment, pose):
    """Use Erin's cubic Hermite lateral offsets, then return to the same global path."""
    if len(segment) < 4:
        return
    unique = np.r_[True, np.linalg.norm(np.diff(segment, axis=0), axis=1) > 1e-6]
    ref = resample_open(segment[unique], .08)
    if len(ref) < 4 or np.linalg.norm(np.asarray(pose[:2]) - ref[0]) > .30:
        return
    s = np.r_[0., np.cumsum(np.linalg.norm(np.diff(ref, axis=0), axis=1))]
    if s[-1] < 2.0:
        return
    tangent = np.gradient(ref, axis=0)
    yaw = np.arctan2(tangent[:, 1], tangent[:, 0])
    normals = np.column_stack((-np.sin(yaw), np.cos(yaw)))
    heading_error = math.remainder(float(pose[2]) - yaw[0], math.tau)
    if abs(heading_error) > .55:
        return
    start = np.asarray(pose[:2]) - ref[0]
    lateral = float(np.dot(start, normals[0]))
    longitudinal = start - lateral * normals[0]
    for transition in (.85, 1.15):
        u = np.minimum(s / transition, 1.)
        h00 = 2 * u**3 - 3 * u**2 + 1
        h10 = u**3 - 2 * u**2 + u
        blend = np.clip((s - transition) / (s[-1] - transition), 0., 1.)
        fade = 1. - blend**2 * (3. - 2. * blend)
        for offset in (-.36, .36, -.54, .54):
            d = (h00 * lateral + h10 * transition * math.tan(heading_error) + (1. - h00) * offset) * fade
            route = ref + d[:, None] * normals + h00[:, None] * longitudinal
            route[0] = pose[:2]
            route[-1] = segment[-1]
            yield route
