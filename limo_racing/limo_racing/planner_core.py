#!/usr/bin/env python3
from __future__ import annotations

from dataclasses import dataclass
import heapq
import math
from pathlib import Path

import cv2
import numpy as np

from .world_parser import (
    WorldParser,
    RasterWorld,
    grid_to_world,
    world_to_grid,
)


@dataclass
class PlanResult:
    path: np.ndarray
    speed: np.ndarray
    curvature: np.ndarray
    estimated_lap_time: float
    wall_clearance_min: float
    obstacle_clearance_min: float
    obstacle_detours: int
    raster: RasterWorld
    notes: tuple[str, ...] = ()


def resample_closed(points: np.ndarray, count: int) -> np.ndarray:
    points = np.asarray(points, dtype=np.float64)
    if len(points) < 3:
        raise ValueError('A closed path needs at least 3 points.')

    closed = np.vstack([points, points[0]])
    seg = np.linalg.norm(np.diff(closed, axis=0), axis=1)
    s = np.concatenate([[0.0], np.cumsum(seg)])

    if s[-1] <= 1e-9:
        raise ValueError('Degenerate closed path.')

    target = np.linspace(0.0, float(s[-1]), count, endpoint=False)
    x = np.interp(target, s, closed[:, 0])
    y = np.interp(target, s, closed[:, 1])
    return np.column_stack([x, y])


def resample_open(points: np.ndarray, spacing: float) -> np.ndarray:
    points = np.asarray(points, dtype=np.float64)
    if len(points) < 2:
        return points.copy()

    seg = np.linalg.norm(np.diff(points, axis=0), axis=1)
    s = np.concatenate([[0.0], np.cumsum(seg)])

    if s[-1] <= 1e-9:
        return points[:1].copy()

    count = max(2, int(math.ceil(float(s[-1]) / spacing)) + 1)
    target = np.linspace(0.0, float(s[-1]), count)
    x = np.interp(target, s, points[:, 0])
    y = np.interp(target, s, points[:, 1])
    return np.column_stack([x, y])


def smooth_closed(points: np.ndarray, passes: int = 3, window: int = 7) -> np.ndarray:
    result = np.asarray(points, dtype=np.float64).copy()
    half = window // 2

    for _ in range(passes):
        accum = np.zeros_like(result)
        for k in range(-half, half + 1):
            accum += np.roll(result, k, axis=0)
        result = accum / float(window)

    return result


def path_curvature(points: np.ndarray) -> np.ndarray:
    points = np.asarray(points, dtype=np.float64)
    p0 = np.roll(points, 1, axis=0)
    p1 = points
    p2 = np.roll(points, -1, axis=0)

    a = np.linalg.norm(p1 - p0, axis=1)
    b = np.linalg.norm(p2 - p1, axis=1)
    c = np.linalg.norm(p2 - p0, axis=1)

    cross = (
        (p1[:, 0] - p0[:, 0]) * (p2[:, 1] - p0[:, 1])
        - (p1[:, 1] - p0[:, 1]) * (p2[:, 0] - p0[:, 0])
    )

    return 2.0 * cross / np.maximum(a * b * c, 1e-8)


def point_is_free(point: np.ndarray, raster: RasterWorld, walkable: np.ndarray) -> bool:
    row, col = world_to_grid(float(point[0]), float(point[1]), raster)
    return (
        0 <= row < raster.height
        and 0 <= col < raster.width
        and bool(walkable[row, col])
    )


def segment_is_free(a: np.ndarray, b: np.ndarray, raster: RasterWorld, walkable: np.ndarray) -> bool:
    distance = float(np.linalg.norm(b - a))
    samples = max(
        2,
        int(math.ceil(distance / max(0.01, raster.resolution * 0.35))) + 1,
    )

    for t in np.linspace(0.0, 1.0, samples):
        p = (1.0 - t) * a + t * b
        if not point_is_free(p, raster, walkable):
            return False

    return True


def path_segments_are_free(path: np.ndarray, raster: RasterWorld, walkable: np.ndarray) -> bool:
    for i in range(len(path)):
        if not segment_is_free(path[i], path[(i + 1) % len(path)], raster, walkable):
            return False
    return True


def _select_track_corridor(raster: RasterWorld) -> tuple[np.ndarray, list[np.ndarray]]:
    # The IFAC wall geometry contains tiny raster gaps.  This 2-pixel closing-by-
    # dilation is used ONLY to determine track topology and the two corridor
    # boundaries.  Collision checks later use the original geometry.
    topology_walls = cv2.dilate(
        raster.structural_grid,
        np.ones((5, 5), dtype=np.uint8),
        iterations=1,
    )

    free = (topology_walls == 0).astype(np.uint8)
    num, labels, stats, _ = cv2.connectedComponentsWithStats(free, connectivity=8)

    candidates: list[tuple[int, int, list[np.ndarray]]] = []

    for label in range(1, num):
        component = labels == label
        touches_border = (
            np.any(component[0, :])
            or np.any(component[-1, :])
            or np.any(component[:, 0])
            or np.any(component[:, -1])
        )

        if touches_border:
            continue

        area = int(stats[label, cv2.CC_STAT_AREA])
        if area < 300:
            continue

        contours, _ = cv2.findContours(
            component.astype(np.uint8) * 255,
            cv2.RETR_CCOMP,
            cv2.CHAIN_APPROX_NONE,
        )

        if len(contours) < 2:
            continue

        contours = sorted(contours, key=cv2.contourArea, reverse=True)
        candidates.append((area, label, contours[:2]))

    if not candidates:
        raise RuntimeError(
            'Could not identify the enclosed racing corridor from wall geometry.'
        )

    _, best_label, boundaries = max(candidates, key=lambda x: x[0])
    corridor = labels == best_label
    return corridor, boundaries


def _pair_boundaries_to_centerline(
    raster: RasterWorld,
    boundaries: list[np.ndarray],
    sample_count: int,
) -> np.ndarray:
    outer = resample_closed(boundaries[0][:, 0, :], sample_count)
    inner0 = resample_closed(boundaries[1][:, 0, :], sample_count)

    best_score = float('inf')
    best_inner = None

    for reverse in (False, True):
        inner = inner0[::-1].copy() if reverse else inner0.copy()

        for shift in range(sample_count):
            shifted = np.roll(inner, shift, axis=0)
            diff = outer - shifted
            score = float(np.mean(np.sum(diff * diff, axis=1)))

            if score < best_score:
                best_score = score
                best_inner = shifted.copy()

    if best_inner is None:
        raise RuntimeError('Failed to pair the inner and outer track boundaries.')

    center_pixels = 0.5 * (outer + best_inner)
    center_pixels = smooth_closed(center_pixels, passes=3, window=7)

    world_points = np.array(
        [grid_to_world(float(col), float(row), raster) for col, row in center_pixels],
        dtype=np.float64,
    )

    return world_points


def _astar(
    start: tuple[int, int],
    goal: tuple[int, int],
    walkable: np.ndarray,
    clearance_pixels: np.ndarray,
    resolution: float,
    padding_cells: int,
) -> list[tuple[int, int]] | None:
    h, w = walkable.shape
    sr, sc = start
    gr, gc = goal

    r0 = max(0, min(sr, gr) - padding_cells)
    r1 = min(h, max(sr, gr) + padding_cells + 1)
    c0 = max(0, min(sc, gc) - padding_cells)
    c1 = min(w, max(sc, gc) + padding_cells + 1)

    local_walk = walkable[r0:r1, c0:c1]
    local_clear = clearance_pixels[r0:r1, c0:c1]

    sr -= r0
    gr -= r0
    sc -= c0
    gc -= c0

    if not (
        0 <= sr < local_walk.shape[0]
        and 0 <= sc < local_walk.shape[1]
        and 0 <= gr < local_walk.shape[0]
        and 0 <= gc < local_walk.shape[1]
    ):
        return None

    if not local_walk[sr, sc] or not local_walk[gr, gc]:
        return None

    inf = 1e18
    g_cost = np.full(local_walk.shape, inf, dtype=np.float64)
    parent_r = np.full(local_walk.shape, -1, dtype=np.int32)
    parent_c = np.full(local_walk.shape, -1, dtype=np.int32)

    g_cost[sr, sc] = 0.0

    def heuristic(row: int, col: int) -> float:
        return math.hypot(row - gr, col - gc)

    queue: list[tuple[float, float, int, int]] = [
        (heuristic(sr, sc), 0.0, sr, sc)
    ]

    neighbors = (
        (-1, 0, 1.0),
        (1, 0, 1.0),
        (0, -1, 1.0),
        (0, 1, 1.0),
        (-1, -1, math.sqrt(2.0)),
        (-1, 1, math.sqrt(2.0)),
        (1, -1, math.sqrt(2.0)),
        (1, 1, math.sqrt(2.0)),
    )

    while queue:
        _, current_g, row, col = heapq.heappop(queue)

        if current_g > g_cost[row, col] + 1e-9:
            continue

        if (row, col) == (gr, gc):
            route: list[tuple[int, int]] = []
            rr, cc = row, col

            while True:
                route.append((rr + r0, cc + c0))
                if (rr, cc) == (sr, sc):
                    break
                rr, cc = int(parent_r[rr, cc]), int(parent_c[rr, cc])

            route.reverse()
            return route

        for dr, dc, step in neighbors:
            nr = row + dr
            nc = col + dc

            if not (
                0 <= nr < local_walk.shape[0]
                and 0 <= nc < local_walk.shape[1]
            ):
                continue

            if not local_walk[nr, nc]:
                continue

            # Prevent diagonal corner cutting.
            if dr != 0 and dc != 0:
                if not local_walk[row + dr, col] or not local_walk[row, col + dc]:
                    continue

            clearance_m = float(local_clear[nr, nc]) * resolution
            center_bias = 0.45 * math.exp(-clearance_m / 0.20)
            next_g = current_g + step * (1.0 + center_bias)

            if next_g < g_cost[nr, nc]:
                g_cost[nr, nc] = next_g
                parent_r[nr, nc] = row
                parent_c[nr, nc] = col
                heapq.heappush(
                    queue,
                    (next_g + heuristic(nr, nc), next_g, nr, nc),
                )

    return None


def _smooth_open_safe(
    points: np.ndarray,
    raster: RasterWorld,
    walkable: np.ndarray,
) -> np.ndarray:
    # Start from a dense version of the A* polyline, then use a few rounds of
    # Chaikin corner cutting.  A whole smoothing round is accepted only if every
    # resulting segment remains collision-free.
    best = resample_open(points, spacing=0.06)

    for _ in range(5):
        q = [best[0]]

        for i in range(len(best) - 1):
            a = best[i]
            b = best[i + 1]
            q.append(0.75 * a + 0.25 * b)
            q.append(0.25 * a + 0.75 * b)

        q.append(best[-1])
        trial = resample_open(np.asarray(q, dtype=np.float64), spacing=0.045)

        ok = all(
            segment_is_free(trial[i], trial[i + 1], raster, walkable)
            for i in range(len(trial) - 1)
        )

        if not ok:
            break

        best = trial

    return best


def _runs_of_true(mask: np.ndarray) -> list[tuple[int, int]]:
    runs: list[tuple[int, int]] = []
    i = 0
    n = len(mask)

    while i < n:
        if not mask[i]:
            i += 1
            continue

        j = i
        while j + 1 < n and mask[j + 1]:
            j += 1

        runs.append((i, j))
        i = j + 1

    return runs


def _build_obstacle_aware_path(
    base_path: np.ndarray,
    raster: RasterWorld,
    corridor: np.ndarray,
    wall_clearance_map: np.ndarray,
    obstacle_clearance_map: np.ndarray,
    wall_clearance: float,
    obstacle_clearance: float,
) -> tuple[np.ndarray, np.ndarray, int]:
    walkable = (
        corridor
        & (wall_clearance_map >= wall_clearance)
        & (obstacle_clearance_map >= obstacle_clearance)
    )

    if not np.any(walkable):
        raise RuntimeError('No drivable cells remain after applying clearances.')

    blocked = np.array(
        [not point_is_free(point, raster, walkable) for point in base_path],
        dtype=bool,
    )

    if not np.any(blocked):
        if not path_segments_are_free(base_path, raster, walkable):
            raise RuntimeError('Base centerline contains a blocked segment.')
        return base_path.copy(), walkable, 0

    good = np.flatnonzero(~blocked)
    if len(good) == 0:
        raise RuntimeError('The complete centerline is blocked.')

    # Rotate so index zero is known-good.  This converts a possible cyclic
    # blocked run into ordinary non-wrapping runs.
    pivot = int(good[0])
    base = np.roll(base_path, -pivot, axis=0)
    blocked = np.roll(blocked, -pivot)

    runs = _runs_of_true(blocked)
    path = base.copy()
    n = len(base)

    clearance_pixels = cv2.distanceTransform(
        walkable.astype(np.uint8),
        cv2.DIST_L2,
        5,
    )

    # Replace later runs first so the original indexes stay valid while we splice.
    for first, last in reversed(runs):
        padding = 22
        start_i = max(0, first - padding)
        end_i = min(n - 1, last + padding)

        start_cell = world_to_grid(
            float(base[start_i, 0]),
            float(base[start_i, 1]),
            raster,
        )
        end_cell = world_to_grid(
            float(base[end_i, 0]),
            float(base[end_i, 1]),
            raster,
        )

        route = None
        for crop_padding in (50, 80, 120, 180):
            route = _astar(
                start_cell,
                end_cell,
                walkable,
                clearance_pixels,
                raster.resolution,
                crop_padding,
            )
            if route is not None:
                break

        if route is None:
            raise RuntimeError(
                'A local obstacle detour could not be found within the track corridor.'
            )

        detour = np.array(
            [grid_to_world(col, row, raster) for row, col in route],
            dtype=np.float64,
        )

        # Greedy line-of-sight simplification removes the grid staircase before
        # smoothing.  It preserves collision-free straight segments.
        simplified = [detour[0]]
        anchor = 0
        while anchor < len(detour) - 1:
            candidate = len(detour) - 1
            while candidate > anchor + 1 and not segment_is_free(
                detour[anchor], detour[candidate], raster, walkable
            ):
                candidate -= 1
            simplified.append(detour[candidate])
            anchor = candidate

        detour = np.asarray(simplified, dtype=np.float64)
        detour = _smooth_open_safe(detour, raster, walkable)

        if not all(
            segment_is_free(detour[i], detour[i + 1], raster, walkable)
            for i in range(len(detour) - 1)
        ):
            raise RuntimeError('Smoothed A* detour failed collision validation.')

        path = np.vstack([
            path[:start_i],
            detour,
            path[end_i + 1:],
        ])

    # Resample along the actual polyline.  If any resampled chord somehow cuts a
    # corner, keep the denser original polyline instead.
    resampled = resample_closed(path, 600)

    if path_segments_are_free(resampled, raster, walkable):
        path = resampled
    elif not path_segments_are_free(path, raster, walkable):
        raise RuntimeError('Final obstacle-aware route is not collision-free.')

    return path, walkable, len(runs)



def _smooth_closed_safe(
    path: np.ndarray,
    raster: RasterWorld,
    walkable: np.ndarray,
    passes: int = 4,
    lam: float = 0.22,
) -> np.ndarray:
    """
    Collision-validated elastic smoothing for the final closed route.

    A whole smoothing pass is accepted when every segment stays inside the
    drivable mask.  If the whole pass is too aggressive, points are accepted
    one-by-one only when both adjacent segments remain valid.
    """
    best = np.asarray(path, dtype=np.float64).copy()

    for _ in range(max(0, int(passes))):
        trial = (
            lam * np.roll(best, 1, axis=0)
            + (1.0 - 2.0 * lam) * best
            + lam * np.roll(best, -1, axis=0)
        )

        if path_segments_are_free(trial, raster, walkable):
            best = trial
            continue

        updated = best.copy()
        n = len(best)

        for i in range(n):
            candidate = trial[i]
            prev_point = updated[(i - 1) % n]
            next_point = best[(i + 1) % n]

            if (
                segment_is_free(prev_point, candidate, raster, walkable)
                and segment_is_free(candidate, next_point, raster, walkable)
            ):
                updated[i] = candidate

        if path_segments_are_free(updated, raster, walkable):
            best = updated

    return best



def _centerline_normals(centerline: np.ndarray) -> np.ndarray:
    prev = np.roll(centerline, 2, axis=0)
    nxt = np.roll(centerline, -2, axis=0)
    tangent = nxt - prev
    tangent /= np.maximum(
        np.linalg.norm(tangent, axis=1, keepdims=True),
        1e-9,
    )
    return np.column_stack([
        -tangent[:, 1],
        tangent[:, 0],
    ])


def _ray_free_distance(
    point: np.ndarray,
    normal: np.ndarray,
    sign: float,
    raster: RasterWorld,
    mask: np.ndarray,
    *,
    max_distance: float = 2.0,
    step: float = 0.02,
) -> float:
    last = 0.0
    distance = 0.0

    while distance <= max_distance + 1e-9:
        q = point + sign * distance * normal

        if not point_is_free(q, raster, mask):
            break

        last = distance
        distance += step

    return last


def _curvature_three(
    a: np.ndarray,
    b: np.ndarray,
    c: np.ndarray,
) -> float:
    ab = float(np.linalg.norm(b - a))
    bc = float(np.linalg.norm(c - b))
    ac = float(np.linalg.norm(c - a))

    cross = (
        (b[0] - a[0]) * (c[1] - a[1])
        - (b[1] - a[1]) * (c[0] - a[0])
    )

    return 2.0 * cross / max(ab * bc * ac, 1e-8)


def _optimize_racing_line_dp(
    centerline: np.ndarray,
    raster: RasterWorld,
    corridor: np.ndarray,
    wall_clearance_map: np.ndarray,
    obstacle_clearance_map: np.ndarray,
    wall_clearance: float,
    obstacle_clearance: float,
    *,
    lateral_samples: int = 17,
    max_lateral_step: float = 0.30,
    smoothness_weight: float = 10.0,
    max_speed: float = 1.0,
    planning_lateral_accel: float = 3.0,
    planning_yaw_rate: float = 1.55,
    start_hint: np.ndarray | None = None,
) -> tuple[np.ndarray, np.ndarray]:
    """
    Global racing-line optimizer over the whole track width.

    Each station has multiple lateral candidates spanning the usable track.
    A second-order dynamic program chooses a CLOSED route that minimizes an
    approximate lap-time cost while strongly penalizing abrupt lateral changes.

    This naturally produces outside-apex-outside / outside-inside-outside
    behavior instead of following the centerline.

    Obstacles are not handled as a separate "follow the gap" layer: candidate
    points and transitions are checked against the same full collision mask, so
    the optimizer chooses the faster side of every static obstacle.
    """
    centerline = np.asarray(centerline, dtype=np.float64)
    n = len(centerline)

    if n < 20:
        raise RuntimeError('Reference centerline is too short.')

    if lateral_samples < 7 or lateral_samples % 2 == 0:
        raise ValueError('lateral_samples must be an odd integer >= 7.')

    wall_walkable = (
        corridor
        & (wall_clearance_map >= wall_clearance)
    )

    full_walkable = (
        wall_walkable
        & (obstacle_clearance_map >= obstacle_clearance)
    )

    if not np.any(full_walkable):
        raise RuntimeError('No drivable area remains after applying clearances.')

    # Anchor the cyclic DP on the straightest centerline station.  The first
    # two points are held near the reference only at this seam; choosing a
    # straight makes the constraint effectively free in lap-time terms.
    center_kappa = np.abs(path_curvature(centerline))

    # Anchor the center-constrained seam near the localized start when it
    # belongs to the track. Keep the historical simulator hint for other callers.
    if start_hint is None:
        start_hint = np.array([0., 1.])
    hint_d2 = np.sum(
        (centerline - start_hint) ** 2,
        axis=1,
    )
    hint_index = int(np.argmin(hint_d2))

    if float(hint_d2[hint_index]) <= 4.0:
        seam = hint_index
    else:
        seam = int(np.argmin(center_kappa))

    centerline = np.roll(
        centerline,
        -seam,
        axis=0,
    )

    normals = _centerline_normals(centerline)

    left = np.zeros(n, dtype=np.float64)
    right = np.zeros(n, dtype=np.float64)

    for i in range(n):
        left[i] = _ray_free_distance(
            centerline[i],
            normals[i],
            +1.0,
            raster,
            wall_walkable,
        )
        right[i] = _ray_free_distance(
            centerline[i],
            normals[i],
            -1.0,
            raster,
            wall_walkable,
        )

    # Stay one small raster margin inside the exact ray hit.
    left = np.maximum(0.0, left - 0.02)
    right = np.maximum(0.0, right - 0.02)

    fractions = np.linspace(
        -1.0,
        1.0,
        lateral_samples,
    )

    offsets = np.empty(
        (n, lateral_samples),
        dtype=np.float64,
    )
    points = np.empty(
        (n, lateral_samples, 2),
        dtype=np.float64,
    )
    feasible = np.zeros(
        (n, lateral_samples),
        dtype=bool,
    )

    for i in range(n):
        for j, fraction in enumerate(fractions):
            if fraction >= 0.0:
                offset = fraction * left[i]
            else:
                offset = fraction * right[i]

            point = (
                centerline[i]
                + offset * normals[i]
            )

            offsets[i, j] = offset
            points[i, j] = point
            feasible[i, j] = point_is_free(
                point,
                raster,
                full_walkable,
            )

    def closest_to_center(index: int) -> int:
        valid = np.flatnonzero(feasible[index])

        if len(valid) == 0:
            raise RuntimeError(
                f'No feasible lateral racing-line samples at station {index}.'
            )

        return int(
            valid[
                np.argmin(
                    np.abs(offsets[index, valid])
                )
            ]
        )

    start_0 = closest_to_center(0)
    start_1 = closest_to_center(1)

    # Precompute collision-free transitions between adjacent stations.
    transition = np.zeros(
        (n, lateral_samples, lateral_samples),
        dtype=bool,
    )

    for i in range(n):
        nxt_i = (i + 1) % n

        tangent = (
            centerline[(i + 1) % n]
            - centerline[(i - 1) % n]
        )
        tangent /= max(
            float(np.linalg.norm(tangent)),
            1e-9,
        )

        valid_a = np.flatnonzero(feasible[i])
        valid_b = np.flatnonzero(feasible[nxt_i])

        for a in valid_a:
            for b in valid_b:
                if (
                    abs(
                        offsets[nxt_i, b]
                        - offsets[i, a]
                    )
                    > max_lateral_step
                ):
                    continue

                segment = (
                    points[nxt_i, b]
                    - points[i, a]
                )

                # Reject transitions that reverse longitudinal progress.
                if float(np.dot(segment, tangent)) < -0.03:
                    continue

                if segment_is_free(
                    points[i, a],
                    points[nxt_i, b],
                    raster,
                    full_walkable,
                ):
                    transition[i, a, b] = True

    if not transition[0, start_0, start_1]:
        # If the exact center-center seam is unavailable, pick the safest
        # feasible second point connected to the center-ish first point.
        possible = np.flatnonzero(
            transition[0, start_0]
        )

        if len(possible) == 0:
            raise RuntimeError(
                'Could not initialize the closed racing-line DP.'
            )

        start_1 = int(
            possible[
                np.argmin(
                    np.abs(
                        offsets[1, possible]
                        - offsets[0, start_0]
                    )
                )
            ]
        )

    inf = 1e30

    # DP state = lateral choice at i-1 and i.
    cost = np.full(
        (lateral_samples, lateral_samples),
        inf,
        dtype=np.float64,
    )
    parent = np.full(
        (n, lateral_samples, lateral_samples),
        -1,
        dtype=np.int16,
    )

    cost[start_0, start_1] = 0.0

    current, following = np.indices((lateral_samples, lateral_samples))
    for i in range(1, n - 1):
        # Costs are indexed by (previous, current, next) lateral samples.
        # Reduce over the previous sample; argmin preserves the old tie order.
        incoming = points[i][None, :, None, :] - points[i-1][:, None, None, :]
        outgoing = points[i+1][None, None, :, :] - points[i][None, :, None, :]
        length = np.linalg.norm(outgoing, axis=-1)
        denominator = (np.linalg.norm(incoming, axis=-1) * length
                       * np.linalg.norm(incoming + outgoing, axis=-1))
        cross = incoming[..., 0] * outgoing[..., 1] - incoming[..., 1] * outgoing[..., 0]
        curvature = 2.0 * np.abs(cross) / np.maximum(denominator, 1e-8)
        kappa = np.maximum(curvature, 1e-4)
        speed = np.minimum(max_speed, np.minimum(np.sqrt(planning_lateral_accel / kappa),
                                                 planning_yaw_rate / kappa))
        lateral_dd = (offsets[i+1][None, None, :] - 2.0 * offsets[i][None, :, None]
                      + offsets[i-1][:, None, None])
        costs = (cost[:, :, None] + length / np.maximum(speed, .10)
                 + smoothness_weight * lateral_dd**2 + .002 * curvature**2)
        valid = (cost[:, :, None] < inf * .5) & transition[i][None, :, :]
        costs = np.where(valid, costs, inf)
        predecessors = np.argmin(costs, axis=0)
        cost = costs[predecessors, current, following]
        reachable = cost < inf * .5
        if not reachable.any():
            raise RuntimeError(f'Racing-line DP became disconnected at station {i}.')
        parent[i+1] = np.where(reachable, predecessors, -1)

    best_cost = inf
    best_prev = -1
    best_last = -1

    for prev_j in range(lateral_samples):
        for last_j in range(lateral_samples):
            base_cost = cost[prev_j, last_j]

            if base_cost >= inf * 0.5:
                continue

            if not transition[
                n - 1,
                last_j,
                start_0,
            ]:
                continue

            k_last = abs(
                _curvature_three(
                    points[n - 2, prev_j],
                    points[n - 1, last_j],
                    points[0, start_0],
                )
            )
            k_seam = abs(
                _curvature_three(
                    points[n - 1, last_j],
                    points[0, start_0],
                    points[1, start_1],
                )
            )

            local_speed = min(
                max_speed,
                math.sqrt(
                    planning_lateral_accel
                    / max(k_last, 1e-4)
                ),
                planning_yaw_rate
                / max(k_last, 1e-4),
            )

            closure_length = float(
                np.linalg.norm(
                    points[0, start_0]
                    - points[n - 1, last_j]
                )
            )

            lateral_dd = (
                offsets[0, start_0]
                - 2.0 * offsets[n - 1, last_j]
                + offsets[n - 2, prev_j]
            )

            total = (
                base_cost
                + closure_length
                / max(local_speed, 0.10)
                + smoothness_weight
                * lateral_dd
                * lateral_dd
                + 0.002
                * (
                    k_last * k_last
                    + k_seam * k_seam
                )
            )

            if total < best_cost:
                best_cost = total
                best_prev = prev_j
                best_last = last_j

    if best_prev < 0:
        raise RuntimeError(
            'Could not close the optimized racing line.'
        )

    choices = np.full(
        n,
        -1,
        dtype=np.int32,
    )
    choices[0] = start_0
    choices[1] = start_1
    choices[n - 2] = best_prev
    choices[n - 1] = best_last

    current_prev = best_prev
    current_last = best_last

    for i in range(n - 1, 1, -1):
        earlier = int(
            parent[
                i,
                current_prev,
                current_last,
            ]
        )

        if earlier < 0:
            raise RuntimeError(
                'Racing-line DP backtracking failed.'
            )

        choices[i - 2] = earlier
        current_last = current_prev
        current_prev = earlier

    path = np.asarray(
        [
            points[i, choices[i]]
            for i in range(n)
        ],
        dtype=np.float64,
    )

    if not path_segments_are_free(
        path,
        raster,
        full_walkable,
    ):
        raise RuntimeError(
            'Raw optimized racing line failed collision validation.'
        )

    # Densify for smooth tracking.  The DP already optimized the global line;
    # this stage only removes discretization corners.
    dense = resample_closed(path, 600)

    if path_segments_are_free(
        dense,
        raster,
        full_walkable,
    ):
        path = dense

    path = _smooth_closed_safe(
        path,
        raster,
        full_walkable,
        passes=8,
        lam=0.18,
    )

    if not path_segments_are_free(
        path,
        raster,
        full_walkable,
    ):
        raise RuntimeError(
            'Final optimized racing line failed collision validation.'
        )

    return path, full_walkable



def _speed_profile(
    path: np.ndarray,
    max_speed: float,
    max_lateral_accel: float,
    max_accel: float,
    max_brake: float,
    max_yaw_rate: float,
) -> tuple[np.ndarray, np.ndarray, float]:
    curvature = path_curvature(path)
    abs_kappa = np.abs(curvature)

    # Preview tight bends by roughly +/- 0.25 m.  This makes braking begin before
    # the bend without slowing the rest of the lap.
    preview = abs_kappa.copy()
    for shift in range(-3, 4):
        preview = np.maximum(preview, np.roll(abs_kappa, shift))

    curve_limit = np.sqrt(
        max_lateral_accel / np.maximum(preview, 1e-4)
    )
    yaw_limit = max_yaw_rate / np.maximum(preview, 1e-4)

    speed = np.minimum(max_speed, np.minimum(curve_limit, yaw_limit))
    speed = np.minimum(max_speed, np.maximum(speed, 0.18))

    n = len(path)
    ds = np.array(
        [
            float(np.linalg.norm(path[(i + 1) % n] - path[i]))
            for i in range(n)
        ],
        dtype=np.float64,
    )

    # Closed-loop acceleration/braking consistency.  A few passes are enough at
    # this path density.
    for _ in range(4):
        for i in range(n):
            j = (i + 1) % n
            reachable = math.sqrt(
                max(0.0, speed[i] * speed[i] + 2.0 * max_accel * ds[i])
            )
            speed[j] = min(speed[j], reachable)

        for i in range(n - 1, -1, -1):
            j = (i + 1) % n
            reachable = math.sqrt(
                max(0.0, speed[j] * speed[j] + 2.0 * max_brake * ds[i])
            )
            speed[i] = min(speed[i], reachable)

    lap_time = float(np.sum(2.0 * ds / np.maximum(speed + np.roll(speed, -1), .01)))
    return speed, curvature, lap_time



def _closed_path_length(path: np.ndarray) -> float:
    path = np.asarray(path, dtype=np.float64)
    if len(path) < 2:
        return 0.0
    return float(
        np.sum(
            np.linalg.norm(
                np.roll(path, -1, axis=0) - path,
                axis=1,
            )
        )
    )


def _resample_closed_spacing(
    path: np.ndarray,
    spacing: float,
) -> np.ndarray:
    path = np.asarray(path, dtype=np.float64)
    length = _closed_path_length(path)
    count = max(
        len(path),
        int(math.ceil(length / max(0.01, spacing))),
    )
    return resample_closed(path, count)


def _vehicle_tracking_envelope_is_free(
    path: np.ndarray,
    raster: RasterWorld,
    corridor: np.ndarray,
    *,
    half_length: float = 0.161,
    half_width: float = 0.110,
    longitudinal_margin: float = 0.015,
    lateral_tracking_margin: float = 0.030,
    path_spacing: float = 0.020,
) -> tuple[bool, int]:
    """
    Validate the WHOLE trajectory with the vehicle body plus tracking reserve.

    This is deliberately stricter than checking only the path center.  The
    lateral reserve approximates small controller tracking error, so a line is
    rejected before it can become one of the "barely fits on paper" routes that
    clipped the first obstacle / outside wall in the simulator.
    """
    dense = _resample_closed_spacing(
        path,
        path_spacing,
    )
    if len(dense) < 3:
        return False, len(dense)

    hx = half_length + longitudinal_margin
    hy = half_width + lateral_tracking_margin

    # Sample the whole rectangle, not only the corners.  Raster cells can be
    # smaller than the vehicle, so interior samples prevent thin wall pieces
    # from slipping through the test.
    sample_step = max(
        0.014,
        min(0.020, raster.resolution * 0.45),
    )
    xs = np.arange(
        -hx,
        hx + 0.5 * sample_step,
        sample_step,
    )
    ys = np.arange(
        -hy,
        hy + 0.5 * sample_step,
        sample_step,
    )
    xx, yy = np.meshgrid(xs, ys)
    local = np.column_stack([
        xx.ravel(),
        yy.ravel(),
    ])

    occupied = raster.full_grid > 0
    bad = 0
    n = len(dense)

    for i, center in enumerate(dense):
        tangent = (
            dense[(i + 1) % n]
            - dense[(i - 1) % n]
        )
        if float(np.linalg.norm(tangent)) < 1e-9:
            bad += 1
            continue

        yaw = math.atan2(
            float(tangent[1]),
            float(tangent[0]),
        )
        c = math.cos(yaw)
        ss = math.sin(yaw)

        world_x = (
            center[0]
            + c * local[:, 0]
            - ss * local[:, 1]
        )
        world_y = (
            center[1]
            + ss * local[:, 0]
            + c * local[:, 1]
        )

        cols = np.floor(
            (world_x - raster.origin_x)
            / raster.resolution
        ).astype(np.int32)
        rows_from_bottom = np.floor(
            (world_y - raster.origin_y)
            / raster.resolution
        ).astype(np.int32)
        rows = (
            raster.height
            - 1
            - rows_from_bottom
        )

        inside = (
            (rows >= 0)
            & (rows < raster.height)
            & (cols >= 0)
            & (cols < raster.width)
        )
        if not np.all(inside):
            bad += 1
            continue

        # The path center must remain in the actual racing corridor.  This also
        # prevents a candidate from "shortcutting" through the free exterior
        # on a map whose outer wall is thin in the raster.
        center_row, center_col = world_to_grid(
            float(center[0]),
            float(center[1]),
            raster,
        )
        if not (
            0 <= center_row < raster.height
            and 0 <= center_col < raster.width
            and bool(corridor[center_row, center_col])
        ):
            bad += 1
            continue

        if bool(
            np.any(
                occupied[
                    rows,
                    cols,
                ]
            )
        ):
            bad += 1

    return bad == 0, bad


def _candidate_is_dynamically_trackable(
    curvature: np.ndarray,
    speed: np.ndarray,
    max_yaw_rate: float,
    *,
    hard_curvature_limit: float = 2.15,
    yaw_reserve_fraction: float = 0.91,
) -> tuple[bool, str]:
    max_kappa = float(
        np.max(
            np.abs(curvature)
        )
    )
    if max_kappa > hard_curvature_limit:
        return (
            False,
            f'curvature {max_kappa:.2f} > '
            f'{hard_curvature_limit:.2f} 1/m',
        )

    used_yaw = np.abs(curvature) * speed
    allowed = yaw_reserve_fraction * max_yaw_rate
    max_used = float(np.max(used_yaw))

    if max_used > allowed + 1e-6:
        return (
            False,
            f'yaw demand {max_used:.2f} > '
            f'{allowed:.2f} rad/s reserve limit',
        )

    return True, 'ok'


def _plan_candidate(
    name: str,
    centerline: np.ndarray,
    raster: RasterWorld,
    corridor: np.ndarray,
    wall_clearance_map: np.ndarray,
    obstacle_clearance_map: np.ndarray,
    *,
    wall_clearance: float,
    obstacle_clearance: float,
    lateral_samples: int,
    max_lateral_step: float,
    smoothness_weight: float,
    max_speed: float,
    max_lateral_accel: float,
    max_accel: float,
    max_brake: float,
    planning_yaw_rate: float,
    speed_yaw_rate: float,
    start_hint: np.ndarray | None = None,
) -> tuple[np.ndarray, np.ndarray, np.ndarray, float, np.ndarray]:
    path, walkable = _optimize_racing_line_dp(
        centerline,
        raster,
        corridor,
        wall_clearance_map,
        obstacle_clearance_map,
        wall_clearance,
        obstacle_clearance,
        lateral_samples=lateral_samples,
        max_lateral_step=max_lateral_step,
        smoothness_weight=smoothness_weight,
        max_speed=max_speed,
        planning_lateral_accel=max_lateral_accel,
        planning_yaw_rate=planning_yaw_rate,
        start_hint=start_hint,
    )

    speed, curvature, lap_time = _speed_profile(
        path,
        max_speed=max_speed,
        max_lateral_accel=max_lateral_accel,
        max_accel=max_accel,
        max_brake=max_brake,
        max_yaw_rate=speed_yaw_rate,
    )

    return (
        path,
        speed,
        curvature,
        lap_time,
        walkable,
    )


def _fastest_valid_global_line(
    centerline: np.ndarray,
    raster: RasterWorld,
    corridor: np.ndarray,
    wall_clearance_map: np.ndarray,
    obstacle_clearance_map: np.ndarray,
    *,
    base_wall_clearance: float,
    base_obstacle_clearance: float,
    max_speed: float,
    max_lateral_accel: float,
    max_accel: float,
    max_brake: float,
    max_yaw_rate: float,
    start_hint: np.ndarray | None = None,
    wall_clearance_floor: float = 0.,
) -> tuple[
    np.ndarray,
    np.ndarray,
    np.ndarray,
    float,
    np.ndarray,
    list[str],
]:
    """
    Compute several WHOLE-LAP racing lines and select the fastest line that
    passes both body-envelope and dynamic tracking validation.

    Why this is more robust than V7.5.7/V7.5.8:
      * no local ad-hoc shortcut splicing;
      * obstacles and following walls are optimized in the same closed-loop DP;
      * every candidate is checked with the complete LIMO body + 3 cm lateral
        tracking reserve;
      * planner uses only ~90% of the controller yaw authority, leaving feedback
        headroom instead of saturating at a corner.
    """
    notes: list[str] = []

    yaw_with_reserve = max(
        0.40,
        0.90 * max_yaw_rate,
    )

    # The first entry is the exact known-good V7.5.2 geometry.  The remaining
    # entries increase lateral resolution / reduce unnecessary smoothing and,
    # where useful, relax only a few mm of center clearance.  The final body
    # validator decides whether those millimeters are really available on the
    # current map.
    configs = [
        {
            'name': 'V7.5.2-STABLE',
            'wall': base_wall_clearance,
            'obs': base_obstacle_clearance,
            'samples': 17,
            'step': 0.30,
            'smooth': 10.0,
            'planning_yaw': max_yaw_rate,
        },
        {
            'name': 'FULL-WIDTH-SMOOTH',
            'wall': base_wall_clearance,
            'obs': base_obstacle_clearance,
            'samples': 21,
            'step': 0.26,
            'smooth': 16.0,
            'planning_yaw': yaw_with_reserve,
        },
        {
            'name': 'BALANCED-TIME',
            'wall': max(0.145, base_wall_clearance - 0.005),
            'obs': max(0.175, base_obstacle_clearance - 0.005),
            'samples': 21,
            'step': 0.26,
            'smooth': 6.0,
            'planning_yaw': yaw_with_reserve,
        },
        {
            'name': 'MEDIUM-ATTACK',
            'wall': max(0.145, base_wall_clearance - 0.010),
            'obs': max(0.170, base_obstacle_clearance - 0.010),
            'samples': 23,
            'step': 0.25,
            'smooth': 8.0,
            'planning_yaw': yaw_with_reserve,
        },
        {
            'name': 'MAX-ATTACK',
            'wall': max(0.140, base_wall_clearance - 0.015),
            'obs': max(0.165, base_obstacle_clearance - 0.015),
            'samples': 25,
            'step': 0.24,
            'smooth': 10.0,
            'planning_yaw': yaw_with_reserve,
        },
    ]

    best = None
    stable = None

    for cfg in configs:
        try:
            (
                path,
                speed,
                curvature,
                lap_time,
                walkable,
            ) = _plan_candidate(
                cfg['name'],
                centerline,
                raster,
                corridor,
                wall_clearance_map,
                obstacle_clearance_map,
                wall_clearance=max(wall_clearance_floor, float(cfg['wall'])),
                obstacle_clearance=float(cfg['obs']),
                lateral_samples=int(cfg['samples']),
                max_lateral_step=float(cfg['step']),
                smoothness_weight=float(cfg['smooth']),
                max_speed=max_speed,
                max_lateral_accel=max_lateral_accel,
                max_accel=max_accel,
                max_brake=max_brake,
                planning_yaw_rate=float(cfg['planning_yaw']),
                speed_yaw_rate=yaw_with_reserve,
                start_hint=start_hint,
            )
        except Exception as exc:
            notes.append(
                f'{cfg["name"]}: REJECT planner error: {exc}'
            )
            continue

        body_ok, bad_samples = _vehicle_tracking_envelope_is_free(
            path,
            raster,
            corridor,
        )

        dynamics_ok, dynamic_reason = _candidate_is_dynamically_trackable(
            curvature,
            speed,
            max_yaw_rate,
        )

        length = _closed_path_length(path)
        min_speed = float(np.min(speed))
        max_kappa = float(np.max(np.abs(curvature)))

        is_stable = cfg['name'] == 'V7.5.2-STABLE'

        if is_stable:
            stable = (
                path,
                speed,
                curvature,
                lap_time,
                walkable,
            )

        if not body_ok:
            notes.append(
                f'{cfg["name"]}: REJECT body/tracking envelope '
                f'({bad_samples} dense samples), '
                f'len={length:.2f}m, est={lap_time:.2f}s'
            )
            continue

        if not dynamics_ok:
            notes.append(
                f'{cfg["name"]}: REJECT {dynamic_reason}, '
                f'len={length:.2f}m, est={lap_time:.2f}s'
            )
            continue

        notes.append(
            f'{cfg["name"]}: VALID len={length:.2f}m, '
            f'est={lap_time:.2f}s, vmin={min_speed:.2f}, '
            f'kmax={max_kappa:.2f} 1/m'
        )

        score = (
            float(lap_time),
            length,
            max_kappa,
        )

        if best is None or score < best[0]:
            best = (
                score,
                cfg['name'],
                path,
                speed,
                curvature,
                lap_time,
                walkable,
            )

    if best is None:
        if stable is None:
            raise RuntimeError(
                'All global racing-line candidates failed.'
            )

        notes.append(
            'No aggressive candidate passed the full validation; '
            'using the known V7.5.2 geometry as fail-safe.'
        )
        return (*stable, notes)

    _, selected_name, path, speed, curvature, lap_time, walkable = best
    notes.append(
        f'CHOSEN={selected_name}: globally fastest validated whole-lap line.'
    )

    return (
        path,
        speed,
        curvature,
        lap_time,
        walkable,
        notes,
    )


def plan_world(
    world_file: str | Path,
    *,
    resolution: float = 0.04,
    wall_clearance: float = 0.17,
    obstacle_clearance: float = 0.20,
    max_speed: float = 1.0,
    max_lateral_accel: float = 3.0,
    max_accel: float = 2.0,
    max_brake: float = 2.8,
    max_yaw_rate: float = 1.55,
    optimize_for_time: bool = True,
) -> PlanResult:
    parser = WorldParser()
    parsed = parser.parse(world_file)

    raster = parser.rasterize(
        parsed,
        resolution=resolution,
        padding=2.0,
    )

    corridor, boundaries = _select_track_corridor(
        raster
    )

    centerline = _pair_boundaries_to_centerline(
        raster,
        boundaries,
        sample_count=240,
    )

    wall_clearance_map = (
        cv2.distanceTransform(
            (raster.structural_grid == 0).astype(np.uint8),
            cv2.DIST_L2,
            5,
        )
        * raster.resolution
    )

    obstacle_only = (
        (raster.full_grid > 0)
        & (raster.structural_grid == 0)
    ).astype(np.uint8)

    if np.any(obstacle_only):
        obstacle_clearance_map = (
            cv2.distanceTransform(
                (obstacle_only == 0).astype(np.uint8),
                cv2.DIST_L2,
                5,
            )
            * raster.resolution
        )
    else:
        obstacle_clearance_map = np.full(
            wall_clearance_map.shape,
            999.0,
            dtype=np.float32,
        )

    notes: list[str] = []

    if optimize_for_time:
        (
            path,
            speed,
            curvature,
            lap_time,
            walkable,
            candidate_notes,
        ) = _fastest_valid_global_line(
            centerline,
            raster,
            corridor,
            wall_clearance_map,
            obstacle_clearance_map,
            base_wall_clearance=wall_clearance,
            base_obstacle_clearance=obstacle_clearance,
            max_speed=max_speed,
            max_lateral_accel=max_lateral_accel,
            max_accel=max_accel,
            max_brake=max_brake,
            max_yaw_rate=max_yaw_rate,
        )
        notes.extend(candidate_notes)
    else:
        # Recovery / explicit safe planning: one conservative global DP only.
        path, walkable = _optimize_racing_line_dp(
            centerline,
            raster,
            corridor,
            wall_clearance_map,
            obstacle_clearance_map,
            wall_clearance,
            obstacle_clearance,
            lateral_samples=17,
            max_lateral_step=0.30,
            smoothness_weight=10.0,
            max_speed=max_speed,
            planning_lateral_accel=3.0,
            # Preserve the known-stable V7.5.2 geometry; the recovery speed
            # profile below is what makes this route conservative.
            planning_yaw_rate=max(1.55, max_yaw_rate),
        )
        speed, curvature, lap_time = _speed_profile(
            path,
            max_speed=max_speed,
            max_lateral_accel=max_lateral_accel,
            max_accel=max_accel,
            max_brake=max_brake,
            max_yaw_rate=max_yaw_rate,
        )
        notes.append(
            'SAFE/RECOVERY mode: single conservative global line.'
        )

    wall_clearances = []
    obstacle_clearances = []

    for x, y in path:
        row, col = world_to_grid(
            float(x),
            float(y),
            raster,
        )

        if (
            0 <= row < raster.height
            and 0 <= col < raster.width
        ):
            wall_clearances.append(
                float(
                    wall_clearance_map[row, col]
                )
            )
            obstacle_clearances.append(
                float(
                    obstacle_clearance_map[row, col]
                )
            )

    wall_min = (
        min(wall_clearances)
        if wall_clearances
        else 0.0
    )
    obstacle_min = (
        min(obstacle_clearances)
        if obstacle_clearances
        else 0.0
    )

    if not path_segments_are_free(
        path,
        raster,
        corridor,
    ):
        raise RuntimeError(
            'V7.6.0 final centerline left the physical racing corridor.'
        )

    obstacle_count = len(parsed.obstacles)

    return PlanResult(
        path=path,
        speed=speed,
        curvature=curvature,
        estimated_lap_time=lap_time,
        wall_clearance_min=wall_min,
        obstacle_clearance_min=obstacle_min,
        obstacle_detours=obstacle_count,
        raster=raster,
        notes=tuple(notes),
    )
