"""ROS-independent wall-clearance biased geometry for closed track paths.

This module does NOT certify vehicle footprint or dynamics. Callers must also
validate their candidate with full-body, collision and curvature checks.
"""
import numpy as np
import cv2


def sample_raster(field, points, raster):
    """Bilinearly sample a raster (row zero is map TOP) in metres."""
    pts = np.asarray(points, dtype=float)
    h, w = field.shape
    c = (pts[:, 0] - raster.origin_x) / raster.resolution
    r = h - 1 - (pts[:, 1] - raster.origin_y) / raster.resolution
    outside = (~np.isfinite(c)) | (~np.isfinite(r)) | (c < 0) | (c > w-1) | (r < 0) | (r > h-1)
    c = np.clip(np.nan_to_num(c), 0, w-1)
    r = np.clip(np.nan_to_num(r), 0, h-1)
    c0 = np.floor(c).astype(int)
    r0 = np.floor(r).astype(int)
    c1 = np.minimum(c0+1, w-1)
    r1 = np.minimum(r0+1, h-1)
    fx = c - c0
    fy = r - r0
    values = ((1-fx)*(1-fy)*field[r0, c0] + fx*(1-fy)*field[r0, c1] +
              (1-fx)*fy*field[r1, c0] + fx*fy*field[r1, c1])
    values[outside] = 0.0
    return values


def clearance_stats(path, clearance, raster):
    """Return (minimum, lower 15th percentile, mean) wall clearance in metres."""
    pts = np.asarray(path, dtype=float)
    # Include segment midpoints as well as vertices, to avoid underestimating
    # danger on long path segments across a raster corner.
    samples = np.vstack((pts, .5*(pts+np.roll(pts, -1, axis=0))))
    values = sample_raster(clearance, samples, raster)
    return float(np.min(values)), float(np.percentile(values, 15)), float(np.mean(values))


def push_to_clearance_center(path, corridor, raster, iterations=5,
                             step=0.035, max_drift=.28):
    """Gently favor the corridor's medial region without reordering waypoints.

    Every proposed point must remain in the mapped corridor. A strict maximum
    lateral displacement prevents gradient climb crossing to another lap branch.
    The result is only a candidate; full validation is mandatory.
    """
    original = np.asarray(path, dtype=float)
    p = original.copy()
    distance = cv2.distanceTransform(corridor.astype(np.uint8), cv2.DIST_L2, 5)
    # Smooth grid discretization; sample gradient in world coordinates.
    smooth = cv2.GaussianBlur(distance.astype(np.float32), (0, 0), 2.0)
    dr, dc = np.gradient(smooth, raster.resolution)
    grad_x = dc
    grad_y = -dr
    for _ in range(max(0, int(iterations))):
        gx = sample_raster(grad_x, p, raster)
        gy = sample_raster(grad_y, p, raster)
        norm = np.hypot(gx, gy)
        unit = np.column_stack((gx, gy)) / np.maximum(norm[:, None], 1e-6)
        proposed = p + step*unit
        # Pull slightly toward a smooth curve, avoiding zigzag between pixels.
        proposed += .12*(.5*(np.roll(p, 1, axis=0)+np.roll(p, -1, axis=0))-p)
        drift = proposed-original
        lengths = np.linalg.norm(drift, axis=1)
        proposed = original + drift*np.minimum(1., max_drift/np.maximum(lengths, 1e-9))[:, None]
        safe = sample_raster(distance, proposed, raster) > 1.5
        p = np.where(safe[:, None], proposed, p)
    return p


def choose_clearance_first(candidates, requested_min=.34, fallback_min=.25):
    """Select among tuples (path, speed, lap_time, stats, note).

    Avoid racing-line shortcuts: clearance dominates lap time. If a mapped
    track is narrow, allow a logged *measured* clearance downgrade rather
    than silently replacing a good centerline by a racing line near a wall.
    """
    eligible = [c for c in candidates if c[3][0] >= requested_min]
    degraded = False
    if not eligible:
        eligible = [c for c in candidates if c[3][0] >= fallback_min]
        degraded = True
    if not eligible:
        raise RuntimeError('No dynamically trackable full-body-safe loop has minimum wall clearance; remap/inspect narrow sections.')
    # Maximize worst-case wall separation, then lower-15%-tile clearance.
    # Small lap-time term only breaks near ties: safety wins over shortcuts.
    selected = max(eligible, key=lambda c: (round(c[3][0], 2), c[3][1], -c[2]))
    return selected, degraded
