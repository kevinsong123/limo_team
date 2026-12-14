"""Speed profiles and swept-footprint checks for the LIMO Pro race mode."""

import math

import numpy as np

MAX_SPEED = 1.0
OBSTACLE_SPEED = 0.8
MIN_FORWARD_SPEED = 0.5
APPROACH_DISTANCE = 1.0
AVOID_DISTANCE = 0.5
MAX_CURVATURE = 2.2
ACCELERATION = 0.45
BRAKING = 0.60
LATERAL_ACCELERATION = 0.65
REACTION_TIME = 0.30
FRONT = 0.20
REAR = 0.20
HALF_WIDTH = 0.15
FOOTPRINT_MARGIN = 0.04


def forward_speed(previous, limit, period):
    """Track the permitted speed without publishing a positive command below the minimum."""
    if not math.isfinite(limit) or limit < MIN_FORWARD_SPEED:
        return 0.0
    return min(limit, max(MIN_FORWARD_SPEED, previous + ACCELERATION * period))


def curvature(points, span=2, closed=True):
    """Calculate signed three-point curvature over a short spatial window."""
    points = np.asarray(points, dtype=float)
    if not len(points):
        return np.empty(0)
    indices = np.arange(len(points))
    before = indices - span
    after = indices + span
    if closed:
        before %= len(points)
        after %= len(points)
    else:
        before = np.maximum(0, before)
        after = np.minimum(len(points) - 1, after)
    a, b = points - points[before], points[after] - points
    cross = a[:, 0] * b[:, 1] - a[:, 1] * b[:, 0]
    denominator = np.linalg.norm(a, axis=1) * np.linalg.norm(b, axis=1) * np.linalg.norm(a + b, axis=1)
    return np.divide(2 * cross, denominator, out=np.zeros_like(cross), where=denominator > 1e-8)


def resample_loop(points, step=0.08):
    points = np.asarray(points, dtype=float)
    if len(points) < 3 or not np.isfinite(points).all():
        raise ValueError('경로 좌표는 유한한 점 3개 이상이어야 합니다.')
    points = points[np.r_[True, np.linalg.norm(np.diff(points, axis=0), axis=1) > 1e-8]]
    if np.linalg.norm(points[0] - points[-1]) < 1e-8:
        points = points[:-1]
    if len(points) < 3:
        raise ValueError('닫힌 경로를 만들 수 없습니다.')
    end = np.vstack((points, points[0]))
    lengths = np.linalg.norm(np.diff(end, axis=0), axis=1)
    arc = np.r_[0.0, np.cumsum(lengths)]
    samples = np.linspace(0.0, arc[-1], max(4, math.ceil(arc[-1] / step)), endpoint=False)
    return np.column_stack([np.interp(samples, arc, end[:, coord]) for coord in (0, 1)])


class LapSpeedProfile:
    """Compute a periodic acceleration/braking profile in the selected direction."""

    def __init__(self, points, speed_limit, direction=1):
        points = resample_loop(points)
        self.points = points if direction == 1 else points[::-1].copy()
        self.segments = np.roll(self.points, -1, axis=0) - self.points
        self.lengths = np.linalg.norm(self.segments, axis=1)
        self.distances = np.r_[0.0, np.cumsum(self.lengths)]
        curve = np.abs(curvature(self.points, span=3))
        squared = np.minimum(speed_limit ** 2, LATERAL_ACCELERATION / np.maximum(curve, 1e-8))
        # Propagate from the slowest point to cover both directions across the lap seam.
        first = int(np.argmin(squared))
        n = len(squared)
        for step in range(n):
            i, j = (first - step - 1) % n, (first - step) % n
            squared[i] = min(squared[i], squared[j] + 2 * BRAKING * self.lengths[i])
        for step in range(n):
            i, j = (first + step) % n, (first + step + 1) % n
            squared[j] = min(squared[j], squared[i] + 2 * ACCELERATION * self.lengths[i])
        self.speeds = np.sqrt(squared)

    def lap_seconds(self):
        return float(np.sum(2 * self.lengths / (self.speeds + np.roll(self.speeds, -1))))

    def limit_at(self, x, y, speed):
        offset = np.array([x, y]) - self.points
        fraction = np.clip(np.sum(offset * self.segments, axis=1) / np.maximum(self.lengths ** 2, 1e-8),
                           0.0, 1.0)
        error = np.linalg.norm(offset - self.segments * fraction[:, None], axis=1)
        i = int(np.argmin(error))
        if error[i] > 0.60:
            return 0.0
        position = self.distances[i] + self.lengths[i] * fraction[i]
        preview = REACTION_TIME * max(0.0, speed)
        cyclic_distance = (self.distances[:-1] - position) % self.distances[-1]
        ahead = self.speeds[cyclic_distance <= preview]
        interpolated = (1.0 - fraction[i]) * self.speeds[i] + fraction[i] * self.speeds[(i + 1) % len(self.speeds)]
        return min(float(interpolated), float(ahead.min())) if ahead.size else float(interpolated)


def stopping_distance(speed):
    return speed * REACTION_TIME + speed ** 2 / (2 * BRAKING)


def stopping_speed(distance):
    if math.isinf(distance):
        return math.inf
    if distance <= 0:
        return 0.0
    delay_loss = BRAKING * REACTION_TIME
    return math.sqrt(delay_loss ** 2 + 2 * BRAKING * distance) - delay_loss


def first_contact(points, turn, horizon):
    """Distance along the commanded arc to the first LiDAR point in the footprint."""
    if not len(points):
        return math.inf
    step = 0.025
    distances = np.linspace(0.0, horizon, max(2, math.ceil(horizon / step) + 1))
    yaw = turn * distances
    x = distances if abs(turn) < 1e-7 else np.sin(yaw) / turn
    y = np.zeros_like(distances) if abs(turn) < 1e-7 else (1.0 - np.cos(yaw)) / turn
    dx, dy = points[:, 0] - x[:, None], points[:, 1] - y[:, None]
    cosine, sine = np.cos(yaw[:, None]), np.sin(yaw[:, None])
    forward = cosine * dx + sine * dy
    lateral = -sine * dx + cosine * dy
    # Inflate by half a sample to cover the footprint between sampled poses.
    margin = FOOTPRINT_MARGIN + step
    hit = np.any((forward >= -REAR - margin) & (forward <= FRONT + margin) &
                 (np.abs(lateral) <= HALF_WIDTH + margin), axis=1)
    return max(0.0, float(distances[np.argmax(hit)]) - step) if hit.any() else math.inf


def scan_speed_limit(points, target_speed, turn, measured_speed=0.0, measured_turn=0.0):
    """Respect braking room for both the commanded and the currently measured arc."""
    if not all(map(math.isfinite, (target_speed, turn, measured_speed, measured_turn))):
        return 0.0
    bound = max(0.0, target_speed, measured_speed)
    horizon = stopping_distance(bound) + 0.15
    turn = float(np.clip(turn, -MAX_CURVATURE, MAX_CURVATURE))
    candidates = np.asarray(points, dtype=float).reshape(-1, 2)
    candidates = candidates[np.sum(candidates ** 2, axis=1) <= (horizon + 0.4) ** 2]
    contact = first_contact(candidates, turn, horizon)
    if measured_speed > 0.08:
        measured_turn = float(np.clip(measured_turn, -MAX_CURVATURE, MAX_CURVATURE))
        if (abs(measured_turn - turn) > 0.1 and
                first_contact(candidates, measured_turn, horizon) <= stopping_distance(measured_speed)):
            return 0.0
        if contact <= stopping_distance(measured_speed):
            return 0.0
    return max(0.0, min(target_speed, stopping_speed(contact)))
