"""Atomic, versioned LOCAL route + mode transport for ROS std_msgs/String.

Legacy /live/local_path and /live/local_mode remain for RViz and diagnostics,
but controller commits only a single decoded /live/local_plan message to avoid
receiving a path from one cycle with a mode from another.
"""
import json
import math
import numpy as np

VALID_MODES = {'FOLLOW', 'DETOUR', 'DETOUR_UNSMOOTHED', 'STOP'}


def encode_plan(mode, points, stamp, reason=''):
    if mode not in VALID_MODES:
        raise ValueError('unknown LOCAL mode')
    p = np.asarray(points if points is not None else [], dtype=float)
    if p.size == 0:
        p = np.empty((0, 2), dtype=float)
    if p.ndim != 2 or p.shape[1] != 2 or not np.all(np.isfinite(p)):
        raise ValueError('bad route points')
    if mode != 'STOP' and len(p) < 2:
        raise ValueError('route must have at least two points')
    return json.dumps({'version': 1, 'mode': mode, 'sec': int(stamp[0]),
                       'nanosec': int(stamp[1]), 'points': p.tolist(),
                       'reason': str(reason)[:160]}, separators=(',', ':'), allow_nan=False)


def decode_plan(message):
    data = json.loads(message)
    if not isinstance(data, dict) or data.get('version') != 1:
        raise ValueError('unsupported plan version')
    mode = data.get('mode')
    if mode not in VALID_MODES:
        raise ValueError('unknown LOCAL mode')
    sec, nanosec = data.get('sec'), data.get('nanosec')
    if (type(sec) is not int or type(nanosec) is not int or
            sec < 0 or nanosec < 0 or nanosec >= 1_000_000_000):
        raise ValueError('bad plan stamp')
    p = np.asarray(data.get('points'), dtype=float)
    if p.size == 0:
        p = np.empty((0, 2), dtype=float)
    if p.ndim != 2 or p.shape[1] != 2 or len(p) > 3000 or not np.all(np.isfinite(p)):
        raise ValueError('bad route points')
    if mode != 'STOP' and len(p) < 2:
        raise ValueError('route is empty')
    return mode, p, (sec, nanosec), str(data.get('reason', ''))[:160]
