"""
racing_core.py - ROS-independent algorithms for LIMO (Ackermann) racing.

  RefPath          closed reference path (raceline) + speed profile, projection
  lookahead_point  geometric look-ahead point selection (circle intersection)
  PurePursuit      pure pursuit + lateral-error PD + speed control -> (v, yaw_rate)
  ObstacleMemory   LiDAR points that are NOT in the static map = obstacles
  LocalPlanner     Frenet lateral-offset candidate planner (obstacle avoidance)

Everything works in the map frame with numpy arrays, so the same code runs in
the ROS2 nodes and in the offline 2D simulator.
"""
import math
import numpy as np


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


# ----------------------------------------------------------------------------
# Reference path
# ----------------------------------------------------------------------------
class RefPath:
    """Closed path. xy: (N,2), v: (N,) target speed (optional)."""

    def __init__(self, xy, v=None, closed=True, resample=0.05):
        xy = np.asarray(xy, float)
        if closed and np.hypot(*(xy[0] - xy[-1])) < 1e-3:
            xy = xy[:-1]
        self.closed = closed
        if v is None:
            v = np.ones(len(xy))
        v = np.asarray(v, float)
        # resample uniformly
        pts = np.r_[xy, xy[:1]] if closed else xy
        vv = np.r_[v, v[:1]] if closed else v
        seg = np.hypot(*np.diff(pts, axis=0).T)
        s = np.r_[0.0, np.cumsum(seg)]
        self.length = s[-1]
        n = max(4, int(self.length / resample))
        sn = np.linspace(0, self.length, n, endpoint=not closed)
        try:  # smooth C2 interpolation (needed for meaningful curvature)
            from scipy.interpolate import CubicSpline
            bc = 'periodic' if closed else 'not-a-knot'
            keep = np.r_[True, np.diff(s) > 1e-6]
            pts_, s_ = pts[keep], s[keep]
            if closed:
                pts_[-1] = pts_[0]
            self.x = CubicSpline(s_, pts_[:, 0], bc_type=bc)(sn)
            self.y = CubicSpline(s_, pts_[:, 1], bc_type=bc)(sn)
        except Exception:
            self.x = np.interp(sn, s, pts[:, 0])
            self.y = np.interp(sn, s, pts[:, 1])
        self.v = np.interp(sn, s, vv)
        self.s = sn
        self.ds = self.length / n if closed else (sn[1] - sn[0])
        self.n = n
        dx = np.gradient(self._wrapped(self.x)) [1:-1] if closed else np.gradient(self.x)
        dy = np.gradient(self._wrapped(self.y))[1:-1] if closed else np.gradient(self.y)
        self.yaw = np.arctan2(dy, dx)
        dyaw = np.gradient(np.unwrap(self._wrapped(self.yaw)))[1:-1] if closed else np.gradient(np.unwrap(self.yaw))
        self.kappa = dyaw / self.ds
        self.nx = -np.sin(self.yaw)   # left normal
        self.ny = np.cos(self.yaw)
        self.xy = np.c_[self.x, self.y]

    def _wrapped(self, a):
        return np.r_[a[-1:], a, a[:1]]

    def idx(self, i):
        return i % self.n if self.closed else min(max(i, 0), self.n - 1)

    def project(self, x, y, hint=None, window=60):
        """closest index (local search around hint if given), lateral offset d (left +)."""
        if hint is None:
            i = int(np.argmin((self.x - x) ** 2 + (self.y - y) ** 2))
        else:
            ids = np.array([self.idx(hint + k) for k in range(-window // 3, window)])
            i = int(ids[np.argmin((self.x[ids] - x) ** 2 + (self.y[ids] - y) ** 2)])
            # lost? fall back to global search
            if (self.x[i] - x) ** 2 + (self.y[i] - y) ** 2 > 1.0:
                i = int(np.argmin((self.x - x) ** 2 + (self.y - y) ** 2))
        d = (x - self.x[i]) * self.nx[i] + (y - self.y[i]) * self.ny[i]
        return i, d

    def interp_at(self, s):
        """position/yaw/normal at arc length s (array ok)."""
        s = np.asarray(s, float)
        if self.closed:
            s = np.mod(s, self.length)
        f = s / self.ds
        i0 = np.floor(f).astype(int)
        t = f - i0
        i0 = np.array([self.idx(k) for k in np.atleast_1d(i0)]).reshape(i0.shape)
        i1 = np.array([self.idx(k + 1) for k in np.atleast_1d(i0)]).reshape(i0.shape)
        x = self.x[i0] * (1 - t) + self.x[i1] * t
        y = self.y[i0] * (1 - t) + self.y[i1] * t
        return x, y, self.yaw[i0], self.nx[i0], self.ny[i0]


def speed_profile(xy, v_max=1.0, a_lat=2.0, a_acc=1.0, a_dec=1.5, v_min=0.4, closed=True):
    """Curvature-limited speed profile with forward/backward accel passes."""
    p = RefPath(xy, closed=closed, resample=0.05)
    k = np.abs(p.kappa)
    k = np.convolve(np.r_[k[-10:], k, k[:10]], np.ones(21) / 21, 'same')[10:-10]
    v = np.minimum(v_max, np.sqrt(a_lat / np.maximum(k, 1e-6)))
    v = np.maximum(v, v_min)
    for _ in range(2):
        for i in range(1, 2 * p.n):  # forward (accel)
            a, b = (i - 1) % p.n, i % p.n
            v[b] = min(v[b], math.sqrt(v[a] ** 2 + 2 * a_acc * p.ds))
        for i in range(2 * p.n, 0, -1):  # backward (decel)
            a, b = i % p.n, (i - 1) % p.n
            v[b] = min(v[b], math.sqrt(v[a] ** 2 + 2 * a_dec * p.ds))
    return p.xy, v


# ----------------------------------------------------------------------------
# Look-ahead (geometric point selection)
# ----------------------------------------------------------------------------
def lookahead_distance(v, ld_min=0.45, ld_max=1.2, k_v=0.6, lat_err=0.0, k_lat=0.0):
    ld = ld_min + k_v * max(v, 0.0) - k_lat * abs(lat_err)
    return float(np.clip(ld, ld_min, ld_max))


def lookahead_point(path_xy, start_idx, px, py, ld, closed=True, max_pts=None):
    """First point along the path (from start_idx forward) whose distance from
    (px,py) crosses ld; linear interpolation on the crossing segment."""
    n = len(path_xy)
    max_pts = max_pts or n
    prev = None
    for k in range(max_pts):
        i = (start_idx + k) % n if closed else min(start_idx + k, n - 1)
        d = math.hypot(path_xy[i, 0] - px, path_xy[i, 1] - py)
        if d >= ld:
            if prev is None:
                return path_xy[i].copy(), i
            j, dj = prev
            t = (ld - dj) / max(d - dj, 1e-9)
            return path_xy[j] + t * (path_xy[i] - path_xy[j]), i
        prev = (i, d)
        if not closed and i == n - 1:
            break
    return path_xy[prev[0]].copy(), prev[0]


# ----------------------------------------------------------------------------
# Pure pursuit controller (+ PD on lateral error, + speed PI)
# ----------------------------------------------------------------------------
class PurePursuit:
    def __init__(self, wheelbase=0.24, rear_offset=0.12, max_steer=0.42,
                 kp_lat=0.0, kd_lat=0.0, ki_v=0.0, kp_v=0.0):
        self.L = wheelbase
        self.rear_offset = rear_offset     # base_link -> rear axle distance
        self.max_steer = max_steer
        self.kp_lat, self.kd_lat = kp_lat, kd_lat
        self.kp_v, self.ki_v = kp_v, ki_v
        self._prev_e = None
        self._iv = 0.0

    def rear_axle(self, x, y, yaw):
        return x - self.rear_offset * math.cos(yaw), y - self.rear_offset * math.sin(yaw)

    def curvature(self, x, y, yaw, target, lat_err=0.0, dt=0.05):
        rx, ry = self.rear_axle(x, y, yaw)
        dx, dy = target[0] - rx, target[1] - ry
        ly = -math.sin(yaw) * dx + math.cos(yaw) * dy
        ld2 = max(dx * dx + dy * dy, 1e-4)
        k = 2.0 * ly / ld2
        # PD on lateral error (lat_err: + = car left of path -> steer right)
        if self.kp_lat or self.kd_lat:
            de = 0.0 if self._prev_e is None else (lat_err - self._prev_e) / dt
            k += -self.kp_lat * lat_err - self.kd_lat * de
            self._prev_e = lat_err
        kmax = math.tan(self.max_steer) / self.L
        return float(np.clip(k, -kmax, kmax))

    def speed(self, v_target, v_meas=None, dt=0.05):
        if v_meas is None or (self.kp_v == 0 and self.ki_v == 0):
            return v_target
        e = v_target - v_meas
        self._iv = float(np.clip(self._iv + e * dt, -0.3, 0.3))
        return v_target + self.kp_v * e + self.ki_v * self._iv


# ----------------------------------------------------------------------------
# Obstacle detection: LiDAR points not explained by the static map
# ----------------------------------------------------------------------------
def distance_to_occupied(occ):
    """Euclidean distance (cells) from every cell to the nearest occupied cell.
    Uses OpenCV if present, else SciPy, else a slow numpy fallback."""
    try:
        import cv2
        free = (~occ).astype(np.uint8)
        return cv2.distanceTransform(free, cv2.DIST_L2, 5).astype(float)
    except ImportError:
        pass
    try:
        from scipy import ndimage as nd
        return nd.distance_transform_edt(~occ)
    except ImportError:
        pass
    ii, jj = np.nonzero(occ)
    d = np.full(occ.shape, 1e3)
    if len(ii) == 0:
        return d
    gi, gj = np.mgrid[0:occ.shape[0], 0:occ.shape[1]]
    for a in range(0, len(ii), 2000):
        di = gi[..., None] - ii[None, None, a:a + 2000]
        dj = gj[..., None] - jj[None, None, a:a + 2000]
        d = np.minimum(d, np.sqrt(di * di + dj * dj).min(axis=2))
    return d


class StaticMap:
    def __init__(self, occ, res, ox, oy, free=None):
        """occ: bool grid (row = y index, origin at (ox,oy)). free: known-free cells (optional)."""
        self.occ = occ.astype(bool)
        self.free = None if free is None else free.astype(bool)
        self.res, self.ox, self.oy = res, ox, oy
        self.h, self.w = occ.shape
        self.dist = distance_to_occupied(self.occ) * res   # m to nearest wall
        ii, jj = np.nonzero(self.occ)
        self.wall_pts = np.c_[ox + (jj + 0.5) * res, oy + (ii + 0.5) * res]

    def dist_at(self, x, y):
        j = np.clip(((np.asarray(x) - self.ox) / self.res).astype(int), 0, self.w - 1)
        i = np.clip(((np.asarray(y) - self.oy) / self.res).astype(int), 0, self.h - 1)
        return self.dist[i, j]

    def is_free(self, x, y):
        """True where the map says 'known free' (inside the track). No free grid -> not occupied."""
        j = np.clip(((np.asarray(x) - self.ox) / self.res).astype(int), 0, self.w - 1)
        i = np.clip(((np.asarray(y) - self.oy) / self.res).astype(int), 0, self.h - 1)
        if self.free is None:
            return ~self.occ[i, j]
        return self.free[i, j]

    def surface_dist(self, x, y):
        """bilinear distance [m] from (x,y) to the nearest wall surface."""
        fx = (np.asarray(x) - self.ox) / self.res - 0.5
        fy = (np.asarray(y) - self.oy) / self.res - 0.5
        j0 = np.clip(np.floor(fx).astype(int), 0, self.w - 2)
        i0 = np.clip(np.floor(fy).astype(int), 0, self.h - 2)
        tx = np.clip(fx - j0, 0, 1); ty = np.clip(fy - i0, 0, 1)
        D = self.dist
        d = (D[i0, j0] * (1 - tx) * (1 - ty) + D[i0, j0 + 1] * tx * (1 - ty)
             + D[i0 + 1, j0] * (1 - tx) * ty + D[i0 + 1, j0 + 1] * tx * ty)
        return d - 0.5 * self.res

    def walls_near(self, x, y, r):
        m = (np.abs(self.wall_pts[:, 0] - x) < r) & (np.abs(self.wall_pts[:, 1] - y) < r)
        return self.wall_pts[m]


class ObstacleMemory:
    """Keeps obstacle points (map frame) from the last `keep_time` seconds."""

    def __init__(self, static_map, wall_margin=0.33, keep_time=1.2, min_range=0.15, max_range=4.0):
        self.map = static_map
        self.wall_margin = wall_margin
        self.keep_time = keep_time
        self.min_range, self.max_range = min_range, max_range
        self.buf = []  # (t, pts)

    def add_scan(self, t, ranges, angles, laser_pose):
        lx, ly, lyaw = laser_pose
        r = np.asarray(ranges, float)
        a = np.asarray(angles, float)
        ok = np.isfinite(r) & (r > self.min_range) & (r < self.max_range)
        r, a = r[ok], a[ok]
        px = lx + r * np.cos(lyaw + a)
        py = ly + r * np.sin(lyaw + a)
        # obstacle = inside the track (known-free map cell) AND away from mapped walls.
        # Points seen through gaps in a wall land outside the track (unknown cells) -> ignored.
        far = (self.map.dist_at(px, py) > self.wall_margin) & self.map.is_free(px, py)
        pts = np.c_[px[far], py[far]]
        # drop isolated single points (noise): need a neighbour within 8 cm
        if len(pts) > 1:
            d = np.hypot(pts[:, None, 0] - pts[None, :, 0], pts[:, None, 1] - pts[None, :, 1])
            np.fill_diagonal(d, 1e9)
            pts = pts[(d < 0.08).sum(axis=1) >= 2]  # need >=2 neighbours: drop noise / stray wall hits
        self.buf.append((t, pts))
        self.buf = [(tt, p) for tt, p in self.buf if t - tt <= self.keep_time]
        return pts

    def points(self):
        if not self.buf:
            return np.zeros((0, 2))
        return np.vstack([p for _, p in self.buf])


# ----------------------------------------------------------------------------
# Local planner: lateral-offset candidates on the reference path
# ----------------------------------------------------------------------------
class LocalPlanner:
    def __init__(self, ref: RefPath, static_map: StaticMap = None,
                 half_length=0.17, half_width=0.155, base_to_center=0.0,
                 offsets=np.arange(-0.80, 0.801, 0.05), trans_lengths=(0.8, 1.2, 1.7), holds=(None, 0.4, 0.9), rejoin_len=1.2,
                 horizon=3.0, step=0.1, kappa_max=1.65, hard_margin=0.02, wall_margin=0.03,
                 want_clear=0.15, w_offset=1.0, w_clear=40.0, w_change=0.6, w_trans=0.15,
                 v_max=1.0, v_tight=0.55, tight_clear=0.08):
        self.ref = ref
        self.map = static_map
        self.hl, self.hw = half_length, half_width
        self.circ_r_long = half_length / 3.0          # 3 circles cover the rectangle
        self.circ_r = math.hypot(half_width, half_length / 3.0)
        self.c_off = base_to_center
        self.offsets = np.asarray(offsets)
        self.trans_lengths = trans_lengths
        self.holds, self.rejoin_len = holds, rejoin_len
        self.horizon, self.step = horizon, step
        self.kappa_max = kappa_max
        self.hard_margin = hard_margin
        self.wall_hard_margin = wall_margin
        self.squeeze, self.v_squeeze = 0.04, 0.3
        self.map_trust_slack = 0.25  # with live LiDAR walls, the map wall only blocks if >0.25 m inside
        self.want_clear = want_clear
        self.w_offset, self.w_clear, self.w_change, self.w_trans = w_offset, w_clear, w_change, w_trans
        self.v_max, self.v_tight, self.tight_clear = v_max, v_tight, tight_clear
        self.prev_offset = 0.0
        self.hint = None
        self.last = None  # debug info
        # side lock: when an obstacle shows up, pick the side with more free space ONCE and keep it
        # until the obstacle is gone (no left/right flip-flop of the wheels while re-planning)
        self.side = 0              # +1 = pass on the left (positive offset), -1 = right, 0 = free
        self.side_widths = (0.0, 0.0)
        self.no_obs_count = 0
        self.side_release = 8      # plans without obstacles before the lock is released
        self.side_penalty = 50.0

    def reset_side(self):
        self.side = 0
        self.no_obs_count = 0

    # -- candidate generation (Frenet -> xy) --
    def _candidates(self, s0, d0, dd0):
        """lateral-offset profiles d(s) in the raceline Frenet frame:
        d0 -> dt over Lt (cubic Hermite, matches current heading), then either
        hold dt, or hold for `hold` metres and blend back to 0 (rejoin raceline)."""
        ss = np.arange(0.0, self.horizon + 1e-9, self.step)
        px, py, pyaw, nx, ny = self.ref.interp_at(s0 + ss)

        def smooth(u):
            u = np.clip(u, 0, 1)
            return 3 * u ** 2 - 2 * u ** 3

        cands = []
        for Lt in self.trans_lengths:
            u = np.clip(ss / Lt, 0, 1)
            h00 = 2 * u ** 3 - 3 * u ** 2 + 1
            h10 = u ** 3 - 2 * u ** 2 + u
            h01 = -2 * u ** 3 + 3 * u ** 2
            for dt in self.offsets:
                d = h00 * d0 + h10 * Lt * dd0 + h01 * dt
                d[ss >= Lt] = dt
                for hold in self.holds:
                    if hold is None:
                        dd = d
                    else:
                        if abs(dt) < 0.1:
                            continue
                        dd = d * (1 - smooth((ss - Lt - hold) / self.rejoin_len))
                    cands.append((dt, Lt, px + dd * nx, py + dd * ny, hold is not None))
        return cands

    @staticmethod
    def _yaw_kappa(x, y):
        dx, dy = np.gradient(x), np.gradient(y)
        ddx, ddy = np.gradient(dx), np.gradient(dy)
        yaw = np.arctan2(dy, dx)
        k = (dx * ddy - dy * ddx) / np.maximum((dx * dx + dy * dy) ** 1.5, 1e-9)
        return yaw, k

    def _clearance(self, x, y, yaw, pts):
        """min signed distance from footprint rectangle to points along the path.
        returns (min clearance, index of first sample with clearance<hard_margin or -1)"""
        if len(pts) == 0:
            return np.full(len(x), 9.0)
        cx = x + self.c_off * np.cos(yaw)
        cy = y + self.c_off * np.sin(yaw)
        dx = pts[None, :, 0] - cx[:, None]
        dy = pts[None, :, 1] - cy[:, None]
        c, s = np.cos(yaw)[:, None], np.sin(yaw)[:, None]
        lx = np.abs(c * dx + s * dy) - self.hl
        ly = np.abs(-s * dx + c * dy) - self.hw
        outside = np.hypot(np.maximum(lx, 0), np.maximum(ly, 0))
        inside = np.minimum(np.maximum(lx, ly), 0)
        return (outside + inside).min(axis=1)  # per sample

    def plan(self, x, y, yaw, v, obstacle_pts, live_pts=None):
        i, d0 = self.ref.project(x, y, self.hint)
        self.hint = i
        s0 = self.ref.s[i]
        dyaw = wrap(yaw - self.ref.yaw[i])
        dd0 = float(np.clip(math.tan(dyaw), -1.5, 1.5))
        R = self.horizon + 0.5
        pts = np.asarray(obstacle_pts, float).reshape(-1, 2)
        if len(pts):
            pts = pts[np.hypot(pts[:, 0] - x, pts[:, 1] - y) < R]
        if len(pts):
            # ignore obstacles already behind the rear bumper: once passed, they must not block the
            # rejoin path (that made the planner flip sides right after passing an obstacle)
            fwd = (pts[:, 0] - x) * math.cos(yaw) + (pts[:, 1] - y) * math.sin(yaw)
            pts = pts[fwd > -(self.hl - self.c_off) + 0.02]
        has_obs = len(pts) > 0
        cands = self._candidates(s0, d0, dd0)
        DT = np.array([c[0] for c in cands]); LT = np.array([c[1] for c in cands])
        X = np.array([c[2] for c in cands]); Y = np.array([c[3] for c in cands])   # (C,S)
        RJ = np.array([c[4] for c in cands])
        dX, dY = np.gradient(X, axis=1), np.gradient(Y, axis=1)
        ddX, ddY = np.gradient(dX, axis=1), np.gradient(dY, axis=1)
        YAW = np.arctan2(dY, dX)
        K = (dX * ddY - dY * ddX) / np.maximum((dX * dX + dY * dY) ** 1.5, 1e-9)
        kmax = np.abs(K[:, 1:-1]).max(axis=1)
        C, S = X.shape
        # footprint = 3 circles along the body (fast, ~1 cm conservative)
        cyw, syw = np.cos(YAW), np.sin(YAW)
        offs = (-self.hl + self.circ_r_long, 0.0, self.hl - self.circ_r_long)
        clr_w = np.full((C, S), 9.0)
        clr_o = np.full((C, S), 9.0)
        if len(pts):
            q = np.unique(np.round(pts / 0.03), axis=0) * 0.03  # 3 cm voxel downsample
            m = ((q[:, 0] > X.min() - 0.5) & (q[:, 0] < X.max() + 0.5)
                 & (q[:, 1] > Y.min() - 0.5) & (q[:, 1] < Y.max() + 0.5))
            pts = q[m]
        live = None
        if live_pts is not None:
            q = np.asarray(live_pts, float).reshape(-1, 2)
            if len(q):
                q = np.unique(np.round(q / 0.03), axis=0) * 0.03
                m = ((q[:, 0] > X.min() - 0.5) & (q[:, 0] < X.max() + 0.5)
                     & (q[:, 1] > Y.min() - 0.5) & (q[:, 1] < Y.max() + 0.5))
                live = q[m]
                # obstacle points are scored separately; drop them from the wall set
                if len(pts) and len(live):
                    dd = np.hypot(live[:, None, 0] - pts[None, :, 0], live[:, None, 1] - pts[None, :, 1]).min(1)
                    live = live[dd > 0.05]
        live_map = None
        if live is not None and len(live):
            # rasterise live LiDAR points into a small local grid -> distance field (fast lookup)
            res = 0.02
            gx0, gy0 = X.min() - 0.6, Y.min() - 0.6
            gw = int((X.max() + 0.6 - gx0) / res) + 1
            gh = int((Y.max() + 0.6 - gy0) / res) + 1
            occ = np.zeros((gh, gw), bool)
            jj = ((live[:, 0] - gx0) / res).astype(int)
            ii = ((live[:, 1] - gy0) / res).astype(int)
            ok = (ii >= 0) & (ii < gh) & (jj >= 0) & (jj < gw)
            occ[ii[ok], jj[ok]] = True
            live_map = StaticMap(occ, res, gx0, gy0)
        for o in offs:
            ccx = X + (self.c_off + o) * cyw
            ccy = Y + (self.c_off + o) * syw
            if self.map is not None:
                dmap = self.map.surface_dist(ccx, ccy) - self.circ_r
                if live is not None:
                    dmap = dmap + self.map_trust_slack  # map may be warped: only a coarse guard
                clr_w = np.minimum(clr_w, dmap)
            if live_map is not None:
                clr_w = np.minimum(clr_w, live_map.surface_dist(ccx, ccy) + 0.5 * live_map.res - self.circ_r)
        if len(pts):  # obstacles: exact rectangle footprint (few points, so affordable)
            clr_o = self._clearance(X.ravel(), Y.ravel(), YAW.ravel(), pts).reshape(C, S)
        clr = np.minimum(clr_o, clr_w)
        cmin_o = clr_o.min(axis=1)
        cmin = clr.min(axis=1)
        hitm = (clr_o < self.hard_margin) | (clr_w < self.wall_hard_margin)
        hitm[:, :2] = False  # current pose: can't be changed anymore (avoid flicker from loc. noise)
        first_hit = np.where(hitm.any(axis=1), hitm.argmax(axis=1), S)
        free_len = first_hit * self.step
        cmin = clr.min(axis=1)
        feasible = (first_hit == S) & (kmax <= self.kappa_max)
        cost = (self.w_offset * np.abs(DT)
                + self.w_clear * 10 * np.maximum(0.0, self.want_clear - cmin_o) ** 2
                + self.w_change * np.abs(DT - self.prev_offset)
                + self.w_trans / LT * np.abs(DT - d0)
                - 0.3 * np.abs(DT) * RJ  # rejoining the raceline earlier is better
                # don't flip sides around an obstacle once committed (hysteresis)
                + 3.0 * ((np.abs(self.prev_offset) > 0.1) & (np.abs(DT) > 0.1)
                         & (np.sign(DT) != np.sign(self.prev_offset))))
        # tier 2: nothing fits with the safety margins -> accept paths that still clear by
        # `squeeze` less (sensor/localization noise), but creep through slowly
        tight = np.zeros(C, bool)
        if not feasible.any():
            hit2 = (clr_o < max(self.hard_margin - self.squeeze, 0.005)) | (clr_w < max(self.wall_hard_margin - self.squeeze, 0.005))
            hit2[:, :2] = False
            tight = (~hit2.any(axis=1)) & (kmax <= self.kappa_max)
        # ---- side lock (wider gap) ----
        if has_obs:
            self.no_obs_count = 0
        else:
            self.no_obs_count += 1
            if self.no_obs_count >= self.side_release:
                self.side = 0
        okk = feasible if feasible.any() else tight
        if has_obs and self.side == 0 and okk.any():
            wl = cmin[okk & (DT > 0.05)].max() if (okk & (DT > 0.05)).any() else -1.0
            wr = cmin[okk & (DT < -0.05)].max() if (okk & (DT < -0.05)).any() else -1.0
            if wl > 0 or wr > 0:
                if abs(wl - wr) < 0.03:   # about equal -> the cheaper side (smaller detour)
                    cl = cost[okk & (DT > 0.05)].min() if wl > 0 else np.inf
                    cr = cost[okk & (DT < -0.05)].min() if wr > 0 else np.inf
                    self.side = 1 if cl <= cr else -1
                else:
                    self.side = 1 if wl > wr else -1
                self.side_widths = (float(wl), float(wr))
        if self.side != 0 and okk.any():
            mine = okk & (DT * self.side > 0.05)
            other = okk & (DT * self.side < -0.05)
            if not mine.any() and other.any():
                # our side got closed (closer look / other car) -> move the lock for good, no flip back
                self.side = -self.side
                self.side_widths = self.side_widths[::-1]
        if self.side != 0:
            cost = cost + self.side_penalty * (DT * self.side < -0.05)  # other side only if ours is closed
        if feasible.any() or tight.any():
            ok = feasible if feasible.any() else tight
            cost = np.where(ok, cost, np.inf)
            b = int(np.argmin(cost))
            self.prev_offset = float(DT[b])
            c = cmin_o[b]  # speed limited by obstacle clearance only
            v_lim = float(np.interp(c, [self.hard_margin, self.tight_clear, self.want_clear],
                                    [0.35, self.v_tight, self.v_max]))
            if not feasible.any():
                v_lim = min(v_lim, self.v_squeeze)
            status = 'ok' if feasible.any() else 'tight'
        else:
            key = free_len - 0.01 * np.abs(DT)
            if self.side != 0:
                key = key + 0.3 * (DT * self.side > 0.05)   # blocked: still keep to our side
            b = int(np.argmax(key))
            v_lim = float(np.clip((free_len[b] - 0.35) * 0.8, 0.0, self.v_tight))
            status = 'blocked'
        ref_ids = np.flatnonzero((np.abs(DT) < 1e-6) & ~RJ)
        ref_clear = float(cmin_o[ref_ids].min()) if len(ref_ids) else 9.0
        ref_wall = float(clr_w[ref_ids][:, 2:].min()) if len(ref_ids) else 9.0
        self.last = dict(side=self.side, side_widths=self.side_widths, ref_clear=ref_clear, ref_wall=ref_wall, status=status, offset=float(DT[b]), trans=float(LT[b]), clearance=float(cmin[b]),
                         has_obs=has_obs, free_len=float(free_len[b]), n_ok=int(feasible.sum()),
                         s0=float(s0), d0=float(d0), cands=(X, Y, feasible))
        return np.c_[X[b], Y[b]], v_lim, status


# ----------------------------------------------------------------------------
# Auxiliary LiDAR-only driver (used ONLY when localization is unreliable)
# "disparity extender" flavour of follow-the-gap
# ----------------------------------------------------------------------------
def gap_follow(ranges, angles, half_width=0.16, margin=0.08, max_range=3.0, fov=1.75,
               lookahead=0.8, v_fast=0.45, v_slow=0.25):
    """ranges/angles in the LiDAR frame (x forward). Returns (v, kappa, target_angle)."""
    r = np.asarray(ranges, float).copy()
    a = np.asarray(angles, float)
    r[~np.isfinite(r) | (r < 0.15)] = max_range  # invalid / below sensor min range -> 'free'
    r = np.clip(r, 0.0, max_range)
    m = np.abs(a) <= fov
    r, a = r[m], a[m]
    if len(r) < 3:
        return 0.0, 0.0, 0.0
    ext = r.copy()
    w = half_width + margin
    da = abs(a[1] - a[0]) if len(a) > 1 else 0.01
    for i in range(len(r) - 1):  # disparity extender: grow the near side over the car width
        if abs(r[i + 1] - r[i]) > 0.25:
            near = min(r[i], r[i + 1])
            n = int(math.atan2(w, max(near, 0.05)) / da) + 1
            if r[i] < r[i + 1]:
                ext[i + 1:i + 1 + n] = np.minimum(ext[i + 1:i + 1 + n], near)
            else:
                ext[max(0, i - n + 1):i + 1] = np.minimum(ext[max(0, i - n + 1):i + 1], near)
    score = ext - 0.35 * np.abs(a)  # prefer going straight among equally free directions
    k = int(np.argmax(score))
    th = float(a[k])
    kappa = 2.0 * math.sin(th) / lookahead
    front = r[np.abs(a) < 0.25].min() if np.any(np.abs(a) < 0.25) else max_range
    v = v_fast if front > 1.0 else v_slow
    if front < 0.35:
        v = 0.0
    return v, kappa, th
