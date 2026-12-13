"""ROS-independent global-path backtrack and failed-route memory helpers.

The LIMO rear LiDAR blind zone is NOT eliminated by route history or a map.
"""
import math
from collections import deque
import numpy as np


def wrap(a):
    return (float(a) + math.pi) % (2.0 * math.pi) - math.pi


class Breadcrumbs:
    """Actual successfully traveled map-frame centerline, not planned points."""
    def __init__(self, spacing=0.055, max_points=250, max_gap=.30):
        self.spacing = float(spacing)
        self.max_gap = float(max_gap)
        self.poses = deque(maxlen=int(max_points))

    def reset(self):
        self.poses.clear()

    def add(self, pose, forward_velocity):
        if forward_velocity < 0.07:
            return False
        p = np.asarray(pose, dtype=float).copy()
        if p.shape != (3,) or not np.all(np.isfinite(p)):
            return False
        if self.poses:
            gap = np.linalg.norm(p[:2] - self.poses[-1][:2])
            if gap < self.spacing:
                return False
            if gap > self.max_gap:
                # A localization correction or missing odometry could have
                # skipped an unvisited section of track.
                self.reset()
        self.poses.append(p)
        return True

    def _closest_index(self, xy):
        if not self.poses:
            return None
        pts = list(self.poses)
        # Only consider nearby recent trajectory, not an earlier racing lap.
        left = max(0, len(pts) - 70)
        d = [float(np.linalg.norm(p[:2] - xy)) for p in pts[left:]]
        return left + int(np.argmin(d))

    def previous_target(self, pose, lookback=0.34):
        """Return an earlier visited point ~lookback metres behind the vehicle."""
        if len(self.poses) < 4:
            return None
        p = np.asarray(pose, dtype=float)
        i = self._closest_index(p[:2])
        pts = list(self.poses)
        if i is None or np.linalg.norm(pts[i][:2] - p[:2]) > 0.25:
            return None
        distance = float(np.linalg.norm(pts[i][:2] - p[:2]))
        for j in range(i - 1, -1, -1):
            distance += float(np.linalg.norm(pts[j + 1][:2] - pts[j][:2]))
            if distance >= lookback:
                return pts[j][:2].copy()
        return None

    def trim_to_pose(self, pose):
        """Discard previously visited points beyond the backed-up location.

        Without trimming, a new detour could be linked by a phantom straight
        segment to the original collision location in the next recovery.
        """
        if not self.poses:
            return
        xy = np.asarray(pose, dtype=float)[:2]
        index = self._closest_index(xy)
        if index is None:
            self.poses.clear()
            return
        points = list(self.poses)[:index+1]
        self.poses = deque(points, maxlen=self.poses.maxlen)

    def near_history(self, xy, margin=0.13):
        if not self.poses:
            return False
        x = np.asarray(xy, dtype=float)
        return any(np.linalg.norm(p[:2] - x) <= margin for p in list(self.poses)[-85:])


def reverse_steer(pose, target, wheelbase=0.24, max_steer=0.42):
    """Reverse pure pursuit: steering takes opposite yaw effect when v<0."""
    x, y, yaw = [float(z) for z in pose]
    dx, dy = float(target[0]) - x, float(target[1]) - y
    distance = math.hypot(dx, dy)
    if distance < 0.09:
        return 0.0
    heading_error = wrap(math.atan2(dy, dx) - yaw)
    # Reject targets that are not behind; a reverse car must not steer toward
    # a point in front of it.
    if math.cos(heading_error) > -0.20:
        return None
    curvature = 2.0 * math.sin(heading_error) / distance
    return float(np.clip(math.atan(wheelbase * curvature), -max_steer, max_steer))


def reverse_rollout(pose, steer, speed=-0.14, wheelbase=0.24, horizon=0.45, step=0.04):
    from .common import bicycle_step
    x, y, yaw = map(float, pose)
    points = []
    t = 0.0
    while t < horizon-1e-9:
        dt = min(step, horizon-t)
        x, y, yaw = bicycle_step(x, y, yaw, speed, steer, dt, wheelbase)
        points.append((x,y))
        t += dt
    return points


def reverse_speed_command(target,previous,measured,remaining,dt,accel,
                          brake_decel,reaction_time,stop_margin,
                          max_yaw_rate,steer,wheelbase):
    """Return safe nominal reverse command magnitude (0..1 m/s).

    Respect the short reverse distance: a 0.5m recovery cannot in general
    both accelerate up to 1m/s and stop within 0.5m. Real actuator braking
    must still be tested; these parameters are only conservative estimates.
    """
    args=(target,previous,measured,remaining,dt,accel,brake_decel,
          reaction_time,stop_margin,max_yaw_rate,steer,wheelbase)
    if not all(math.isfinite(float(z)) for z in args):return 0.0
    if (target<=0 or remaining<=0 or brake_decel<=0 or accel<=0 or dt<=0 or
            max_yaw_rate<=0 or wheelbase<=0 or reaction_time<0 or stop_margin<0):
        return 0.0
    available=max(0.,remaining-stop_margin)
    a=float(brake_decel);t=float(reaction_time)
    # Solve v*t + v^2/(2*a) <= available for nonnegative v.
    brake_cap=max(0.,math.sqrt((a*t)**2+2.*a*available)-a*t)
    steering_factor=abs(math.tan(float(steer)))
    yaw_cap=(float('inf') if steering_factor<1e-8 else
             max_yaw_rate*wheelbase/steering_factor)
    speed_cap=min(1.,target,brake_cap,yaw_cap)
    # If the physical car is already faster than the cap, command BRAKE now,
    # not another acceleration ramp that can cause >0.5m overshoot.
    if max(0.,-measured)>speed_cap+.03:return 0.0
    return max(0.,min(speed_cap,max(0.,previous)+accel*dt))


class GlobalBacktrack:
    """Arc-length reverse reference on a lap or on a recorded forward trail.

    The signed progress is measured along the reference polyline, not as
    Euclidean displacement from the start. A local projection window prevents
    jumping to the wrong branch at a crossing or at the lap seam.
    """
    def __init__(self, path, distance=0.50, *, closed=True):
        p = np.asarray(path, dtype=float)
        if p.ndim != 2 or p.shape[1] != 2 or len(p) < 3 or not np.all(np.isfinite(p)):
            raise ValueError('invalid global path')
        # Some path publishers include the first point again as the final
        # waypoint, or repeat individual samples. Remove those duplicates.
        if closed and np.linalg.norm(p[0]-p[-1]) < 1e-5:
            p=p[:-1]
        keep=np.r_[True,np.linalg.norm(np.diff(p,axis=0),axis=1)>1e-5]
        p=p[keep]
        if len(p)<3:
            raise ValueError('global path has too few unique points')
        self.closed = closed
        self.points = p if closed else p[:-1]
        self.edge = np.roll(p, -1, axis=0) - p if closed else np.diff(p, axis=0)
        self.lengths = np.linalg.norm(self.edge, axis=1)
        if np.any(self.lengths < 1e-5):
            raise ValueError('global path has degenerate segment')
        self.starts = np.r_[0., np.cumsum(self.lengths)[:-1]]
        self.total = float(np.sum(self.lengths))
        if closed and self.total <= distance + .1:
            raise ValueError('global path too short for reversing')
        self.distance = float(distance)
        self.start_s = None
        self.current_s = None

    def project(self, xy, reference=None, radius=.75):
        q = np.asarray(xy, dtype=float)[:2]
        t = np.clip(np.sum((q-self.points)*self.edge, axis=1) /
                    (self.lengths**2), 0., 1.)
        nearest = self.points + t[:, None]*self.edge
        ds = np.linalg.norm(nearest-q, axis=1)
        s = self.starts + t*self.lengths
        if reference is not None:
            unwrapped = (reference + (s-reference+.5*self.total) % self.total - .5*self.total
                         if self.closed else s)
            permitted = np.abs(unwrapped-reference) < radius
            if not np.any(permitted):
                return None
            i = int(np.argmin(np.where(permitted, ds, float('inf'))))
            return float(unwrapped[i]), float(ds[i]), math.atan2(self.edge[i,1],self.edge[i,0])
        i = int(np.argmin(ds))
        return float(s[i]), float(ds[i]), math.atan2(self.edge[i,1],self.edge[i,0])

    def begin(self, pose, max_error=.33, max_yaw_error=.85):
        # On parallel racing lanes, choose the closest heading-compatible
        # segment instead of a nearby opposite-direction crossing.
        xy=np.asarray(pose[:2],dtype=float)
        candidates=[]
        for i, (p, edge, length) in enumerate(zip(self.points,self.edge,self.lengths)):
            yaw=math.atan2(edge[1],edge[0])
            if abs(wrap(yaw-pose[2])) > max_yaw_error:
                continue
            t=float(np.clip(np.dot(xy-p,edge)/(length*length),0.,1.))
            distance=float(np.linalg.norm(xy-(p+t*edge)))
            s=float(self.starts[i]+t*length)
            if distance<=max_error and (self.closed or s>=max(.16,self.total-.45)):
                candidates.append((distance,-s if not self.closed else s))
        if not candidates:
            return False
        s=min(candidates)[1]
        self.start_s=self.current_s=s if self.closed else -s
        if not self.closed:
            self.distance=min(self.distance,self.start_s)
        return True

    def update(self, pose, max_error=.33):
        if self.current_s is None:
            return None
        pr = self.project(pose[:2], self.current_s, radius=.43)
        if pr is None or pr[1] > max_error or abs(pr[0]-self.current_s) > .22:
            return None
        if pr[0] > self.start_s + .09:
            return None
        self.current_s = pr[0]
        return max(0., float(self.start_s-self.current_s))

    def point_at(self, s):
        target = float(s) % self.total if self.closed else max(0.,min(self.total,float(s)))
        i = int(np.searchsorted(self.starts, target, side='right')-1)
        t = (target-self.starts[i])/self.lengths[i]
        return self.points[i]+t*self.edge[i]

    def target(self, lookbehind=.22):
        if self.current_s is None:
            return None
        s = max(self.start_s-self.distance, self.current_s-lookbehind)
        return self.point_at(s)

    def on_corridor(self, xy, tolerance=.20):
        pr = self.project(xy, self.current_s, radius=.85)
        return pr is not None and pr[1] <= tolerance


class FailedRouteMemory:
    """Reject repeated failed corridors, allowing unavoidable common entry."""
    def __init__(self, max_routes=16):
        self.routes = deque(maxlen=max_routes)

    def clear(self):
        self.routes.clear()

    @staticmethod
    def sample(path, begin=.0, end=3.0, spacing=.15):
        p = np.asarray(path, dtype=float)
        if p.ndim != 2 or p.shape[1] != 2 or len(p) < 2 or not np.all(np.isfinite(p)):
            return np.zeros((0,2), dtype=float)
        lengths = np.linalg.norm(np.diff(p, axis=0), axis=1)
        keep = np.r_[True, lengths > 1e-5]
        p = p[keep]
        if len(p) < 2:
            return np.zeros((0,2), dtype=float)
        cum = np.r_[0.,np.cumsum(np.linalg.norm(np.diff(p,axis=0),axis=1))]
        stop = min(float(cum[-1]), end)
        if stop < begin:
            return np.zeros((0,2), dtype=float)
        distances = np.arange(begin, stop+1e-8, spacing)
        return np.column_stack((np.interp(distances,cum,p[:,0]),
                                np.interp(distances,cum,p[:,1])))

    def add(self, path):
        sampled = self.sample(path, begin=0., end=4., spacing=.10)
        if len(sampled) >= 5:
            self.routes.append(sampled)
            return True
        return False

    def novelty(self, path):
        if not self.routes:
            return float('inf')
        # Compare places AHEAD of the 0.5m reverse, not the shared start.
        candidate = self.sample(path, begin=.80, end=2.5, spacing=.16)
        if len(candidate) < 4:
            return 0.
        novelty = float('inf')
        for old in self.routes:
            distances = np.linalg.norm(candidate[:,None,:]-old[None,:,:], axis=2)
            near = np.min(distances,axis=1)
            # Both mean and maximum displacement must be meaningful.
            novelty = min(novelty, min(float(np.mean(near)),float(np.max(near))*.65))
        return novelty

    def different(self, path, minimum=.17):
        return not self.routes or self.novelty(path) >= minimum
