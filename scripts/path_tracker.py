#!/usr/bin/env python3
"""
path_tracker.py : 경로 추종 컨트롤러 (Pure Pursuit)
  - 지역 경로(/local_path, 장애물 회피)가 들어오면 그 경로를, 없으면 전역 경로(/global_path)를 따라감
  - 지역 경로가 '모두 막힘(빈 경로)'이면 잠깐 후진한 뒤 다시 시도

[동작 원리]
  1) 경로 수신      : global_path_generator 가 발행한 /global_path (nav_msgs/Path) 를 받음
  2) 속도 계획      : 경로 곡률 k 로 코너 속도 v = sqrt(A_LAT / |k|) 를 정하고,
                      감속 한계(A_DEC)로 코너 앞에서 미리 줄어들도록 뒤에서 앞으로 전파
  3) 현재 위치      : TF (map -> base_link, AMCL 위치추정). map 이 없으면 odom -> base_link 사용
  4) Pure Pursuit   : 경로 위 전방주시거리 Ld 앞의 점을 목표로
                      조향각 delta = atan(2 L sin(alpha) / Ld)   (L: 축간거리, alpha: 목표점 방향각)
                      Ld = LD_MIN + LD_GAIN * v  (빠를수록 멀리 봄)
  5) 명령 변환      : 어댑터가 steer = atan(L * w / v) 로 바꾸므로 w = v * tan(delta) / L 로 발행
  6) 안전 정지      : 정면 LiDAR 거리가 STOP_DIST 이하이면 정지 (장애물 회피는 지역 경로 단계에서)

[사용법] (컨테이너 안, Gazebo + global_path_generator 실행 중)
  python3 /root/path_tracker.py
"""
import math

import numpy as np

# ================= 파라미터 =================
PATH_TOPIC = '/global_path'
LOCAL_TOPIC = '/local_path'
LOCAL_TIMEOUT = 0.5           # 지역 경로가 이 시간 이상 안 오면 전역 경로 추종 [s]
CMD_TOPIC = '/cmd_vel'
SCAN_TOPIC = '/scan'
FRAMES = ['map', 'odom']      # 위치 기준 좌표계 (앞에서부터 시도)
BASE_FRAME = 'base_link'

WHEELBASE = 0.24              # 어댑터와 동일
MAX_STEER = 0.42              # 어댑터와 동일 [rad]

V_MAX = 0.7                   # 최고 속도 [m/s]
V_MIN = 0.3                   # 최저 속도 [m/s]
A_LAT = 1.5                   # 허용 횡가속도 [m/s^2] (클수록 코너를 빨리 돎)
A_DEC = 1.5                   # 감속 한계 [m/s^2]
LD_MIN, LD_GAIN, LD_MAX = 0.5, 0.6, 1.5   # 전방주시거리 [m]
FRONT_HALF = 0.12             # 정면 거리 계산 폭(차폭 절반 0.11 + 여유) [m] (넓으면 옆을 스치는 장애물도 '정면'으로 보고 멈춤)
STOP_DIST = 0.25              # 정면 장애물 정지 거리 [m]
V_AVOID = 0.45                 # 장애물 회피 중 최고 속도 [m/s]
V_TIGHT, TIGHT_DIST = 0.30, 0.45   # 바로 앞(0.8 m)·양옆(0.35 m) 안에 이보다 가까운 물체가 있으면 이 속도로 [m/s, m]
LD_AVOID = 0.30               # 장애물 회피 중 전방주시거리 [m] (짧게 봐야 좁은 틈을 정확히 따라감)
REVERSE_SPEED, REVERSE_TIME = 0.2, 0.8   # 막혔을 때 후진 속도 [m/s] / 시간 [s]
HOLD_TIME = 1.5               # 지역 경로가 잠깐 '막힘'이 떠도 직전 경로를 유지하는 시간 [s] (흔들림 방지)
RECOVER_FRONT = 1.10          # 막혔을 때 이만큼 앞이 확보될 때까지 후진 (옆으로 비켜 갈 거리 확보: 회전반경 0.54 m 로 0.45 m 옆이동에 약 0.9 m 필요) [m]
V_NEAR_BASE, V_NEAR_GAIN, NEAR_FRONT0 = 0.30, 0.30, 0.50   # 정면 장애물까지 거리 front 에 따른 속도 상한: v <= 0.30 + 0.30*(front-0.50) [m/s]
CLEAR_LOCAL_PTS = 10          # 후진 중 지역 경로가 이 점수(약 2 m) 이상 보여야 전진 재개
REVERSE_MAX = 5.0             # 한 번의 후진 최대 시간 [s]
FREE_FRONT = 0.60             # 지역 경로가 막혀도 정면이 이만큼 비어 있으면 전역 경로를 천천히 따라감 [m]
V_FALLBACK = 0.35             # 그때 속도 [m/s]
REAR_STOP = 0.30              # 뒤쪽이 이보다 가까우면 후진하지 않음 [m]
LOCAL_BRAKE = 0.5             # 지역 경로 길이 L 일 때 최고속도 = LOCAL_BRAKE * L (앞이 막히면 감속)
MAX_CTE = 1.0                 # 경로에서 이보다 멀면 출발하지 않음 (경로/위치 오류 방지) [m]
RATE = 20.0                   # 제어 주기 [Hz]
# ============================================


class Tracker:
    def __init__(self, pts):
        self.P = np.array(pts, dtype=float)
        self.n = len(self.P)
        d = np.roll(self.P, -1, axis=0) - self.P
        self.ds = float(np.mean(np.hypot(d[:, 0], d[:, 1])))
        self.k = self._curvature()
        self.vref = self._speed_profile()
        self.idx = None

    def _curvature(self):
        s = max(1, int(0.3 / self.ds))
        a, b, c = np.roll(self.P, s, axis=0), self.P, np.roll(self.P, -s, axis=0)
        ab = np.hypot(*(b - a).T)
        bc = np.hypot(*(c - b).T)
        ca = np.hypot(*(a - c).T)
        cross = (b - a)[:, 0] * (c - a)[:, 1] - (b - a)[:, 1] * (c - a)[:, 0]
        return 2.0 * cross / np.maximum(ab * bc * ca, 1e-9)       # 외접원 곡률 (좌회전 +)

    def _speed_profile(self):
        v = np.minimum(V_MAX, np.sqrt(A_LAT / np.maximum(np.abs(self.k), 1e-6)))
        v = np.maximum(v, V_MIN)
        for _ in range(2):                                         # 닫힌 경로라 두 번 전파
            for i in range(self.n - 1, -1, -1):
                j = (i + 1) % self.n
                v[i] = min(v[i], math.sqrt(v[j] ** 2 + 2 * A_DEC * self.ds))
        return v

    def nearest(self, x, y):
        if self.idx is None:
            ids = np.arange(self.n)
        else:
            ids = (self.idx + np.arange(-20, int(2.0 / self.ds))) % self.n
        d2 = (self.P[ids, 0] - x) ** 2 + (self.P[ids, 1] - y) ** 2
        self.idx = int(ids[int(np.argmin(d2))])
        return self.idx

    def step(self, x, y, yaw):
        """반환: v, delta, (목표점 x, y), 경로 오차"""
        i = self.nearest(x, y)
        v = float(self.vref[i])
        ld = min(LD_MAX, LD_MIN + LD_GAIN * v)
        j = (i + max(1, int(ld / self.ds))) % self.n
        tx, ty = self.P[j]
        dx, dy = tx - x, ty - y
        lx = math.cos(yaw) * dx + math.sin(yaw) * dy
        ly = -math.sin(yaw) * dx + math.cos(yaw) * dy
        alpha = math.atan2(ly, lx)
        dist = max(0.2, math.hypot(lx, ly))
        delta = math.atan2(2.0 * WHEELBASE * math.sin(alpha), dist)
        delta = max(-MAX_STEER, min(MAX_STEER, delta))
        cte = math.hypot(self.P[i, 0] - x, self.P[i, 1] - y)
        return v, delta, (float(tx), float(ty)), cte


def pursue(pts, x, y, yaw, ld):
    """점 목록 pts 에서 로봇으로부터 ld 이상 떨어진 첫 점을 목표로 하는 Pure Pursuit 조향각"""
    P = np.asarray(pts)
    d = np.hypot(P[:, 0] - x, P[:, 1] - y)
    far = np.nonzero(d >= ld)[0]
    tx, ty = P[far[0]] if len(far) else P[-1]
    dx, dy = tx - x, ty - y
    lx = math.cos(yaw) * dx + math.sin(yaw) * dy
    ly = -math.sin(yaw) * dx + math.cos(yaw) * dy
    dist = max(0.2, math.hypot(lx, ly))
    delta = math.atan2(2.0 * WHEELBASE * math.sin(math.atan2(ly, lx)), dist)
    return max(-MAX_STEER, min(MAX_STEER, delta)), (float(tx), float(ty))


def steer_to_yaw(v, delta):
    return abs(v) * math.tan(delta) / WHEELBASE


def main():
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data
    from rclpy.time import Time
    from nav_msgs.msg import Path
    from sensor_msgs.msg import LaserScan
    from geometry_msgs.msg import Twist, PointStamped
    from tf2_ros import Buffer, TransformListener

    class PathTracker(Node):
        def __init__(self):
            super().__init__('path_tracker')
            qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
            self.create_subscription(Path, PATH_TOPIC, self.on_path, qos)
            self.create_subscription(LaserScan, SCAN_TOPIC, self.on_scan, qos_profile_sensor_data)
            self.create_subscription(Path, LOCAL_TOPIC, self.on_local, 10)
            self.local = None
            self.local_t = -1.0
            self.last_good = None
            self.last_good_t = -9.0
            self.rev_until = 0.0
            self.rev_t0 = -9.0
            self.rev_delta = 0.0
            self.pub = self.create_publisher(Twist, CMD_TOPIC, 10)
            self.pub_tgt = self.create_publisher(PointStamped, '/lookahead_point', 10)
            self.tf = Buffer()
            TransformListener(self.tf, self)
            self.tracker = None
            self.frame = None
            self.front = 9.0
            self.rear = 9.0
            self.tight = 9.0
            self.t0 = None
            self.laps = 0
            self.last_idx = None
            self.last_log = 0.0
            self.create_timer(1.0 / RATE, self.control)
            self.get_logger().info(f'{PATH_TOPIC} 기다리는 중...')

        def now(self):
            return self.get_clock().now().nanoseconds * 1e-9

        def on_path(self, msg):
            pts = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]
            if len(pts) > 10 and self.tracker is None:
                self.tracker = Tracker(pts)
                self.path_frame = msg.header.frame_id or 'map'
                self.get_logger().info(f'전역 경로 수신: {len(pts)}점, 최저 계획속도 '
                                       f'{self.tracker.vref.min():.2f} m/s')

        def on_local(self, msg):
            self.local = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]
            self.local_t = self.now()
            if len(self.local) > 1:
                self.last_good = self.local                       # 마지막으로 찾은 정상 경로
                self.last_good_t = self.local_t

        def on_scan(self, msg):
            r = np.asarray(msg.ranges, dtype=float)
            a = msg.angle_min + np.arange(len(r)) * msg.angle_increment
            ok = np.isfinite(r) & (r > max(msg.range_min, 0.05))
            x, y = r * np.cos(a), r * np.sin(a)
            m = ok & (x > 0) & (np.abs(y) < FRONT_HALF)
            self.front = float(x[m].min()) if m.any() else 9.0
            mt = ok & (x > 0) & (x < 0.8) & (np.abs(y) < 0.35)
            self.tight = float(np.hypot(x[mt], y[mt]).min()) if mt.any() else 9.0
            mr = ok & (x < 0) & (np.abs(y) < 0.15)
            self.rear = float(-x[mr].max()) if mr.any() else 9.0

        def pose(self):
            for fr in ([self.frame] if self.frame else FRAMES):
                try:
                    t = self.tf.lookup_transform(fr, BASE_FRAME, Time())
                except Exception:
                    continue
                if self.frame is None:
                    self.frame = fr
                    self.get_logger().info(f'위치 기준 좌표계: {fr} -> {BASE_FRAME}')
                q = t.transform.rotation
                yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
                return t.transform.translation.x, t.transform.translation.y, yaw
            return None

        def control(self):
            if self.tracker is None:
                return
            p = self.pose()
            if p is None:
                return
            t = self.now()
            if self.t0 is None:
                self.t0 = t
            v, delta, tgt, cte = self.tracker.step(*p)        # 전역 경로 기준 (속도 계획, 진행률, 경로 오차)
            gdelta = delta                                       # 전역 경로(트랙 진행 방향) 쪽 조향 -> 후진 방향 잡기에 사용
            mode = 'GLOBAL'
            local_ok = self.local is not None and t - self.local_t < LOCAL_TIMEOUT
            if t < self.rev_until:
                mode = 'REVERSE'
                delta = self.rev_delta
                blocked_now = local_ok and len(self.local) < CLEAR_LOCAL_PTS   # 빈 경로뿐 아니라 짧은 경로(앞이 좁음)도 '아직 막힘'
                if (blocked_now and self.front < RECOVER_FRONT and self.rear > REAR_STOP
                        and t - self.rev_t0 < REVERSE_MAX):
                    self.rev_until = t + 0.3                     # 충분히 물러날 때까지 계속 후진
                elif local_ok and len(self.local) >= CLEAR_LOCAL_PTS:
                    self.rev_until = 0.0                         # 길이 보이면 바로 전진 재개
            elif (local_ok and len(self.local) == 0 and self.last_good is not None
                  and t - self.last_good_t < HOLD_TIME and self.front > STOP_DIST + 0.1):
                mode = 'HOLD'                                    # 잠깐 막힘 -> 직전 경로를 천천히 유지
                delta, tgt = pursue(self.last_good, p[0], p[1], p[2], LD_AVOID)
                v = min(v, V_TIGHT)
            elif local_ok and len(self.local) == 0 and self.front > RECOVER_FRONT:
                mode = 'FALLBACK'                                # 막힘 판정이지만 정면은 비어 있음 -> 전역 경로 천천히
                v = min(v, V_FALLBACK)
            elif local_ok and len(self.local) == 0:
                mode = 'BLOCKED'                                 # 정면까지 막힘 -> 후진
                self.rev_t0 = t
                self.rev_until = t + REVERSE_TIME
                self.rev_delta = gdelta                          # 트랙 진행 방향 쪽으로 머리를 돌리며 후진
            elif local_ok:
                mode = 'LOCAL'
                ld = min(LD_MAX, LD_MIN + LD_GAIN * v)
                delta, tgt = pursue(self.local, p[0], p[1], p[2], ld)
                L = np.asarray(self.local)
                G = self.tracker.P
                seg = np.hypot(*(np.diff(L, axis=0)).T).sum() if len(L) > 1 else 0.0
                v = min(v, max(V_MIN, LOCAL_BRAKE * seg))         # 앞이 막혀 경로가 짧으면 감속
                dev = max(float(np.min(np.hypot(G[:, 0] - L[k, 0], G[:, 1] - L[k, 1])))
                          for k in (len(L) // 3, len(L) - 1))
                if dev > 0.1:                                    # 전역 경로에서 비켜 가는 중
                    mode = 'AVOID'
                    v = min(v, V_AVOID)
                    delta, tgt = pursue(self.local, p[0], p[1], p[2], LD_AVOID)
                if self.tight < TIGHT_DIST:                      # 좁은 틈 통과 중 -> 천천히 정확하게
                    v = min(v, V_TIGHT)
            v = min(v, V_NEAR_BASE + V_NEAR_GAIN * max(0.0, self.front - NEAR_FRONT0))   # 장애물 앞에서는 속도를 낮춤
            v = min(v, V_NEAR_BASE + V_NEAR_GAIN * max(0.0, self.front - NEAR_FRONT0))   # 장애물 앞에서는 속도를 낮춤
            v *= (1.0 - 0.3 * abs(delta) / MAX_STEER)
            stop = self.front < STOP_DIST
            if mode == 'GLOBAL' and cte > MAX_CTE:
                stop = True
                if t - self.last_log > 1.0:
                    self.get_logger().warn(f'로봇이 경로에서 {cte:.2f} m 떨어져 있어 정지 '
                                           '(RViz 에서 경로/초기 위치 확인)')
            cmd = Twist()
            if mode in ('REVERSE', 'BLOCKED') or (stop and mode != 'GLOBAL'):
                if mode not in ('REVERSE', 'BLOCKED'):
                    self.rev_t0 = t
                    self.rev_until = t + REVERSE_TIME
                    self.rev_delta = gdelta
                if self.rear > REAR_STOP:
                    # 뒤가 비어 있을 때만 후진. 후진하면서 차 머리가 트랙 진행 방향(전역 경로)으로 돌도록
                    # (yaw rate 를 전진 때와 같은 부호로 주면 어댑터가 바퀴를 반대로 꺾음)
                    cmd.linear.x = -REVERSE_SPEED
                    cmd.angular.z = steer_to_yaw(REVERSE_SPEED, self.rev_delta)
            elif not stop:
                cmd.linear.x = v
                cmd.angular.z = steer_to_yaw(v, delta)
            self.pub.publish(cmd)

            pt = PointStamped()
            pt.header.frame_id = self.frame          # stamp 0: RViz 가 최신 TF 로 그림
            pt.point.x, pt.point.y = tgt
            self.pub_tgt.publish(pt)

            i = self.tracker.idx
            if (self.last_idx is not None and self.last_idx > 0.8 * self.tracker.n and i < 0.2 * self.tracker.n
                    and t - self.t0 > 10.0):                     # 출발 직후 잘못 세는 것 방지
                self.laps += 1
                self.get_logger().info(f'*** {self.laps}바퀴 완주! 시간 {t - self.t0:.1f}s ***')
            self.last_idx = i
            if t - self.last_log > 1.0:
                self.last_log = t
                self.get_logger().info(
                    f'[{mode}]{" [정지]" if stop else ""} v={cmd.linear.x:.2f} steer={math.degrees(delta):+.0f}deg '
                    f'경로오차={cte:.2f}m front={self.front:.2f} 진행 {100 * i / self.tracker.n:.0f}%')

    rclpy.init()
    node = PathTracker()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.pub.publish(Twist())
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
