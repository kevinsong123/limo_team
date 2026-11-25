#!/usr/bin/env python3
"""
local_path_planner.py : 장애물 회피 지역 경로 생성 노드 (Local Path Generation, Frenet 격자 + 동적 계획법)
                        + 회피 방향(왼쪽/오른쪽) 결정

[동작 원리]
  1) 입력        : 전역 경로(/global_path), LiDAR(/scan), 현재 위치(TF map -> base_link)
  2) Frenet 격자 : 전역 경로를 따라 앞쪽 HORIZON 까지 STATION 간격으로 지점을 두고,
                   각 지점에서 경로 수직 방향(옆)으로 LAT_STEP 간격의 후보 위치를 둠 (s, d 격자)
  3) 방향 결정   : 전역 경로 근처(BAND)가 막혀 있으면 장애물 양 옆의 '빈 폭'을 재서
                   더 넓은 쪽(왼쪽/오른쪽)을 고름. 한 번 정하면 SWITCH_MARGIN 이상 차이 날 때만 바꿈
                   (정한 쪽으로 못 가면 제한을 풀고 다시 계산)
  4) 노드 비용    : 후보 위치와 LiDAR 점 사이 거리(여유)가 CLEAR_HARD 미만이면 통과 불가,
                   CLEAR_SOFT 안쪽이면 가까울수록 비용, 전역 경로에서 벗어날수록(|d|) 비용
  5) 연결 비용    : 옆 위치 변화가 클수록 비용, 곡률이 차량 한계를 넘으면 불가
  6) 동적 계획법  : 비용 합이 최소인 (s, d) 연결을 찾아 /local_path 로 발행
                   끝까지 못 가면 가장 멀리 간 경로를 짧게 발행(컨트롤러가 감속), 그것도 짧으면 빈 경로(후진)
  7) 시각화      : 격자 노드를 /local_candidates 로 발행 (초록=통과 가능, 빨강=장애물)

[사용법] (global_path_generator 실행 중)
  python3 /root/local_path_planner.py
"""
import math

import numpy as np

# ================= 파라미터 =================
GLOBAL_TOPIC = '/global_path'
LOCAL_TOPIC = '/local_path'
SCAN_TOPIC = '/scan'
FRAME = 'map'
BASE_FRAME = 'base_link'

HORIZON = 3.0             # 지역 경로 길이 [m]
STATION = 0.2             # 진행 방향 격자 간격 [m]
LAT_MAX = 1.2             # 옆 방향 최대 이동 [m]
LAT_STEP = 0.05           # 옆 방향 격자 간격 [m]
CLEAR_HARD = 0.14         # 장애물과 이보다 가까우면 통과 불가 [m] (차폭 절반 0.11 + 여유)
CLEAR_SOFT = 0.50         # 이 안쪽부터 가까울수록 비용 증가 [m]
CHECK_FROM = 0.3          # 로봇 바로 앞 이 거리 이후만 충돌 검사 [m]
KAPPA_MAX = 1.6           # 허용 곡률 [1/m] (최소 회전반경 약 0.54 m)
W_DEV = 1.0               # 전역 경로에서 벗어난 거리 비용
W_CLEAR = 80.0            # 장애물 근접 비용
W_SMOOTH = 2.0            # 옆 위치 변화 비용
W_PREV = 0.2              # 이전 계획과 끝 위치가 달라지는 비용 (흔들림 방지)
MIN_FREE = 0.8            # 끝까지 못 갈 때 최소 이만큼은 가야 진행 [m]
SCAN_RANGE = 6.0          # 사용할 LiDAR 최대 거리 [m] (멀리 있는 벽까지 봐야 장애물 뒤를 빈 공간으로 착각하지 않음)
RATE = 10.0               # 계획 주기 [Hz]
BAND = 0.25               # 전역 경로 좌우 이 폭 안이 막히면 '장애물이 길을 막음' 으로 판단 [m]
SWITCH_DIST = 1.5         # 고정한 쪽이 완전히 막혔을 때, 장애물이 이보다 멀면 방향을 다시 정함 [m] (가까우면 절대 안 바꿈)
DECIDE_MIN = 1.2          # 장애물이 이보다 멀 때만 방향을 정함 (가까워진 뒤엔 새로 정하지 않음) [m]
DECIDE_H = 3.0            # 이 거리 안의 장애물에 대해 회피 방향을 정함 [m] (멀리서 미리)
NEED_WIDTH = 0.05         # 한쪽 빈 폭(여유 반영 후)이 이 이상이면 통과 가능한 쪽으로 봄 [m]
WIDTH_CAP = 1.0           # 폭 비교 시 상한 (너무 넓은 쪽 편향 방지)
SIDE_PEN = 4.0            # 덜 넓은 쪽 칸에 주는 벌점 (금지가 아니라 선호)
BEND_K = 0.40             # 앞 경로 곡률이 이보다 크면(급커브) 폭 선호를 끄고 DP(곡률 제한)가 알아서 고름 [1/m]
MIN_DIFF = 0.05          # 양쪽 빈 폭 차이가 이보다 작으면 방향을 따로 정하지 않음 [m]
SWITCH_MARGIN = 0.20      # 이미 정한 방향을 바꾸려면 반대쪽이 이만큼 더 넓어야 함 [m]
RELEASE_CNT = 10          # 이 횟수(주기) 동안 앞이 비어 있으면 방향 결정 해제
HIDDEN_GAP = 0.20         # LiDAR 점보다 이만큼 이상 뒤에 있는 지도 벽 = 가려진 벽 [m]
WALL_MARGIN = 0.06        # 지도 벽 비용 계산 시 이만큼 멀게 봄 [m] (LiDAR 로 보이는 실제 벽이 우선)
WALL_HARD = 0.08          # 지도 벽과 이보다 가까운 후보는 통과 불가 [m] (LiDAR 기준 CLEAR_HARD 보다 느슨: 지도 오차 대비)
MAP_YAML = '/home/woojin/Downloads/LIMO_GAZEBO/ws_limo_humble/roboracer_map.yaml'   # global_path_generator 와 같은 지도
DEBUG_FILE = '/root/local_debug.npz'   # 막혔을 때 상황 저장 (원인 분석용)
# ============================================


class LocalPlanner:
    def __init__(self, pts, walls=None):
        self.walls = None if walls is None else np.asarray(walls, dtype=float)   # 지도의 벽 점 (가려져서 LiDAR 로 안 보이는 곳 포함)
        self.P = np.array(pts, dtype=float)
        self.n = len(self.P)
        d = np.roll(self.P, -1, axis=0) - self.P
        self.Y = np.arctan2(d[:, 1], d[:, 0])
        self.ds = float(np.mean(np.hypot(d[:, 0], d[:, 1])))
        k = ((np.roll(self.Y, -1) - self.Y + np.pi) % (2 * np.pi) - np.pi) / self.ds
        self.K = sum(np.roll(k, j) for j in range(-3, 4)) / 7.0
        self.LAT = np.round(np.arange(-LAT_MAX, LAT_MAX + 1e-9, LAT_STEP), 3)
        self.idx = None
        self.prev_end = 0.0
        self.side = 0            # 정해 둔 회피 방향 (+1 왼쪽, -1 오른쪽, 0 없음)
        self.free_cnt = 0

    def nearest(self, x, y):
        ids = np.arange(self.n) if self.idx is None else (self.idx + np.arange(-20, 40)) % self.n
        d2 = (self.P[ids, 0] - x) ** 2 + (self.P[ids, 1] - y) ** 2
        self.idx = int(ids[int(np.argmin(d2))])
        return self.idx

    def plan(self, x, y, obs, yaw=None):
        """obs: LiDAR 점 (M,2) map 좌표. 반환: path (N,2) 또는 None, nodes (J,L,2), ok (J,L), info"""
        i0 = self.nearest(x, y)
        th0 = self.Y[i0]
        d0 = (x - self.P[i0, 0]) * (-math.sin(th0)) + (y - self.P[i0, 1]) * math.cos(th0)
        he = 0.0 if yaw is None else math.atan2(math.sin(yaw - th0), math.cos(yaw - th0))
        he = max(-1.0, min(1.0, he))
        J = int(round(HORIZON / STATION))
        s = np.arange(1, J + 1) * STATION
        ids = (i0 + np.round(s / self.ds).astype(int)) % self.n
        base = self.P[ids]
        nrm = np.stack([-np.sin(self.Y[ids]), np.cos(self.Y[ids])], axis=1)
        LAT = self.LAT
        Lc = len(LAT)
        nodes = base[:, None, :] + nrm[:, None, :] * LAT[None, :, None]          # (J,L,2)

        if len(obs):
            diff = nodes.reshape(-1, 1, 2) - obs.reshape(1, -1, 2)
            clr = np.sqrt((diff ** 2).sum(axis=2).min(axis=1)).reshape(J, Lc)
        else:
            clr = np.full((J, Lc), 9.0)
        clr[s < CHECK_FROM, :] = 9.0
        # 지도의 벽 중 '장애물 뒤에 가려져 LiDAR 로 안 보이는 벽'만 장애물로 추가
        # (가려진 쪽을 빈 공간으로 착각해 그쪽으로 경로를 짜는 문제 방지. 보이는 벽은 LiDAR 값을 그대로 사용)
        hidden = self.hidden_walls(x, y, obs)
        if len(hidden):
            dh = nodes.reshape(-1, 1, 2) - hidden.reshape(1, -1, 2)
            clr_h = np.sqrt((dh ** 2).sum(axis=2).min(axis=1)).reshape(J, Lc)
            clr_h[s < CHECK_FROM, :] = 9.0
            clr = np.minimum(clr, clr_h)
        ok = clr >= CLEAR_HARD
        ok_w = ok
        clr_cost = clr

        # ---- 회피 방향 결정 + 고정 (왼쪽/오른쪽) ----
        # 장애물이 멀리(DECIDE_MIN 이상) 있을 때 한 번 정한 방향은, 장애물을 지나갈 때까지 바꾸지 않음
        blocked_ahead, (wl, wr), lohi = self.find_obstacle(ok, ok_w)
        if not blocked_ahead:
            self.free_cnt += 1
            if self.free_cnt > RELEASE_CNT:
                self.side = 0                                # 장애물을 지나감 -> 고정 해제
            out = self.solve(ok, clr_cost, nodes, ids, d0, he, x, y)
        else:
            self.free_cnt = 0
            dist0 = STATION * (min(lohi) + 1)                # 장애물까지 거리
            if self.side == 0:
                if dist0 >= DECIDE_MIN:
                    # 아직 방향 미정 + 장애물이 멀다 -> DP 로 계산 (비용 = 장애물 여유(넓은 틈일수록 쌈) + 경로 이탈 + 부드러움)
                    # 나온 경로가 장애물의 어느 쪽으로 지나가는지 보고 그 방향으로 고정
                    out = self.solve(ok, clr_cost, nodes, ids, d0, he, x, y)
                    sd = self.path_side(out[3], lohi)
                    if sd != 0:
                        self.side = sd
                        self.lock_log = True
                else:
                    out = self.solve(ok, clr_cost, nodes, ids, d0, he, x, y)   # 너무 가까움 -> 그냥 계산
            else:
                # 방향 고정 중: 반대쪽은 금지
                ban = self.side_mask(lohi, -self.side, ok.shape)
                out = self.solve(ok & ~ban, clr_cost, nodes, ids, d0, he, x, y)
                if out[0] is None and dist0 >= SWITCH_DIST:
                    # 고정한 쪽이 완전히 막혔고 아직 멀다 -> 그때만 다시 결정
                    alt = self.solve(ok, clr_cost, nodes, ids, d0, he, x, y)
                    sd = self.path_side(alt[3], lohi)
                    if alt[0] is not None and sd != 0:
                        self.side = sd
                        out = alt
        best, nodes, okn, info = out
        info['side'] = self.side
        info['widths'] = (wl, wr)
        if best is not None:
            self.prev_end = info['offset']
        return best, nodes, okn, info

    def side_mask(self, lohi, sd, shape):
        """장애물 행에서 sd 쪽(+1 왼쪽 / -1 오른쪽) 칸 = True"""
        m = np.zeros(shape, dtype=bool)
        for j, (lo, hi) in lohi.items():
            if sd == 1:
                m[j, hi + 1:] = True
            else:
                m[j, :lo] = True
        return m

    def path_side(self, info, lohi):
        """계산된 경로가 장애물의 어느 쪽으로 지나가는지 (+1 왼쪽, -1 오른쪽, 0 모름)"""
        seq = info.get('seq')
        if seq is None:
            return 0
        votes = 0
        for j, (lo, hi) in lohi.items():
            if j < len(seq):
                votes += 1 if seq[j] > hi else (-1 if seq[j] < lo else 0)
        return int(np.sign(votes))

    def hidden_walls(self, x, y, obs):
        """지도 벽 점 중 LiDAR 로 보이는 물체보다 뒤에 있는(가려진) 점만 반환"""
        if self.walls is None or len(self.walls) == 0 or len(obs) == 0:
            return np.zeros((0, 2))
        W = self.walls
        dw = np.hypot(W[:, 0] - x, W[:, 1] - y)
        W, dw = W[dw < HORIZON + LAT_MAX + 0.5], dw[dw < HORIZON + LAT_MAX + 0.5]
        if len(W) == 0:
            return np.zeros((0, 2))
        nb = 360
        bo = ((np.arctan2(obs[:, 1] - y, obs[:, 0] - x) + np.pi) / (2 * np.pi) * nb).astype(int) % nb
        ro = np.hypot(obs[:, 0] - x, obs[:, 1] - y)
        first = np.full(nb, np.inf)
        np.minimum.at(first, bo, ro)                       # 방향별 가장 가까운 LiDAR 점 거리
        bw = ((np.arctan2(W[:, 1] - y, W[:, 0] - x) + np.pi) / (2 * np.pi) * nb).astype(int) % nb
        hid = dw > first[bw] + HIDDEN_GAP                   # 그 방향의 LiDAR 점보다 뒤 -> 가려진 벽
        return W[hid]

    def find_obstacle(self, ok, ok_w=None):
        """앞쪽 중앙(전역 경로 BAND 이내)이 막혀 있는지, 막혔다면 장애물 양 옆 빈 폭과 행별 장애물 범위(lo, hi)"""
        J, Lc = ok.shape
        okw = ok if ok_w is None else ok_w
        band = np.abs(self.LAT) <= BAND
        idx_band = np.nonzero(band)[0]
        nj = int(round(DECIDE_H / STATION))
        blocked_rows = [j for j in range(min(nj, J))
                        if (~ok[j][band]).any() and STATION * (j + 1) >= CHECK_FROM]
        if not blocked_rows:
            return False, (0.0, 0.0), {}
        rows = []
        j = blocked_rows[0]
        while j < J and (~ok[j][band]).any() and j < blocked_rows[0] + int(1.2 / STATION):
            rows.append(j)
            j += 1
        wl, wr = 9.0, 9.0
        lohi = {}
        for j in rows:
            nb = np.nonzero(~okw[j][band])[0]
            if len(nb) == 0:
                continue
            lo, hi = idx_band[nb.min()], idx_band[nb.max()]
            while lo > 0 and not okw[j][lo - 1]:           # 막힌 덩어리를 끝까지 확장
                lo -= 1
            while hi < Lc - 1 and not okw[j][hi + 1]:
                hi += 1
            lohi[j] = (lo, hi)
            k = hi + 1                                    # 왼쪽(+) 빈 폭
            while k < Lc and okw[j][k]:
                k += 1
            left_w = (k - hi - 1) * LAT_STEP
            k = lo - 1                                    # 오른쪽(-) 빈 폭
            while k >= 0 and okw[j][k]:
                k -= 1
            right_w = (lo - 1 - k) * LAT_STEP
            wl, wr = min(wl, left_w), min(wr, right_w)
        return True, (min(wl, WIDTH_CAP), min(wr, WIDTH_CAP)), lohi

    def solve(self, ok, clr, nodes, ids, d0, he, x, y, pen=None):
        J, Lc = ok.shape
        LAT = self.LAT
        node_cost = W_DEV * np.abs(LAT)[None, :] + W_CLEAR * np.maximum(0.0, CLEAR_SOFT - clr) ** 2
        if pen is not None:
            node_cost = node_cost + pen
        node_cost[~ok] = np.inf

        kb = self.K[ids]                                                     # 지점별 전역 경로 곡률
        klim = np.maximum(KAPPA_MAX, np.abs(kb) + 0.2)
        h2 = STATION * STATION

        def edge(da, db, dc, j):
            """연결 비용: (j-1:da, j:db) -> (j+1:dc). 곡률 = kb + d''"""
            dpp = (da - 2 * db + dc) / h2
            c = W_SMOOTH * ((dc - db) / STATION) ** 2
            return np.where(np.abs(kb[j] + dpp) <= klim[j], c, np.inf)

        # 첫 지점: 로봇(d0, 진행 방향)에서 출발
        dm1 = d0 - STATION * math.tan(he)                                   # 가상의 직전 지점
        V = node_cost[0] + edge(dm1, d0, LAT, 0)                            # (L,)  상태: 지점0의 위치
        V2 = None
        back = []
        reach = 0 if np.isfinite(V).any() else -1
        if reach == 0 and J > 1:
            V2 = V[:, None] + node_cost[1][None, :] + edge(d0, LAT[:, None], LAT[None, :], 1)
            if np.isfinite(V2).any():
                reach = 1
            for j in range(2, J):
                E = edge(LAT[:, None, None], LAT[None, :, None], LAT[None, None, :], j)   # (a,b,c)
                tot = V2[:, :, None] + E
                arg = tot.argmin(axis=0)                                     # (b,c) 최적 a
                newV = np.take_along_axis(tot, arg[None], axis=0)[0] + node_cost[j][None, :]
                if not np.isfinite(newV).any():
                    break
                back.append(arg)
                V2 = newV
                reach = j
        info = {'d0': d0, 'idx': self.idx}
        free = (reach + 1) * STATION
        if reach < 1 or free < MIN_FREE:
            info['blocked'] = True
            return None, nodes, ok, info

        endc = V2 + W_PREV * np.abs(LAT[None, :] - self.prev_end)
        b, c = np.unravel_index(int(np.argmin(endc)), endc.shape)
        endv = float(endc[b, c])
        seq = [c, b]
        for arg in reversed(back):
            a = arg[b, c]
            seq.append(a)
            c, b = b, a
        seq = seq[::-1]
        offs = LAT[np.array(seq)]
        path = nodes[np.arange(len(seq)), np.array(seq)]
        path = np.vstack([[x, y], path])
        full = reach == J - 1
        info.update(blocked=False, caution=not full, cost=endv, seq=np.array(seq), free=float(free), offset=float(offs[-1]),
                    clr=float(np.min(clr[np.arange(len(seq)), np.array(seq)])))
        return path, nodes, ok, info


def load_walls(log=None):
    """지도(.yaml/.pgm)에서 벽(점유) 셀 좌표를 읽음. 실패하면 None (그러면 LiDAR 만으로 판단)"""
    try:
        import sys
        sys.path.insert(0, '/root')
        import global_path_generator as G
        m = G.read_yaml(MAP_YAML)
        raw = G.read_pgm(m['image'])
        H = raw.shape[0]
        ys, xs = np.nonzero(raw < 100)
        res = m['res']
        ox, oy = m['origin'][:2]
        pts = np.stack([ox + (xs + 0.5) * res, oy + (H - 1 - ys + 0.5) * res], axis=1)
        if log:
            log.info(f'지도 벽 {len(pts)}점 읽음 (회피 방향 판단에 사용)')
        return pts
    except Exception as e:
        if log:
            log.warn(f'지도 벽을 못 읽음 ({e}) -> 방향 선호 끔')
        return None


def main():
    import rclpy
    from rclpy.node import Node
    from rclpy.time import Time
    from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data
    from nav_msgs.msg import Path
    from sensor_msgs.msg import LaserScan
    from geometry_msgs.msg import PoseStamped, Point
    from visualization_msgs.msg import Marker, MarkerArray
    from tf2_ros import Buffer, TransformListener

    class LocalPathNode(Node):
        def __init__(self):
            super().__init__('local_path_planner')
            qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
            self.create_subscription(Path, GLOBAL_TOPIC, self.on_global, qos)
            self.create_subscription(LaserScan, SCAN_TOPIC, self.on_scan, qos_profile_sensor_data)
            self.pub = self.create_publisher(Path, LOCAL_TOPIC, 10)
            self.pub_mk = self.create_publisher(MarkerArray, '/local_candidates', 10)
            self.tf = Buffer()
            TransformListener(self.tf, self)
            self.planner = None
            self.walls = load_walls(self.get_logger())
            self.scan = None
            self.last_log = 0.0
            self.create_timer(1.0 / RATE, self.step)
            self.get_logger().info(f'{GLOBAL_TOPIC} 기다리는 중...')

        def on_global(self, msg):
            pts = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]
            if len(pts) > 10 and self.planner is None:
                self.planner = LocalPlanner(pts, self.walls)
                self.get_logger().info(f'전역 경로 수신: {len(pts)}점')

        def on_scan(self, msg):
            self.scan = msg

        def tf2d(self, parent, child):
            t = self.tf.lookup_transform(parent, child, Time())
            q = t.transform.rotation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            return t.transform.translation.x, t.transform.translation.y, yaw

        def step(self):
            if self.planner is None or self.scan is None:
                return
            try:
                x, y, yaw = self.tf2d(FRAME, BASE_FRAME)
                lx, ly, lyaw = self.tf2d(FRAME, self.scan.header.frame_id)
            except Exception:
                return
            m = self.scan
            r = np.asarray(m.ranges, dtype=float)
            a = m.angle_min + np.arange(len(r)) * m.angle_increment
            ok = np.isfinite(r) & (r > max(m.range_min, 0.05)) & (r < SCAN_RANGE)
            px, py = r[ok] * np.cos(a[ok] + lyaw), r[ok] * np.sin(a[ok] + lyaw)
            obs = np.stack([lx + px, ly + py], axis=1)

            best, nodes, okn, info = self.planner.plan(x, y, obs, yaw)
            now = self.get_clock().now().nanoseconds * 1e-9
            if (info.get('blocked') or info.get('caution')) and now - getattr(self, 'last_dbg', 0.0) > 1.0:
                self.last_dbg = now
                try:
                    np.savez(DEBUG_FILE, x=x, y=y, yaw=yaw, obs=obs, nodes=nodes, ok=okn,
                             laser=np.array([lx, ly, lyaw]), ranges=np.asarray(m.ranges, dtype=float),
                             angle_min=m.angle_min, angle_inc=m.angle_increment, range_min=m.range_min,
                             path=np.zeros((0, 2)) if best is None else np.asarray(best),
                             blocked=bool(info.get('blocked')), d0=info['d0'], idx=info['idx'])
                except Exception as e:
                    self.get_logger().warn(f'디버그 저장 실패: {e}')

            path = Path()
            path.header.frame_id = FRAME
            if best is not None:
                for bx, by in best:
                    ps = PoseStamped()
                    ps.header.frame_id = FRAME
                    ps.pose.position.x, ps.pose.position.y = float(bx), float(by)
                    ps.pose.orientation.w = 1.0
                    path.poses.append(ps)
            self.pub.publish(path)          # 막히면 빈 경로 -> 컨트롤러가 멈춤/후진

            arr = MarkerArray()
            for k, (flag, col) in enumerate(((True, (0.1, 0.8)), (False, (0.9, 0.1)))):
                mk = Marker()
                mk.header.frame_id = FRAME
                mk.ns, mk.id, mk.type, mk.action = 'lattice', k, Marker.POINTS, Marker.ADD
                mk.scale.x = mk.scale.y = 0.03
                mk.color.a = 0.5
                mk.color.r, mk.color.g = col
                mk.pose.orientation.w = 1.0
                sel = nodes[okn == flag]
                mk.points = [Point(x=float(px_), y=float(py_)) for px_, py_ in sel[::2]]
                arr.markers.append(mk)
            self.pub_mk.publish(arr)

            t = self.get_clock().now().nanoseconds * 1e-9
            if t - self.last_log > 1.0:
                self.last_log = t
                if info['blocked']:
                    self.get_logger().warn('모든 후보 경로가 막힘')
                else:
                    sd = info.get('side', 0)
                    if sd != 0:
                        wl, wr = info['widths']
                        self.get_logger().info(f"회피 방향: {'왼쪽' if sd > 0 else '오른쪽'} "
                                               f"(왼쪽 빈 폭 {wl:.2f} m / 오른쪽 {wr:.2f} m)")
                    self.get_logger().info(f"끝 옆 위치 {info['offset']:+.2f} m, 갈 수 있는 길이 {info['free']:.1f} m, "
                                           f"최소 여유 {info['clr']:.2f} m"
                                           f"{' (주의: 앞이 막힘, 감속)' if info['caution'] else ''}")

    rclpy.init()
    node = LocalPathNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
