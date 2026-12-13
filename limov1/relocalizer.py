#!/usr/bin/env python3
import math
import os
import sys
import time

import numpy as np
from scipy.ndimage import distance_transform_edt

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.qos import qos_profile_sensor_data
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy

from nav_msgs.msg import OccupancyGrid, Path
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import PoseWithCovarianceStamped
from std_msgs.msg import Bool, Int8

from tf2_ros import Buffer, TransformListener, TransformException

# [자동 위치 재추정] 주행 중 누가 차를 들어서 다른 곳에 놓아도 스스로 위치를 다시 찾음
#   python3 relocalizer.py                                     # Gazebo / LIMO Pro (ROS2)
#   python3 relocalizer.py --ros-args -p use_sim_time:=true    # Gazebo
#   python3 relocalizer_agilex.py                              # agilex LIMO (ROS1)
#   localglobal_agilex.py / localglobal_limopro.py 가 자동으로 같이 켬
#
# 하는 일
#   1) 감시: 0.25초마다 지금 위치(map->base_link)에서 라이다 점이 지도 벽과 얼마나 겹치는지 점수(0~1) 계산
#   2) 점수가 평소보다 크게 떨어진 상태가 0.75초 이어지면 '위치를 잃음'
#        -> /localization_ok = false (주행 노드가 멈춤)
#        -> 지도 전체(global path 가 있으면 경로 주변 띠)에서 라이다가 가장 잘 맞는 위치/방향을 찾음
#           (0.1 m 간격 x 5도 간격으로 거칠게 -> 상위 후보만 2.5 cm x 1도 간격으로 정밀하게)
#        -> 찾은 위치를 /initialpose 로 보내 AMCL 을 그 자리에서 다시 시작
#   3) 점수가 다시 정상이면 /localization_ok = true (주행 재개)
#   4) 정상일 때도 8초마다 지도 전체를 확인해서, 훨씬 잘 맞는 곳이 있으면 그리로 옮김
#      (틀린 자리에 '그럭저럭' 맞은 채로 굳는 것 방지)
#   찾은 위치는 평소 점수의 80% 이상 + 지금보다 0.1 이상 높을 때만 채택
#   방향이 비슷한 후보가 여럿이면(대칭인 방) 경로 진행 방향과 맞는 쪽을 조금 더 선호
#   (시험에서 차를 옮길 때 보통 트랙 위에 진행 방향으로 놓기 때문)
# 처음 켤 때 시작 위치가 틀려 있어도 같은 방식으로 바로잡음


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return (a + np.pi) % (2.0 * np.pi) - np.pi


class Relocalizer(Node):

    def __init__(self):
        super().__init__('relocalizer')

        self.map_frame = 'map'
        self.robot_frame = str(self.declare_parameter('robot_frame', 'base_link').value)
        self.path_direction = 1 if int(self.declare_parameter('direction', 1).value) >= 0 else -1
        # [추가] 위치를 잃어도 차를 세우지 않음 (기본). 근처 보정은 계속 함
        #        (12/13 run_1213_1622: 회피/코너에서 0.3~0.7 m 밀린 걸 '잃음'으로 보고 4번 정지 -> 모두 근처 보정으로 2~5초 뒤 회복.
        #         충돌 방지는 라이다 기준이라 위치와 무관). 예전처럼 세우려면 -p stop_when_lost:=true
        self.stop_when_lost = bool(self.declare_parameter('stop_when_lost', False).value)
        self.require_localization = bool(os.environ.get('LIMO_REAL_SESSION'))
        self.stop_when_lost = self.stop_when_lost or self.require_localization

        self.check_period = 0.25
        self.sigma = 0.06              # 점수: 점-벽 거리 d 에 대해 exp(-d^2 / 2 sigma^2) 평균
        self.lost_ratio = 0.55         # 평소 점수의 이 비율 아래면 '나쁨'
        self.lost_floor = 0.20         # 또는 이 값 아래면 '나쁨' [수정] 0.30 -> 0.20 (12/12 실측: 위치가 맞을 때도 점수 0.30~0.37 -> 장애물/코너마다 잃음 -> 정지)
        self.lost_count_need = 3       # 나쁨이 연속 이만큼(0.75초)이면 위치 잃음
        # [추가] 달리는 중에는 스캔 시점과 지금 위치가 조금 어긋나서(특히 코너) 점수가 잠깐 떨어짐
        # (12/12 LIMO Pro 실측: 10초마다 '위치 잃음 -> 정지' 2~4초) -> 움직이는 중엔 2초 연속 나빠야 잃음
        self.lost_count_need_moving = 8
        self.odom_frame = 'odom'
        # [수정] 다시 잡힘/채택 기준 0.35(또는 평소의 80%) -> 0.20 (12/13 run_1213_1616: 오른쪽 끝 코너는 위치가 맞아도
        #        점수 0.3 안팎 -> '잃음'에서 못 벗어나 18초 정지). 단 '잃음' 판정 기준보다는 낮지 않게 (깜빡임 방지)
        self.accept_min = 0.20         # 찾은 위치 점수 절대 하한
        self.far_accept_min = 0.35     # 처음 켰을 때 먼 곳으로 옮기는 경우는 예전 기준 그대로
        self.accept_gain = 0.10        # 그리고 지금 위치 점수보다 이만큼 높아야 채택
        # [추가] 달리다 위치를 잃었을 때 방향을 크게 바꾸는 이동은 거부 (차는 순간적으로 돌 수 없음)
        # (12/12 실측: 장애물 앞에서 '잃음' -> 방향 86도 틀린 곳으로 옮김 -> 경로가 뒤에 있다고 보고 후진 반복)
        # [수정] 위치가 한 번 잡힌 뒤에는 시간과 상관없이 거부 (12/13: 6초 뒤 서 있을 때 180도 뒤집힌 쌍둥이 자리로 옮겼음)
        self.turn_block = math.radians(45.0)
        # [추가] 달리다 잃었을 때 1) 지금 위치 근처(+-near_xy, +-near_yaw)부터 찾아 바로잡고
        #        2) 잃은 자리에서 '그 뒤 실제로 움직인 거리 + far_limit' 보다 먼 곳으로는 옮기지 않음 (시간이 지나도)
        # (12/13 실측: 코너에서 AMCL 이 0.3 m / 6도 밀려 잃음 -> 바로 옆 0.3 m 에 점수 0.46 자리가 있었는데
        #  지도 전체 탐색이 트랙 반대편 5.8 m / 179도 자리로 옮김, 그동안 8초 정지)
        self.near_xy = 0.5
        self.near_yaw = math.radians(30.0)
        self.near_step = 0.05
        self.near_yaw_step = math.radians(3.0)
        self.far_limit = 1.0
        # [추가] 먼 후보(잃은 자리에서 odom 이동 + far_limit 넘는 곳)는 근처 최고 점수보다 이만큼 높아야 채택
        #        (new_q2_map 은 칸막이 중심으로 180도 대칭이라 위/아래 직선 쌍둥이 자리가 같은 점수 0.47 -> 순간이동)
        self.far_margin = 0.15
        # 근처(+-0.5 m) 결과는 채택 기준(good_enough)에 못 미쳐도 지금보다 near_gain 이상 좋고 near_min 이상이면 채택
        # (실측: 맞는 자리 점수 0.27 < 기준 0.35, 지금 위치는 -0.24 -> 못 고치고 서 있었음)
        self.near_gain = 0.20
        self.near_min_ratio = 0.5
        self.turn_block_time = 6.0
        self.verify_interval = 8.0     # 정상일 때도 이 간격으로 지도 전체 확인 (s)
        self.scan_max_age = 0.5        # 이보다 오래된 스캔으로는 판단 안 함 (s)
        self.give_up_time = 6.0        # 이만큼 못 찾으면 주행은 다시 허용 (찾기는 계속)
        self.search_interval = 1.0     # 찾기 재시도 간격 (s)
        self.settle_time = 1.5         # /initialpose 보낸 뒤 AMCL 이 자리 잡을 시간 (s)
        self.grid_step = 0.10
        self.yaw_step = math.radians(5.0)
        self.path_band = 0.8           # global path 에서 이 거리 안만 후보 (차는 트랙 위에 놓음)
        self.min_clear = 0.12          # 벽에서 이만큼 떨어진 칸만 후보
        self.heading_bonus = 0.06      # 경로 진행 방향과 맞으면 점수에 더함
        self.n_coarse = 48
        self.n_fine = 160
        self.n_refine = 20             # 정밀 탐색할 후보 수
        self.n_probe_beams = 48        # 빈 공간 검사에 쓰는 빔 수
        self.probe_range = 4.0         # 빈 공간 검사는 라이다에서 이 거리까지만 (m)
        self.probe_step = 0.07         # 빔 위 빈 공간 검사 간격 (m)
        self.wall_dist = 0.04          # 검사점이 지도 벽에서 이보다 가까우면 '벽을 뚫음'
        self.free_weight = 1.0         # 벽을 뚫은 빔 비율에 곱하는 감점
        self.max_range = 8.0

        self.field = None
        self.free = None
        self.map_info = None
        self.path = None
        self.path_yaw = None
        self.cands = None
        self.scan = None
        self.scan_time = 0.0
        self.lidar = None              # base_link 기준 라이다 (x, y, yaw)

        self.typical = 0.6             # 평소 점수 (정상일 때 천천히 갱신)
        self.bad_count = 0
        self.lost = False
        self.lost_since = 0.0
        self.last_search = 0.0
        self.settle_until = 0.0
        self.last_log = 0.0
        self.prev_odom = None
        self.moving_until = 0.0
        self.moving_now = False
        self.lost_while_moving = False
        self.lost_pose = None          # 잃은 순간 지도 위치
        self.lost_odom = None          # 잃은 순간 odom 위치 (그 뒤 실제로 움직인 거리 계산)
        # [추가] 한 번이라도 위치가 정상으로 잡혔는지. 잡힌 뒤에는 먼 곳/반대 방향으로 자동으로 옮기지 않음
        #        (차는 바퀴가 안 굴렀는데 몇 m 이동하거나 180도 돌 수 없음. 손으로 옮겼으면 2D Pose Estimate 로 지정)
        self.ever_ok = False
        self.sent_time = 0.0           # 내가 /initialpose 보낸 시각 (RViz 2D Pose Estimate 와 구분)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        map_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid, '/map', self.map_cb, map_qos)
        self.create_subscription(Path, '/global_path', self.path_cb, 10)
        # [추가 12/13] pure_pursuit 가 알리는 진행 방향을 따라감 (시계 방향: pure_pursuit.py --ros-args -p direction:=-1)
        self.create_subscription(Int8, '/path_direction', self.direction_cb,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(LaserScan, '/scan', self.scan_cb, qos_profile_sensor_data)

        self.pose_pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        self.create_subscription(PoseWithCovarianceStamped, '/initialpose', self.initialpose_cb, 10)
        self.ok_pub = self.create_publisher(Bool, '/localization_ok', 10)
        self.create_timer(self.check_period, self.tick)

        self.get_logger().info('자동 위치 재추정 시작: 라이다-지도 일치도를 감시하다가 위치를 잃으면 지도 전체에서 다시 찾음')

    # ---------------- 입력 ----------------
    def map_cb(self, msg):
        info = msg.info
        grid = np.asarray(msg.data, dtype=np.int16).reshape(info.height, info.width)
        occ = grid >= 65
        self.field = (distance_transform_edt(~occ) * info.resolution).astype(np.float32)
        self.free = (grid >= 0) & (grid < 25)
        self.map_info = (info.origin.position.x, info.origin.position.y, info.resolution,
                         info.width, info.height)
        self.cands = None
        self.get_logger().info(f'지도 받음: {info.width}x{info.height}, {info.resolution:.3f} m/칸')

    def path_cb(self, msg):
        if len(msg.poses) < 2:
            return
        p = np.array([[ps.pose.position.x, ps.pose.position.y] for ps in msg.poses])
        if self.path is not None and len(self.path) == len(p) and np.allclose(self.path, p):
            return
        self.path = p
        self.update_path_yaw()

    def update_path_yaw(self):
        d = np.roll(self.path, -self.path_direction, axis=0) - self.path
        self.path_yaw = np.arctan2(d[:, 1], d[:, 0])
        self.cands = None

    def direction_cb(self, msg):
        direction = 1 if int(msg.data) >= 0 else -1
        if direction == self.path_direction:
            return
        self.path_direction = direction
        self.get_logger().info(f'진행 방향 바뀜 (pure_pursuit): {"반시계" if direction > 0 else "시계"} 방향')
        if self.path is not None:
            self.update_path_yaw()

    def scan_cb(self, msg):
        self.scan = msg
        self.scan_time = time.time()

    # ---------------- 도우미 ----------------
    def robot_pose(self):
        try:
            t = self.tf_buffer.lookup_transform(self.map_frame, self.robot_frame, Time())
        except TransformException:
            return None
        tr = t.transform
        return tr.translation.x, tr.translation.y, yaw_of(tr.rotation)

    def odom_pose(self):
        # odom 기준 로봇 위치 (차가 얼마나 움직였는지 보는 용도)
        try:
            t = self.tf_buffer.lookup_transform(self.odom_frame, self.robot_frame, Time())
        except TransformException:
            return None
        tr = t.transform
        return tr.translation.x, tr.translation.y, yaw_of(tr.rotation)

    def update_moving(self, now):
        # 이번 주기(0.25초) 동안 2 cm 또는 3도 이상 움직였으면 '주행 중' (1초 유지)
        o = self.odom_pose()
        if o is not None and self.prev_odom is not None:
            if (math.hypot(o[0] - self.prev_odom[0], o[1] - self.prev_odom[1]) > 0.02
                    or abs(wrap(o[2] - self.prev_odom[2])) > math.radians(3.0)):
                self.moving_until = now + 1.0
        if o is not None:
            self.prev_odom = o
        return now < self.moving_until

    @staticmethod
    def apply_motion(pose, o0, o1):
        # pose 에서 odom 상 o0 -> o1 만큼 움직인 자세 (탐색하는 동안 차가 움직인 만큼 보정)
        if o0 is None or o1 is None:
            return pose
        c0, s0 = math.cos(o0[2]), math.sin(o0[2])
        dx, dy = o1[0] - o0[0], o1[1] - o0[1]
        lx, ly = c0 * dx + s0 * dy, -s0 * dx + c0 * dy          # o0 기준 이동량
        c, s_ = math.cos(pose[2]), math.sin(pose[2])
        return (pose[0] + c * lx - s_ * ly, pose[1] + s_ * lx + c * ly,
                wrap(pose[2] + wrap(o1[2] - o0[2])))

    def scan_points(self, n, probes=False):
        # 로봇(base_link) 기준 라이다 끝점(벽에 닿은 점), 고르게 n 개
        # probes=True 면 각 빔 '중간'의 빈 공간 점도 같이 (빔이 지나간 자리 = 지도에서도 비어 있어야 함)
        msg = self.scan
        if msg is None:
            return None
        if self.lidar is None:
            try:
                t = self.tf_buffer.lookup_transform(self.robot_frame, msg.header.frame_id, Time())
                tr = t.transform
                self.lidar = (tr.translation.x, tr.translation.y, yaw_of(tr.rotation))
            except TransformException:
                return None
        r = np.asarray(msg.ranges, dtype=float)
        a = msg.angle_min + np.arange(len(r)) * msg.angle_increment
        ok = np.isfinite(r) & (r > max(msg.range_min, 0.05)) & (r < min(msg.range_max, self.max_range))
        r, a = r[ok], a[ok]
        if len(r) < 20:
            return None
        if len(r) > n:
            idx = np.linspace(0, len(r) - 1, n).astype(int)
            r, a = r[idx], a[idx]
        lx, ly, lyaw = self.lidar
        ux, uy = np.cos(a + lyaw), np.sin(a + lyaw)
        hits = np.c_[lx + r * ux, ly + r * uy]
        if not probes:
            return hits, None
        # 빔마다 probe_step 간격, 끝점 0.2 m 앞까지 (끝점 근처 벽은 정상)
        k = len(r) if len(r) <= self.n_probe_beams else self.n_probe_beams
        sel = np.linspace(0, len(r) - 1, k).astype(int)
        steps = np.arange(0.15, self.probe_range, self.probe_step)
        dist = np.broadcast_to(steps, (k, len(steps)))
        mask = dist <= (r[sel, None] - 0.2)
        px = lx + dist * ux[sel, None]
        py = ly + dist * uy[sel, None]
        return hits, (px, py, mask)

    def field_at(self, wx, wy):
        ox, oy, res, w, h = self.map_info
        ix = np.floor((wx - ox) / res).astype(np.int64)
        iy = np.floor((wy - oy) / res).astype(np.int64)
        inside = (ix >= 0) & (ix < w) & (iy >= 0) & (iy < h)
        d = np.full(ix.shape, 10.0, dtype=np.float32)
        d[inside] = self.field[iy[inside], ix[inside]]
        return d

    def score_many(self, X, Y, YAW, scan):
        # 여러 자세(X, Y, YAW 배열)의 점수
        #   끝점이 지도 벽과 겹치는 정도 (0~1)
        #   - free_weight x (빔이 지도의 벽을 뚫고 지나간 빔 비율)  <- 비슷한 모양의 엉뚱한 곳 걸러냄
        #     (지도에 없는 장애물은 빔을 일찍 멈추게 할 뿐 벽을 뚫게 하지는 않으므로 맞는 자리는 감점 없음)
        hits, probes = scan
        X = np.asarray(X, dtype=float)[:, None]
        Y = np.asarray(Y, dtype=float)[:, None]
        c = np.cos(np.asarray(YAW, dtype=float))[:, None]
        s_ = np.sin(np.asarray(YAW, dtype=float))[:, None]
        d = self.field_at(X + c * hits[None, :, 0] - s_ * hits[None, :, 1],
                          Y + s_ * hits[None, :, 0] + c * hits[None, :, 1])
        sc = np.mean(np.exp(-(d * d) / (2 * self.sigma ** 2)), axis=1)
        if probes is not None:
            px, py, mask = probes
            c3, s3 = c[:, :, None], s_[:, :, None]
            pd = self.field_at(X[:, :, None] + c3 * px[None] - s3 * py[None],
                               Y[:, :, None] + s3 * px[None] + c3 * py[None])
            through = np.any((pd < self.wall_dist) & mask[None], axis=2)
            sc = sc - self.free_weight * np.mean(through, axis=1)
        return sc

    def score(self, x, y, yaw, scan):
        return float(self.score_many([x], [y], [yaw], scan)[0])

    def candidates(self):
        if self.cands is not None:
            return self.cands
        ox, oy, res, w, h = self.map_info
        step = max(1, int(round(self.grid_step / res)))
        ok = self.free & (self.field >= self.min_clear)
        iy, ix = np.nonzero(ok[::step, ::step])
        cx = ox + (ix * step + 0.5) * res
        cy = oy + (iy * step + 0.5) * res
        bonus_yaw = None
        if self.path is not None:
            keep = np.zeros(len(cx), dtype=bool)
            near = np.zeros(len(cx), dtype=np.int64)
            for k in range(0, len(cx), 2000):
                dx = cx[k:k + 2000, None] - self.path[None, :, 0]
                dy = cy[k:k + 2000, None] - self.path[None, :, 1]
                dist = np.hypot(dx, dy)
                near[k:k + 2000] = np.argmin(dist, axis=1)
                keep[k:k + 2000] = dist.min(axis=1) <= self.path_band
            if keep.sum() > 20:
                cx, cy, near = cx[keep], cy[keep], near[keep]
                bonus_yaw = self.path_yaw[near]
        self.cands = (cx, cy, bonus_yaw)
        self.get_logger().info(f'위치 후보 {len(cx)}곳 준비'
                               + (' (global path 주변)' if bonus_yaw is not None else ' (지도 전체)'))
        return self.cands

    # ---------------- 지도 전체에서 찾기 ----------------
    def global_search(self):
        coarse = self.scan_points(self.n_coarse)
        fine = self.scan_points(self.n_fine, probes=True)
        if coarse is None or fine is None:
            return None
        cx, cy, byaw = self.candidates()
        if len(cx) == 0:
            return None
        t0 = time.time()
        pts = coarse[0]
        yaws = np.arange(0.0, 2 * np.pi, self.yaw_step)
        best = np.full((len(yaws), len(cx)), -1.0, dtype=np.float32)
        two_s2 = 2 * self.sigma ** 2
        for k, yaw in enumerate(yaws):
            c, s = math.cos(yaw), math.sin(yaw)
            px = c * pts[:, 0] - s * pts[:, 1]
            py = s * pts[:, 0] + c * pts[:, 1]
            d = self.field_at(cx[:, None] + px[None, :], cy[:, None] + py[None, :])
            sc = np.mean(np.exp(-(d * d) / two_s2), axis=1)
            if byaw is not None:
                sc = sc + self.heading_bonus * np.maximum(0.0, np.cos(wrap(yaw - byaw)))
            best[k] = sc

        # 상위 후보 (서로 0.3 m / 20도 이상 떨어진 것) -> 빈 공간 검사까지 넣어 정밀 탐색
        order = np.argsort(best, axis=None)[::-1]
        picked = []
        for flat in order[:2000]:
            k, i = np.unravel_index(flat, best.shape)
            x, y, yaw = cx[i], cy[i], yaws[k]
            if all(math.hypot(x - p[0], y - p[1]) > 0.3 or abs(wrap(yaw - p[2])) > math.radians(20)
                   for p in picked):
                picked.append((x, y, yaw))
            if len(picked) >= self.n_refine:
                break

        offs = np.arange(-0.075, 0.0751, 0.025)
        dyaws = np.radians(np.arange(-6.0, 6.01, 1.5))
        DX, DY, DYAW = [g.ravel() for g in np.meshgrid(offs, offs, dyaws, indexing='ij')]
        results = []
        hits_only = (fine[0], None)
        for x0, y0, yaw0 in picked:
            # 1단계: 끝점만으로 주변 441 자세 -> 상위 12개만 2단계(빈 공간 검사 포함)
            sc1 = self.score_many(x0 + DX, y0 + DY, yaw0 + DYAW, hits_only)
            top = np.argsort(sc1)[-12:]
            sc = self.score_many(x0 + DX[top], y0 + DY[top], yaw0 + DYAW[top], fine)
            j = int(top[int(np.argmax(sc))])
            raw, x, y, yaw = float(np.max(sc)), x0 + DX[j], y0 + DY[j], yaw0 + DYAW[j]
            bonus = 0.0
            if byaw is not None:
                q = int(np.argmin(np.hypot(self.path[:, 0] - x, self.path[:, 1] - y)))
                bonus = self.heading_bonus * max(0.0, math.cos(wrap(yaw - self.path_yaw[q])))
            results.append((raw + bonus, raw, float(x), float(y), float(wrap(yaw))))
        results.sort(reverse=True)
        self.get_logger().info(f'지도 전체 탐색 {time.time() - t0:.1f}초: 최고 점수 {results[0][1]:.2f}'
                               + (f', 2위 {results[1][1]:.2f}' if len(results) > 1 else ''))
        return results

    # ---------------- 주기 ----------------
    def publish_ok(self, ok, force=False):
        # force=True: 라이다가 끊긴 경우처럼 위치와 상관없이 세워야 할 때
        if not ok and not force and not self.stop_when_lost and not self.require_localization:
            ok = True
        m = Bool()
        m.data = bool(ok)
        self.ok_pub.publish(m)

    def initialpose_cb(self, msg):
        # [추가] RViz 2D Pose Estimate (내가 보낸 것 제외) -> 그 자리를 새 기준으로, 위치 정상으로 보고 다시 감시
        if time.time() - self.sent_time < 0.5:
            return
        p = msg.pose.pose
        pose = (p.position.x, p.position.y, yaw_of(p.orientation))
        self.lost = False
        self.bad_count = 0
        self.ever_ok = True
        self.lost_pose = pose
        self.lost_odom = self.odom_pose()
        self.settle_until = time.time() + self.settle_time
        self.publish_ok(not self.require_localization)
        self.get_logger().info(f'수동 위치 지정 (2D Pose Estimate): x={pose[0]:.2f} y={pose[1]:.2f} '
                               f'방향={math.degrees(pose[2]):.0f}도 -> 이 자리 기준으로 감시')

    def send_pose(self, x, y, yaw):
        self.sent_time = time.time()
        m = PoseWithCovarianceStamped()
        m.header.frame_id = self.map_frame
        m.header.stamp = self.get_clock().now().to_msg()
        m.pose.pose.position.x = float(x)
        m.pose.pose.position.y = float(y)
        m.pose.pose.orientation.z = math.sin(yaw / 2.0)
        m.pose.pose.orientation.w = math.cos(yaw / 2.0)
        cov = [0.0] * 36
        cov[0] = cov[7] = 0.04 ** 2
        cov[35] = math.radians(4.0) ** 2
        m.pose.covariance = cov
        self.pose_pub.publish(m)

    def good_enough(self):
        # 채택/복귀 기준: accept_min, 단 '잃음' 판정 기준(lost_floor, 평소의 lost_ratio)보다는 낮지 않게
        return max(self.accept_min, self.lost_floor, self.lost_ratio * self.typical)

    def near_search(self, pose):
        # 지금 위치 +-near_xy, +-near_yaw 안에서 가장 잘 맞는 자리 -> (점수, x, y, yaw)
        fine = self.scan_points(self.n_fine, probes=True)
        if fine is None:
            return None
        offs = np.arange(-self.near_xy, self.near_xy + 1e-6, self.near_step)
        dyaws = np.arange(-self.near_yaw, self.near_yaw + 1e-6, self.near_yaw_step)
        DX, DY, DYAW = [g.ravel() for g in np.meshgrid(offs, offs, dyaws, indexing='ij')]
        X, Y, YAW = pose[0] + DX, pose[1] + DY, pose[2] + DYAW
        # 끝점만으로 전체(약 9000 자세) -> 상위 40개만 빈 공간 검사까지 넣어 점수
        sc1 = np.empty(len(X), dtype=np.float32)
        for k in range(0, len(X), 2000):
            sc1[k:k + 2000] = self.score_many(X[k:k + 2000], Y[k:k + 2000], YAW[k:k + 2000],
                                              (fine[0], None))
        top = np.argsort(sc1)[-40:]
        sc = self.score_many(X[top], Y[top], YAW[top], fine)
        j = int(top[int(np.argmax(sc))])
        return float(np.max(sc)), float(X[j]), float(Y[j]), float(wrap(YAW[j]))

    def reach_limit(self, anchor_odom=None):
        # 기준 자리(잃은 자리)에서 옮길 수 있는 최대 거리 = 그 뒤 odom 이동 거리 + far_limit
        anchor_odom = self.lost_odom if anchor_odom is None else anchor_odom
        o = self.odom_pose()
        moved = 0.0
        if o is not None and anchor_odom is not None:
            moved = math.hypot(o[0] - anchor_odom[0], o[1] - anchor_odom[1])
        return moved + self.far_limit

    def too_far(self, x, y, anchor=None, anchor_odom=None):
        anchor = self.lost_pose if anchor is None else anchor
        return (anchor is not None
                and math.hypot(x - anchor[0], y - anchor[1]) > self.reach_limit(anchor_odom))

    def try_relocate(self, pose, sc, reason):
        # 반환: 'moved' / 'same' / 'none'
        # [수정] 1) 항상 지금 위치 근처부터 찾음 (차는 순간이동하지 않으므로 진짜 위치는 대부분 바로 옆)
        #        2) 정상일 때 확인('더 잘 맞는 위치 발견')은 근처만 고침 -> 먼 곳으로 절대 안 옮김
        #        3) 위치를 잃었을 때도 잃은 자리에서 'odom 이동 + far_limit' 넘는 먼 후보는
        #           근처 최고 점수보다 far_margin 이상 높을 때만 채택
        #        (new_q2_map 은 칸막이 중심 180도 대칭: 아래 직선 실제 자리와 위 직선 쌍둥이 자리가 같은 점수
        #         -> 서 있는데도 위/아래로 순간이동했음, 12/13 run_1554)
        lost = reason == '위치 잃음'
        moving_lost = lost and self.lost_while_moving
        if lost:
            anchor, anchor_odom = self.lost_pose, self.lost_odom
        else:
            anchor, anchor_odom = pose, self.odom_pose()
        best_near = sc

        o0 = self.odom_pose()
        near = self.near_search(pose)
        if near is not None:
            o1 = self.odom_pose()
            nraw = near[0]
            best_near = max(best_near, nraw)
            nx, ny, nyaw = self.apply_motion(near[1:], o0, o1)
            npose = self.apply_motion(pose, o0, o1)
            # [추가] 처음 켰을 때(아직 한 번도 안 잡힘)는 예전 기준 0.35 (초기 위치가 틀렸을 때 근처 엉뚱한 곳에 굳는 것 방지)
            near_ok = (nraw >= self.good_enough() or (
                nraw >= max(0.22, self.near_min_ratio * self.typical) and nraw >= sc + self.near_gain)) \
                and (self.ever_ok or nraw >= self.far_accept_min)
            if near_ok and not self.too_far(nx, ny, anchor, anchor_odom):
                if nraw <= sc + self.accept_gain:
                    if lost:
                        self.get_logger().info(f'근처 탐색: 지금 위치가 맞음 (근처 최고 {nraw:.2f}, 지금 {sc:.2f})')
                    return 'same'
                self.get_logger().info(
                    f'근처 탐색: 위치 바로잡음 x={nx:.2f} y={ny:.2f} 방향={math.degrees(nyaw):.0f}도 '
                    f'({math.hypot(nx - npose[0], ny - npose[1]):.2f} m, '
                    f'{math.degrees(wrap(nyaw - npose[2])):+.0f}도, 점수 {nraw:.2f}, 지금 {sc:.2f})')
                self.send_pose(nx, ny, nyaw)
                self.settle_until = time.time() + self.settle_time
                return 'moved'
        if not lost:
            # 정상일 때는 근처 보정만 (지도 전체 탐색으로 먼 곳에 옮기지 않음)
            return 'none'

        o0 = self.odom_pose()
        res = self.global_search()
        if not res:
            return 'none'
        limit = self.reach_limit(anchor_odom)
        far = [r for r in res if self.too_far(r[2], r[3], anchor, anchor_odom)]
        res_near = [r for r in res if not self.too_far(r[2], r[3], anchor, anchor_odom)]
        if res_near:
            best_near = max(best_near, max(r[1] for r in res_near))
        # [수정] 먼 후보: 위치가 한 번 잡힌 뒤에는 절대 채택 안 함 (12/13 run_1213_1612: 오른쪽 끝 실제 자리 0.27~0.33,
        #        왼쪽 위 쌍둥이 자리 0.47 -> 점수 차이로는 못 거름). 처음 켰을 때(아직 한 번도 안 잡힘)만
        #        근처 최고보다 far_margin 이상 높으면 채택
        far_ok = ([r for r in far if r[1] >= best_near + self.far_margin and r[1] >= self.far_accept_min]
                  if not self.ever_ok else [])
        if far and not far_ok:
            self.get_logger().info(f'잃은 자리에서 {limit:.1f} m 넘는 후보 {len(far)}개 제외 '
                                   f'(가장 높은 것 x={far[0][2]:.2f} y={far[0][3]:.2f} 점수 {far[0][1]:.2f}, '
                                   f'근처 최고 {best_near:.2f}) - 손으로 옮겼으면 2D Pose Estimate 로 지정')
        res = sorted(res_near + far_ok, key=lambda r: r[0], reverse=True)
        if not res:
            return 'none'
        total, raw, x, y, yaw = res[0]
        # [추가] 탐색(약 0.7초) 동안 차가 움직인 만큼 찾은 자리와 지금 자리를 같이 옮겨서 비교/전송
        o1 = self.odom_pose()
        x, y, yaw = self.apply_motion((x, y, yaw), o0, o1)
        pose = self.apply_motion(pose, o0, o1)
        same = math.hypot(x - pose[0], y - pose[1]) < 0.3 and abs(wrap(yaw - pose[2])) < math.radians(20)
        # [수정] 가까운 곳이라도 확실히 더 잘 맞으면 고침 (실측: 0.2~0.3 m 어긋난 채로 '같은 위치'라며 그대로 둠
        #        -> 벽이 장애물로 보여 회피 모드에 갇힘)
        if same and raw <= sc + self.accept_gain:
            return 'same'
        # [수정] 방향이 turn_block(45도) 넘게 바뀌는 자리는 위치가 한 번 잡힌 뒤에는 시간과 상관없이 안 옮김
        #        (기존: 달리다 잃었을 때 6초만 막음 -> 6초 지나 서 있는 동안 180도 뒤집힌 쌍둥이 자리로 옮겼음)
        if (self.ever_ok or moving_lost) and abs(wrap(yaw - pose[2])) > self.turn_block:
            self.get_logger().info(f'잃음: 방향이 {math.degrees(wrap(yaw - pose[2])):+.0f}도 바뀌는 자리 '
                                   f'(x={x:.2f} y={y:.2f} 점수 {raw:.2f}) -> 안 옮김')
            return 'none'
        if raw >= (self.good_enough() if self.ever_ok else self.far_accept_min) and raw > sc + self.accept_gain:
            self.get_logger().info(f'{reason}: 새 위치 x={x:.2f} y={y:.2f} 방향={math.degrees(yaw):.0f}도 '
                                   f'(점수 {raw:.2f}, 지금 {sc:.2f}) -> AMCL 다시 시작')
            self.send_pose(x, y, yaw)
            self.settle_until = time.time() + self.settle_time
            return 'moved'
        self.get_logger().info(f'확실한 위치를 못 찾음 (최고 {raw:.2f}, 기준 {self.good_enough():.2f}) -> 다시 시도')
        return 'none'

    def tick(self):
        if self.field is None:
            return
        now = time.time()
        if now - self.scan_time > self.scan_max_age:
            # 라이다가 끊김 (차를 들었거나 센서 재시작) -> 오래된 스캔으로 판단하지 않음
            if self.lost or self.require_localization:
                self.publish_ok(False, force=True)
            return
        pts = self.scan_points(self.n_fine, probes=True)
        pose = self.robot_pose()
        if pts is None or pose is None:
            if self.require_localization:
                self.publish_ok(False)
            return
        sc = self.score(pose[0], pose[1], pose[2], pts)

        if now < self.settle_until:
            self.publish_ok(not self.lost and not self.require_localization)
            return

        moving = self.update_moving(now)
        self.moving_now = moving

        if self.lost:
            bad = sc < self.good_enough()
        else:
            bad = sc < max(self.lost_floor, self.lost_ratio * self.typical)

        if not bad:
            self.bad_count = 0
            if self.lost:
                self.lost = False
                self.get_logger().info(f'위치 다시 잡힘 (점수 {sc:.2f}) -> 주행 재개')
            else:
                self.typical = 0.95 * self.typical + 0.05 * sc
                self.ever_ok = True
        else:
            self.bad_count += 1
            need = self.lost_count_need_moving if moving else self.lost_count_need
            if not self.lost and self.bad_count >= need:
                self.lost = True
                self.lost_since = now
                self.lost_while_moving = moving
                self.lost_pose = pose
                self.lost_odom = self.odom_pose()
                self.get_logger().warning(f'위치를 잃음 (점수 {sc:.2f}, 평소 {self.typical:.2f}) '
                                          + ('-> 정지하고 다시 찾음' if self.stop_when_lost else '-> 주행 계속, 근처부터 다시 찾음'))

        if self.lost and now - self.last_search >= self.search_interval:
            self.publish_ok(False)
            self.last_search = now
            if self.try_relocate(pose, sc, '위치 잃음') == 'same':
                # 가장 잘 맞는 곳이 지금 위치 -> 위치는 맞고 주변(사람, 물건) 때문에 점수만 낮음
                self.lost = False
                self.bad_count = 0
                self.typical = min(self.typical, max(sc, 0.2))
                self.get_logger().info(f'지금 위치가 가장 잘 맞음 (점수 {sc:.2f}) -> 위치 유지, 주행 계속')
        elif not self.lost and not moving and now - self.last_search >= self.verify_interval:
            # [수정] 서 있을 때만 (달리는 중 확인은 스캔/위치 시점 차이로 엉뚱한 자리로 옮기는 일이 있었음.
            #        차를 손으로 옮기는 경우는 서 있을 때라 그대로 잡힘)
            # 정상일 때도 가끔 확인: 근처에서 더 잘 맞는 자리가 있으면 고침 ([수정] 먼 곳으로는 안 옮김)
            self.last_search = now
            self.try_relocate(pose, sc, '더 잘 맞는 위치 발견')

        if now - self.last_log > 10.0 and not self.lost and not bad:
            self.last_log = now
            self.get_logger().info(f'위치 정상 (점수 {sc:.2f}, 평소 {self.typical:.2f})')
        if self.lost and not self.require_localization and now - self.lost_since > self.give_up_time:
            # 너무 오래 못 찾으면 계속 서 있지 않도록 주행은 허용 (찾기는 계속)
            self.get_logger().warning('위치를 아직 못 찾음 -> 주행은 다시 허용, 계속 찾는 중',
                                      throttle_duration_sec=3.0)
            self.publish_ok(True)
            return
        if self.require_localization and self.settle_until > now:
            self.publish_ok(False)
        else:
            self.publish_ok(not self.lost and (self.ever_ok or not self.require_localization))

def main(args=None):
    if args is None:
        args = list(sys.argv)
    rclpy.init(args=args)
    node = Relocalizer()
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
