#!/usr/bin/env python3
"""
LIMO racer node  (Lookahead + Controller + Local Planner)

  입력:  TF map->base_link (AMCL), /map (map_server), /scan, /odom
  출력:  /cmd_vel (Twist: linear.x = 속도[m/s], angular.z = yaw rate[rad/s])
         -> 조교님 ackermann_twist_adapter.py 가 조향각으로 변환해서 Gazebo로 보냄

  avoid:=false (Q1) : 레이싱 라인을 lookahead + pure pursuit 로 추종
  avoid:=true  (Q2) : 지도에 없는 LiDAR 점 = 장애물 -> 레이싱 라인 기준 좌우 오프셋 후보 경로
                      중 충돌 없고 비용이 가장 낮은 경로를 골라 추종

  디버그 토픽: /local_path, /lookahead_marker, /obstacle_points, /racer_status
"""
import math
import os
import sys
import threading
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from geometry_msgs.msg import Twist, PoseStamped, Point, PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String, Bool
from visualization_msgs.msg import Marker
from tf2_ros import Buffer, TransformListener

from limo_racing.racing_core import (RefPath, PurePursuit, StaticMap, ObstacleMemory,
                                     LocalPlanner, lookahead_point, lookahead_distance, wrap,
                                     gap_follow)
from limo_racing.global_path_publisher import load_raceline
from rclpy.parameter import Parameter
from limo_racing.env import REAL, workspace

WS = workspace()

# Real LIMO Pro defaults (export LIMO_REAL=1). Gazebo keeps the original values.
D = dict(v_max=0.8, a_lat_max=2.0, reverse_speed=0.3, reverse_time=1.5, wheelbase=0.24,
         rear_offset=0.12, v_tight=0.55, ld_min=0.45, ld_tight=0.5, max_steer=0.42, steer_gain=1.0, bumper=0.0, wall_margin=0.33)
if REAL:
    # tuned on the real LIMO Pro (2026-12-14): faster, sharper steering for avoidance.
    # max_steer 0.48 rad ~ LIMO Ackermann inner-wheel limit; steer_gain compensates understeer.
    # v_max 1.0 = LIMO top speed on straights; obstacles ahead slow it down (obs_slow_dist).
    D.update(v_max=1.0, a_lat_max=1.5, reverse_speed=0.15, reverse_time=1.5, wheelbase=0.20,
             rear_offset=0.10, v_tight=0.3, ld_min=0.3, ld_tight=0.3, max_steer=0.48, steer_gain=1.6,
             bumper=0.07, wall_margin=0.28)  # front bumper sticks out 7 cm, same width as the car


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class Racer(Node):
    def __init__(self):
        super().__init__('racer')
        try:  # Gazebo course: always use simulation time. Real LIMO: wall clock (no /clock)
            if not REAL and not self.get_parameter('use_sim_time').value:
                self.set_parameters([Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        except Exception:
            pass
        P = self.declare_parameter
        P('raceline_csv', os.path.join(WS, 'maps', 'exam_raceline.csv'))
        P('avoid', True)
        P('v_max', D['v_max'])            # 최고 속도 [m/s] (1.0까지 가능: -p v_max:=1.0)
        P('speed_scale', 1.0)      # 레이싱 라인 속도 프로파일 배율
        P('a_lat_max', D['a_lat_max'])        # 횡가속 제한 -> 곡률 기반 감속 [m/s^2]
        P('ld_min', D['ld_min'])   # lookahead 최소 [m]
        P('ld_max', 1.2)           # lookahead 최대 [m]
        P('ld_gain', 0.6)          # lookahead = ld_min + ld_gain * v
        P('ld_tight', D['ld_tight'])  # 좁은 틈/회피 중 lookahead [m] (짧을수록 경로를 바짝 따라감)
        P('reverse_speed', D['reverse_speed'])    # 막혔을 때 후진 속도 [m/s]
        P('reverse_time', D['reverse_time'])     # 후진 시간 [s]
        P('kp_lat', 0.0)           # 횡오차 P 보정 (곡률 단위, 0 = 순수 pure pursuit)
        P('kd_lat', 0.0)           # 횡오차 D 보정
        P('wheelbase', D['wheelbase'])
        P('rear_offset', D['rear_offset'])     # base_link -> 뒷바퀴축 거리
        P('max_steer', D['max_steer'])
        P('steer_gain', D['steer_gain'])  # 실제 회전이 명령보다 작을 때 보정 배율
        # local planner
        P('car_half_length', 0.17)
        P('car_half_width', 0.155)
        P('accel', 1.2)           # 가속 제한 [m/s^2] (부드럽게 출발/가속)
        P('decel', 2.5)           # 감속 제한 [m/s^2]
        P('steer_smooth', 0.3)    # 조향 저역통과 (0=그대로, 클수록 부드럽지만 늦게 꺾임)
        P('obs_slow_dist', 1.6)   # 진행 방향 이 거리 안에 장애물(지도에 없는 것, 상대 차 포함) -> 감속 [m]
        P('obs_near_speed', 0.35) # 장애물 바로 앞(obs_stop_dist)에서의 속도 [m/s]
        P('obs_stop_dist', 0.15)  # 범퍼 앞 이 거리 이내면 obs_near_speed 까지 감속 [m]
        P('bumper', D['bumper'])   # 앞 범퍼 돌출 길이 [m] (차 폭과 같음): 충돌 판정 사각형을 앞으로만 늘림
        P('hard_margin', 0.02)     # 장애물과 이보다 가까우면 충돌로 판단 [m]
        P('wall_hard_margin', 0.03)  # 벽과 이보다 가까우면 충돌로 판단 [m]
        P('want_clearance', 0.08)  # 장애물과 이만큼은 떨어지고 싶다 [m]
        P('max_offset', 0.8)       # 레이싱 라인에서 최대 횡 오프셋 [m]
        P('horizon', 2.5)          # local path 길이 [m] (짧으면 반응 빠름, 길면 판단이 안정적)
        P('offset_weight', 2.0)    # 레이싱 라인에서 벗어나는 것에 대한 비용 (클수록 작게 돌아 피함)
        P('offset_step', 0.1)      # 회피 후보 간격 [m] (0.1: 리모 CPU에서 계산 2.5배 빠름)
        P('v_tight', D['v_tight'])         # 좁은 틈 통과 속도 [m/s]
        P('avoid_trigger_clearance', 0.15)  # global path가 장애물에 이만큼 가까워지면 AVOID [m] (클수록 일찍 피함)
        P('wall_margin', D['wall_margin'])     # 지도 벽에서 이 거리 이내 LiDAR 점은 벽으로 간주 [m]
        P('obstacle_memory', 0.5)  # 장애물 점 기억 시간 [s] (짧을수록 움직이는 장애물의 잔상이 빨리 사라짐)
        P('debug_log', os.path.join(WS, 'racer_debug.jsonl'))        # 경로를 주면 플래너 상태를 JSON 줄로 기록 (문제 분석용)
        P('autostart', False)       # False: wait for `ros2 run limo_racing go` (/race_start)
        P('lost_offset', 1.5)      # raceline에서 이만큼 벗어나면 위치추정 이상으로 보고 LiDAR 보조 주행 [m]
        P('control_rate', 20.0)
        P('plan_rate', 10.0)       # local path 재계산 빈도 [Hz]
        P('map_frame', 'map')
        P('base_frame', 'base_link')
        P('cmd_topic', '/cmd_vel')
        P('odom_topic', '/odom')   # real LIMO: /odom (some drivers: /wheel/odom)
        g = lambda n: self.get_parameter(n).value

        if not os.path.isfile(g('raceline_csv')):
            raise SystemExit('raceline not found: %s\n -> run: ros2 run limo_racing make_raceline '
                             'maps/exam_map.yaml maps/exam_raceline.csv' % g('raceline_csv'))
        xy, v = load_raceline(g('raceline_csv'))
        self.ref = RefPath(xy, v * g('speed_scale'))
        self.avoid = bool(g('avoid'))
        self.v_max = float(g('v_max'))
        self.a_lat = float(g('a_lat_max'))
        self.ld = dict(ld_min=g('ld_min'), ld_max=g('ld_max'), k_v=g('ld_gain'))
        self.ld_tight = float(g('ld_tight'))
        self.steer_gain = float(g('steer_gain'))
        self.obs_slow, self.obs_near_v, self.obs_stop = g('obs_slow_dist'), g('obs_near_speed'), g('obs_stop_dist')
        self.obs_ahead = 9.0
        self.last_side = 0
        self.accel, self.decel, self.steer_a = g('accel'), g('decel'), g('steer_smooth')
        self.v_cmd, self.w_cmd = 0.0, 0.0
        self.rev_speed, self.rev_time = float(g('reverse_speed')), float(g('reverse_time'))
        self.blocked_since = None
        self.reverse_until = 0.0
        self.last_cmd_v = 0.0
        self.mode = 'GLOBAL'
        self.clear_since = None
        self.v_lim_plan = self.v_max
        self.enter_clear = float(g('avoid_trigger_clearance'))
        self.pp = PurePursuit(wheelbase=g('wheelbase'), rear_offset=g('rear_offset'),
                              max_steer=g('max_steer'), kp_lat=g('kp_lat'), kd_lat=g('kd_lat'))
        self.bumper = float(g('bumper'))
        self.fp_hl = g('car_half_length') + self.bumper / 2.0   # footprint half length incl. bumper
        self.fp_c = self.bumper / 2.0                            # footprint centre ahead of base_link
        self.fp_hw = g('car_half_width')
        self.laser_in_base = None
        self.lp_kwargs = dict(w_offset=g('offset_weight'), trans_lengths=(0.5, 0.8, 1.2), rejoin_len=0.8, holds=(None, 0.3, 0.6), half_length=self.fp_hl, half_width=g('car_half_width'), base_to_center=self.fp_c,
                              hard_margin=g('hard_margin'), wall_margin=g('wall_hard_margin'),
                              want_clear=g('want_clearance'),
                              offsets=np.arange(-g('max_offset'), g('max_offset') + 1e-6, g('offset_step')),
                              horizon=g('horizon'), v_max=self.v_max, v_tight=g('v_tight'),
                              kappa_max=0.98 * math.tan(g('max_steer')) / g('wheelbase'))
        self.wall_margin = g('wall_margin')
        self.mem_time = g('obstacle_memory')
        self.started = bool(g('autostart'))
        self.lost_offset = float(g('lost_offset'))
        self.scan_raw = None
        self.lidar_mode_since = None
        self.recover_since = None
        self.ready_logged = False
        self.debug_file = None
        if g('debug_log'):
            try:
                self.debug_file = open(g('debug_log'), 'w')
            except OSError:
                self.get_logger().warn('cannot write debug log: ' + g('debug_log'))
        self.map_frame, self.base_frame = g('map_frame'), g('base_frame')
        self.ctrl_dt = 1.0 / g('control_rate')
        self.plan_dt = 1.0 / g('plan_rate')

        self.static_map = None
        self.live_pts = None
        self.mem = None
        self.lp = None
        self.v_meas = 0.0
        self.hint = None
        self.local_path = None
        self.v_lim = self.v_max
        self.status = 'waiting'
        self.last_plan = 0.0
        self.last_pose_ok = 0.0
        self.last_pose = None      # short TF hiccup -> reuse last pose for up to 0.3 s
        self.odom_pose = None      # latest (x, y, yaw) in the odom frame
        self.good = None           # (map pose, odom pose, t) while localization was trusted
        self.lost_since = None
        self.last_reloc = -1e9
        self.oriented = False
        self.ever_started = False
        self.key_cmd = None        # set by the keyboard thread, handled in control()
        self.prev_i = None
        self.s_prog = 0.0
        self.lap_start = None
        self.laps = 0

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        map_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, map_qos)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Odometry, g('odom_topic'), self.on_odom, 10)
        self.create_subscription(Bool, '/race_start', self.on_start, 10)
        self.cmd_pub = self.create_publisher(Twist, g('cmd_topic'), 10)
        self.local_pub = self.create_publisher(Path, '/local_path', 1)
        self.la_pub = self.create_publisher(Marker, '/lookahead_marker', 1)
        self.obs_pub = self.create_publisher(Marker, '/obstacle_points', 1)
        self.status_pub = self.create_publisher(String, '/racer_status', 1)
        self.create_timer(self.ctrl_dt, self.control)
        # also publish the global path for RViz (/global_path)
        self.gpath_pub = self.create_publisher(Path, '/global_path', map_qos)
        self.init_pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 1)
        self.build_gpath()
        self.create_timer(1.0, self.publish_gpath)
        if sys.stdin is not None and sys.stdin.isatty():
            threading.Thread(target=self.keyboard_loop, daemon=True).start()
        self.get_logger().info('footprint: front %.2f m (bumper %.2f), rear %.2f m, half width %.2f m'
                               % (self.fp_c + self.fp_hl, self.bumper, self.fp_hl - self.fp_c, self.fp_hw))
        self.get_logger().info('steer: max_steer=%.2f rad, steer_gain=%.2f, lookahead min=%.2f tight=%.2f'
                               % (g('max_steer'), self.steer_gain, g('ld_min'), self.ld_tight))
        self.get_logger().info('racer [%s]: avoid=%s, v_max=%.2f, raceline %.2f m, waiting for /map and TF %s->%s'
                               % ('REAL' if REAL else 'SIM', self.avoid, self.v_max, self.ref.length,
                                  self.map_frame, self.base_frame))

    # ------------------------------------------------------------------ inputs
    def on_map(self, msg):
        info = msg.info
        data = np.array(msg.data, dtype=np.int16).reshape(info.height, info.width)
        occ = data >= 65
        free = (data >= 0) & (data <= 25)   # known free (inside the track); -1 = unknown
        self.static_map = StaticMap(occ, info.resolution, info.origin.position.x, info.origin.position.y,
                                    free=free)
        self.mem = ObstacleMemory(self.static_map, wall_margin=self.wall_margin, keep_time=self.mem_time)
        self.lp = LocalPlanner(self.ref, self.static_map, **self.lp_kwargs)
        self.get_logger().info('map received: %dx%d @ %.3f m' % (info.width, info.height, info.resolution))

    def on_start(self, msg):
        self.set_running(bool(msg.data))

    def set_running(self, run):
        if run and not self.started:
            # clean (re)start: forget recovery state from before the stop
            self.mode = 'GLOBAL'
            self.local_path = None
            self.hint = None
            self.reverse_until = 0.0
            self.blocked_since = None
            self.recover_since = None
            self.lost_since = None
            self.last_cmd_v = 0.0
            self.v_cmd, self.w_cmd = 0.0, 0.0
            if not self.ever_started:
                self.ever_started = True
                self.prev_i = None  # lap timer starts now
                self.s_prog = 0.0
                self.get_logger().info('GO! (lap timer started)')
            else:
                self.prev_i = None
                self.get_logger().info('GO! (restart)')
            self.started = True
        elif not run and self.started:
            self.started = False
            self.cmd_pub.publish(Twist())
            self.get_logger().info('STOP')

    def keyboard_loop(self):
        """Enter = GO, s + Enter = STOP (instant, no extra ROS node to start up)."""
        for line in sys.stdin:
            c = line.strip().lower()
            if c in ('', 'g', 'go'):
                self.key_cmd = True
            elif c in ('s', 'stop', 'q'):
                self.key_cmd = False

    def on_odom(self, msg):
        # The Gazebo ackermann plugin reports twist in the WORLD frame (vx, vy), not the body frame.
        # Project onto the heading -> correct signed forward speed in any driving direction
        # (also correct if a driver reports body-frame twist: vy ~ 0, yaw-projection still fine).
        t = msg.twist.twist.linear
        q = msg.pose.pose.orientation
        yaw = yaw_of(q)
        self.odom_pose = (msg.pose.pose.position.x, msg.pose.pose.position.y, yaw)
        v_world = t.x * math.cos(yaw) + t.y * math.sin(yaw)
        v_body = t.x
        # body-frame publishers: |v_body| matches speed; world-frame ones: projection does.
        speed = math.hypot(t.x, t.y)
        self.v_meas = v_world if abs(abs(v_world) - speed) < abs(abs(v_body) - speed) + 1e-6 else v_body

    def lookup(self, target, source, stamp=None):
        try:
            t = self.tf_buffer.lookup_transform(target, source, stamp if stamp is not None else Time())
        except Exception:
            if stamp is None:
                return None
            try:
                t = self.tf_buffer.lookup_transform(target, source, Time())
            except Exception:
                return None
        tr = t.transform
        return tr.translation.x, tr.translation.y, yaw_of(tr.rotation)

    def obstacle_speed(self, x, y, yaw):
        """Full speed on a clear track; slow down linearly when an obstacle (not a mapped wall:
        placed obstacles, the other car) is in the corridor ahead of the bumper."""
        self.obs_ahead = 9.0
        if self.mem is None:
            return self.v_max
        pts = self.mem.points()
        if not len(pts):
            return self.v_max
        c, s_ = math.cos(yaw), math.sin(yaw)
        dx, dy = pts[:, 0] - x, pts[:, 1] - y
        fx = c * dx + s_ * dy - (self.fp_c + self.fp_hl)      # distance in front of the bumper
        fy = -s_ * dx + c * dy
        side = 0.03 if self.mode == 'AVOID' else 0.12
        m = (fx > -0.05) & (np.abs(fy) < self.fp_hw + side)
        if not m.any():
            return self.v_max
        d = float(fx[m].min())
        self.obs_ahead = d
        if d >= self.obs_slow:
            return self.v_max
        a = max(0.0, (d - self.obs_stop) / max(self.obs_slow - self.obs_stop, 1e-3))
        return self.obs_near_v + (self.v_max - self.obs_near_v) * a

    def self_filter(self, r, ang, frame):
        """LiDAR hits on our own body / bumper -> inf (otherwise the bumper looks like an obstacle)."""
        if self.laser_in_base is None:
            self.laser_in_base = self.lookup(self.base_frame, frame)
            if self.laser_in_base is None:
                return r
        bx0, by0, byaw0 = self.laser_in_base
        bx = bx0 + r * np.cos(byaw0 + ang)
        by = by0 + r * np.sin(byaw0 + ang)
        inside = ((np.abs(bx - self.fp_c) < self.fp_hl + 0.02) & (np.abs(by) < self.fp_hw + 0.02)
                  & np.isfinite(r))
        if inside.any():
            r = r.copy()
            r[inside] = np.inf
        return r

    def on_scan(self, msg):
        n = len(msg.ranges)
        ang0 = msg.angle_min + msg.angle_increment * np.arange(n)
        r0 = self.self_filter(np.asarray(msg.ranges, dtype=float), ang0, msg.header.frame_id)
        self.scan_raw = (r0, ang0)
        if self.mem is None or not self.avoid:
            return
        pose = self.lookup(self.map_frame, msg.header.frame_id, Time.from_msg(msg.header.stamp))
        if pose is None:
            return
        ang, r = ang0, r0
        now = self.get_clock().now().nanoseconds * 1e-9
        self.mem.add_scan(now, r, ang, pose)
        # every valid LiDAR point (walls + obstacles) in map frame: real walls for collision checks,
        # so a slightly warped SLAM map cannot make a real gap look closed
        ok = np.isfinite(r) & (r > 0.15) & (r < 5.0)
        lx, ly, lyaw = pose
        self.live_pts = np.c_[lx + r[ok] * np.cos(lyaw + ang[ok]), ly + r[ok] * np.sin(lyaw + ang[ok])]

    # ----------------------------------------------------------------- control
    def stop(self, why):
        self.cmd_pub.publish(Twist())
        if self.status != why:
            self.get_logger().warn('stop: ' + why)
        self.status = why

    def control(self):
        if self.key_cmd is not None:
            run, self.key_cmd = self.key_cmd, None
            if run and self.static_map is not None:
                self.set_running(True)
            elif not run:
                self.set_running(False)
        if self.static_map is None:
            return self.stop('waiting for /map (map_server running?)')
        pose = self.lookup(self.map_frame, self.base_frame)
        now = self.get_clock().now().nanoseconds * 1e-9
        if pose is not None:
            self.last_pose, self.last_pose_ok = pose, now
        elif self.last_pose is not None and 0.0 <= now - self.last_pose_ok < 0.3:
            pose = self.last_pose   # brief TF gap on a busy LIMO: don't jump to LIDAR fallback
        if not self.started:
            if pose is not None and not self.oriented:
                i0, d0 = self.ref.project(pose[0], pose[1])
                if abs(d0) < self.lost_offset:
                    self.oriented = True
                    if abs(wrap(pose[2] - self.ref.yaw[i0])) > math.pi / 2:
                        self.reverse_ref()
                        self.get_logger().info('robot faces the other way -> raceline direction reversed')
            if pose is not None and not self.ready_logged:
                self.ready_logged = True
                self.get_logger().info('READY  ->  press ENTER here to GO   (s + ENTER = stop;  or: ros2 run limo_racing go)')
            self.cmd_pub.publish(Twist())
            self.status = 'READY' if pose is not None else 'waiting for localization'
            return
        if pose is None and self.mode != 'LIDAR' and self.hint is None:
            return self.stop('waiting for TF map->base_link (localization not running?)')
        if pose is not None:
            x, y, yaw = pose
            i, d = self.ref.project(x, y, self.hint)
            self.hint = i
            head_err = abs(wrap(yaw - self.ref.yaw[i]))
            if self.mode == 'AVOID' and self.local_path is not None:
                # while avoiding, being far from the raceline is intended: compare with the local path
                dev = float(np.min(np.hypot(self.local_path[:, 0] - x, self.local_path[:, 1] - y)))
                lost = dev > 0.45 or abs(d) > 1.2
            else:
                lost = abs(d) > self.lost_offset or head_err > 1.2
            pos_lost = abs(d) > self.lost_offset
            if not lost and self.mode != 'LIDAR' and self.odom_pose is not None:
                self.good = (pose, self.odom_pose, now)
        else:
            lost = True
            pos_lost = True

        # ---------------- auxiliary LiDAR-only driving (localization unreliable) ----------------
        if self.mode != 'LIDAR' and lost:
            self.mode = 'LIDAR'
            self.recover_since = None
            self.get_logger().warn('localization unreliable (%s) -> LIDAR fallback'
                                   % ('offset %.2f m' % d if pose is not None else 'no TF'))
        if self.mode == 'LIDAR':
            good = pose is not None and abs(d) < 0.3 and head_err < 0.5
            if good:
                if self.recover_since is None:
                    self.recover_since = now
                elif now - self.recover_since > 0.5:
                    self.mode = 'GLOBAL'
                    self.local_path = None
                    self.get_logger().info('localization recovered -> GLOBAL')
            else:
                self.recover_since = None
            if self.mode == 'LIDAR':
                if self.scan_raw is None:
                    return self.stop('LIDAR fallback: no /scan')
                # AMCL really lost (position / no TF) for > 1 s -> re-seed it (at most every 4 s)
                if pos_lost and not good:
                    if self.lost_since is None:
                        self.lost_since = now
                    elif now - self.lost_since > 1.0 and now - self.last_reloc > 4.0:
                        self.last_reloc = now
                        self.relocalize(now)
                else:
                    self.lost_since = None
                # crashed into something while in LIDAR mode -> back up too
                if now < self.reverse_until:
                    cmd = Twist()
                    cmd.linear.x = -self.rev_speed
                    self.cmd_pub.publish(cmd)
                    self.status = 'REVERSE'
                    return
                if self.last_cmd_v > 0.1 and abs(self.v_meas) < 0.03:
                    if self.blocked_since is None:
                        self.blocked_since = now
                    elif now - self.blocked_since > 1.5:
                        self.get_logger().warn('STUCK in LIDAR mode -> reversing %.1f s' % self.rev_time)
                        self.reverse_until = now + self.rev_time
                        self.blocked_since = None
                        self.last_cmd_v = 0.0
                        return
                else:
                    self.blocked_since = None
                v, kappa, _ = gap_follow(*self.scan_raw)
                cmd = Twist()
                cmd.linear.x = float(v)
                cmd.angular.z = float(v * kappa * self.steer_gain)
                self.cmd_pub.publish(cmd)
                self.last_cmd_v = float(v)
                self.status = 'LIDAR'
                if pose is not None:
                    self.lap_timer(i, now)
                s_ = String()
                s_.data = 'LIDAR (aux) v=%.2f kappa=%.2f' % (v, kappa)
                self.status_pub.publish(s_)
                return

        # ---------------- Obstacle detector + Local path planner ----------------
        # mode GLOBAL: follow the global raceline.
        # mode AVOID : an obstacle is close to the global path ahead -> follow the local path.
        L = None
        self.v_lim = self.v_max
        if self.avoid and self.lp is not None:
            if now - self.last_plan >= self.plan_dt or self.local_path is None or now < self.last_plan:
                self.last_plan = now
                obs = self.mem.points()
                self.local_path, self.v_lim_plan, _ = self.lp.plan(x, y, yaw, self.v_meas, obs, self.live_pts)
                L = self.lp.last
                if L.get('side', 0) != self.last_side:
                    if L.get('side', 0) != 0:
                        wl, wr = L['side_widths']
                        self.get_logger().info('obstacle ahead -> pass on the %s (free: left %.2f m, right %.2f m)'
                                               % ('LEFT' if L['side'] > 0 else 'RIGHT', wl, wr))
                    self.last_side = L.get('side', 0)
                # obstacle near the global path, or the global path would touch a REAL wall
                # (LiDAR) because the SLAM map is slightly warped -> follow a local path
                obstacle_on_global = (L['ref_clear'] < self.enter_clear) or (L['ref_wall'] < 0.0)
                if self.mode == 'GLOBAL' and obstacle_on_global:
                    self.mode = 'AVOID'
                    self.clear_since = None
                    self.get_logger().info('obstacle on global path at (%.2f, %.2f) -> AVOID' % (x, y))
                elif self.mode == 'AVOID':
                    rejoined = (not obstacle_on_global) and abs(d) < 0.12 and abs(L['offset']) < 1e-6
                    if rejoined:
                        if self.clear_since is None:
                            self.clear_since = now
                        elif now - self.clear_since > 0.4:
                            self.mode = 'GLOBAL'
                            self.lp.reset_side()
                            self.get_logger().info('back on global path at (%.2f, %.2f) -> GLOBAL' % (x, y))
                    else:
                        self.clear_since = None
                self.publish_debug(obs)
                if self.debug_file:
                    self.write_debug(now, x, y, yaw, obs)
            L = self.lp.last
            if self.mode == 'AVOID':
                self.v_lim = self.v_lim_plan
        if self.mode == 'AVOID':
            path, closed = self.local_path, False
        else:
            path, closed = self.ref.xy, True

        # recovery: stuck in front of something -> back up straight, then re-plan
        if now < self.reverse_until:
            cmd = Twist()
            cmd.linear.x = -self.rev_speed
            self.cmd_pub.publish(cmd)
            self.status = 'REVERSE'
            self.v_cmd = 0.0
            return
        pushing = self.last_cmd_v > 0.15 and abs(self.v_meas) < 0.03   # driving into something
        if (self.mode == 'AVOID' and L and L['status'] == 'blocked' and L['free_len'] < 0.6
                and abs(self.v_meas) < 0.1) or pushing:
            if self.blocked_since is None:
                self.blocked_since = now
            elif now - self.blocked_since > (1.5 if pushing else 1.0):
                self.get_logger().warn('%s at (%.2f, %.2f) -> reversing %.1f s (v_odom=%.2f)' % ('STUCK (commanded but not moving)' if pushing else 'path blocked', x, y, self.rev_time, self.v_meas))
                self.reverse_until = now + self.rev_time
                self.blocked_since = None
        else:
            self.blocked_since = None

        # lookahead point
        ld = lookahead_distance(max(self.v_meas, 0.3), **self.ld)
        if self.mode == 'AVOID' and L and (L['clearance'] < 0.12 or abs(L['offset']) > 0.2):
            ld = min(ld, self.ld_tight + 0.3 * max(self.v_meas, 0.0))
        rx, ry = self.pp.rear_axle(x, y, yaw)
        if closed:
            ri, _ = self.ref.project(rx, ry, i)
            target, _ = lookahead_point(self.ref.xy, ri, rx, ry, ld, closed=True)
        else:
            k0 = int(np.argmin(np.hypot(path[:, 0] - rx, path[:, 1] - ry)))
            target, _ = lookahead_point(path, k0, rx, ry, ld, closed=False)

        # pure pursuit
        kappa = self.pp.curvature(x, y, yaw, target, lat_err=d, dt=self.ctrl_dt)
        v_curv = math.sqrt(self.a_lat / max(abs(kappa), 1e-3))
        v = min(self.ref.v[i], self.v_lim, v_curv, self.v_max, self.obstacle_speed(x, y, yaw))
        # smooth: rate-limit speed, low-pass steering -> no jerky stop/go or twitching
        dv = v - self.v_cmd
        self.v_cmd += float(np.clip(dv, -self.decel * self.ctrl_dt, self.accel * self.ctrl_dt))
        self.v_cmd = max(self.v_cmd, 0.0)
        kappa_s = (1.0 - self.steer_a) * kappa + self.steer_a * self.w_cmd
        self.w_cmd = kappa_s
        v = self.v_cmd
        cmd = Twist()
        cmd.linear.x = float(v)
        cmd.angular.z = float(v * kappa_s * self.steer_gain)
        self.cmd_pub.publish(cmd)
        self.last_cmd_v = float(v)
        self.publish_lookahead(target)
        self.lap_timer(i, now)
        self.status = self.mode + (' (' + L['status'] + ')' if self.mode == 'AVOID' and L else '')
        s = String()
        s.data = '%s v=%.2f kappa=%.2f offset=%.2f' % (
            self.status, v, kappa, L['offset'] if (self.mode == 'AVOID' and L) else 0.0)
        self.status_pub.publish(s)

    def build_gpath(self):
        self.gpath_msg = Path()
        self.gpath_msg.header.frame_id = self.map_frame
        for px, py, pyaw in zip(self.ref.x[::2], self.ref.y[::2], self.ref.yaw[::2]):
            ps = PoseStamped()
            ps.header.frame_id = self.map_frame
            ps.pose.position.x, ps.pose.position.y = float(px), float(py)
            ps.pose.orientation.z, ps.pose.orientation.w = math.sin(pyaw / 2), math.cos(pyaw / 2)
            self.gpath_msg.poses.append(ps)

    def reverse_ref(self):
        """Drive the raceline the other way round (robot placed facing the opposite direction)."""
        self.ref = RefPath(self.ref.xy[::-1].copy(), self.ref.v[::-1].copy())
        if self.static_map is not None:
            self.lp = LocalPlanner(self.ref, self.static_map, **self.lp_kwargs)
        self.hint = None
        self.build_gpath()
        self.publish_gpath()

    def relocalize(self, now):
        """AMCL lost: re-seed it with (last trusted map pose) + (odometry moved since then).
        LiDAR odometry does not slip like wheels, so this is a good guess after a crash."""
        if self.good is None or self.odom_pose is None or now - self.good[2] > 30.0:
            return False
        (mx, my, myaw), (ox, oy, oyaw), _ = self.good
        nx, ny, nyaw = self.odom_pose
        c, s_ = math.cos(-oyaw), math.sin(-oyaw)             # odom motion in the old body frame
        dx, dy = c * (nx - ox) - s_ * (ny - oy), s_ * (nx - ox) + c * (ny - oy)
        dyaw = wrap(nyaw - oyaw)
        px = mx + math.cos(myaw) * dx - math.sin(myaw) * dy
        py = my + math.sin(myaw) * dx + math.cos(myaw) * dy
        pyaw = wrap(myaw + dyaw)
        _, d_pred = self.ref.project(px, py)
        if abs(d_pred) > 1.0:     # prediction is off the track too -> don't trust it
            return False
        m = PoseWithCovarianceStamped()
        m.header.frame_id = self.map_frame
        m.header.stamp = self.get_clock().now().to_msg()
        m.pose.pose.position.x, m.pose.pose.position.y = float(px), float(py)
        m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(pyaw / 2), math.cos(pyaw / 2)
        cov = [0.0] * 36
        cov[0] = cov[7] = 0.15 ** 2
        cov[35] = 0.25 ** 2
        m.pose.covariance = cov
        self.init_pub.publish(m)
        self.hint = None
        self.get_logger().warn('AMCL lost -> re-seeding pose from odometry: (%.2f, %.2f, %.0f deg)'
                               % (px, py, math.degrees(pyaw)))
        return True

    def publish_gpath(self):
        self.gpath_msg.header.stamp = self.get_clock().now().to_msg()
        self.gpath_pub.publish(self.gpath_msg)

    def lap_timer(self, i, now):
        if self.prev_i is not None:
            di = (i - self.prev_i) % self.ref.n
            if di > self.ref.n // 2:
                di -= self.ref.n
            self.s_prog += di * self.ref.ds
        else:
            self.lap_start = now
        self.prev_i = i
        if self.s_prog >= self.ref.length:
            self.s_prog -= self.ref.length
            self.laps += 1
            self.get_logger().info('LAP %d: %.2f s' % (self.laps, now - self.lap_start))
            self.lap_start = now

    # ----------------------------------------------------------------- debug
    def write_debug(self, now, x, y, yaw, obs):
        import json
        L = self.lp.last
        near = lambda P, r: [] if P is None or len(P) == 0 else \
            np.round(P[np.hypot(P[:, 0] - x, P[:, 1] - y) < r][::2], 3).tolist()
        rec = dict(t=round(now, 3), x=round(x, 3), y=round(y, 3), yaw=round(yaw, 3),
                   v=round(self.v_meas, 3), mode=self.mode, status=L['status'], offset=L['offset'],
                   clear=round(L['clearance'], 3), ref_clear=round(L['ref_clear'], 3),
                   ref_wall=round(L['ref_wall'], 3), free_len=L['free_len'], n_ok=L['n_ok'],
                   obs=near(obs, 3.5), live=near(self.live_pts, 2.5),
                   path=np.round(self.local_path[::3], 3).tolist())
        self.debug_file.write(json.dumps(rec) + '\n')
        self.debug_file.flush()

    def publish_lookahead(self, p):
        m = Marker()
        m.header.frame_id = self.map_frame
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns, m.id, m.type, m.action = 'lookahead', 0, Marker.SPHERE, Marker.ADD
        m.pose.position.x, m.pose.position.y = float(p[0]), float(p[1])
        m.pose.orientation.w = 1.0
        m.scale.x = m.scale.y = m.scale.z = 0.15
        m.color.r, m.color.a = 1.0, 1.0
        self.la_pub.publish(m)

    def publish_debug(self, obs):
        stamp = self.get_clock().now().to_msg()
        if self.local_path is not None:
            pm = Path()  # empty path in GLOBAL mode (RViz clears it)
            pm.header.frame_id = self.map_frame
            pm.header.stamp = stamp
            for x, y in (self.local_path if self.mode == 'AVOID' else []):
                ps = PoseStamped()
                ps.header = pm.header
                ps.pose.position.x, ps.pose.position.y = float(x), float(y)
                ps.pose.orientation.w = 1.0
                pm.poses.append(ps)
            self.local_pub.publish(pm)
        m = Marker()
        m.header.frame_id = self.map_frame
        m.header.stamp = stamp
        m.ns, m.id, m.type, m.action = 'obstacles', 0, Marker.POINTS, Marker.ADD
        m.pose.orientation.w = 1.0
        m.scale.x = m.scale.y = 0.05
        m.color.r, m.color.g, m.color.a = 1.0, 0.5, 1.0
        for x, y in obs[::2]:
            m.points.append(Point(x=float(x), y=float(y), z=0.1))
        self.obs_pub.publish(m)


def main():
    rclpy.init()
    node = Racer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.cmd_pub.publish(Twist())
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
