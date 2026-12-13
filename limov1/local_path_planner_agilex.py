#!/usr/bin/env python3
import math
import os
import sys

# [agilex LIMO (ROS1 Melodic) 전용] local_path_planner.py 를 그대로 쓰고 아래만 바꿈
#   python3 local_path_planner_agilex.py                    # 최고 속도 0.6 m/s 기준
#   python3 local_path_planner_agilex.py _v_max:=0.4         # pure_pursuit_agilex.py 와 같은 값으로
#   python3 local_path_planner_agilex.py _ackermann:=true    # 애커만 모드 직접 지정 (안 주면 /limo_status 로 자동 판단)
#   python3 local_path_planner_agilex.py _direction:=-1      # 경로를 반대 방향으로 (주행 노드에도 같은 값)
#   python3 local_path_planner_agilex.py _bumper:=0.0        # 앞 범퍼 길이 (m, 기본 0.07 = 범퍼 달린 상태, 떼면 0)
#
# 1) ROS2(rclpy) 대신 ROS1(rospy)로 실행 (ros1_compat.py 로 연결, 알고리즘 코드는 그대로)
# 2) 속도(접근 감속, 틈 통과, 회피 최고 속도)를 실제 로봇용으로 낮춤
# 3) _ackermann:=true 이면 회피 궤적을 애커만이 돌 수 있는 곡률 안으로 제한
# 장애물 감지 / 회피 판단 / 비상정지 / 후진 복구 / /avoid_status 형식은 local_path_planner.py 와 같음

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import ros1_compat  # noqa: E402
ros1_compat.install()

import rospy  # noqa: E402
from local_path_planner import ObstacleDWA  # noqa: E402
from avoid_relax import RelaxedAvoidMixin  # noqa: E402  회피 모드 진입/복귀 기준 완화 (실제 로봇용)

WHEELBASE = 0.2
MAX_STEER = 0.48
MAX_KAPPA = math.tan(MAX_STEER) / WHEELBASE


class AgilexPlanner(RelaxedAvoidMixin, ObstacleDWA):

    def __init__(self):
        super().__init__()

        v_max = float(self.declare_parameter('v_max', 0.6).value)

        # [추가] 진행 방향: 두 노드가 각자 켜질 때 로봇 방향으로 자동 판단하면 서로 다를 수 있음
        # (실측: 회피 노드 -1, 주행 노드 +1 -> 처음에 역주행 + 비상정지 + 후진 반복)
        # -> 둘 다 같은 값으로 고정. 기본 +1 (global_path.csv 순서), 반대로 돌려면 _direction:=-1
        self.path_direction = 1 if int(self.declare_parameter('direction', 1).value) >= 0 else -1
        self.auto_direction = False
        self.direction_fixed = True
        given = self.declare_parameter('ackermann', None).value
        if given is None:
            self.ackermann, mode = ros1_compat.detect_ackermann()
        else:
            self.ackermann, mode = bool(given), None

        # [추가] 앞 범퍼 (가로 22.5 cm, 앞으로 7 cm, 높이 3 cm)
        # 실제 LIMO 차체 32.2 x 22 cm, base_link 는 차체 가운데 -> 앞면 0.161 m
        # 범퍼까지 앞면 0.161 + 0.07 = 0.231 m, 여기에 Gazebo 와 같은 여유 약 4 cm -> front_length 0.27
        # 범퍼 폭(22.5 cm)은 차체 폭(22 cm)과 거의 같아서 half_width(0.15, 여유 포함)는 그대로
        # front_length 기준으로 정해지는 것들도 같이 앞으로 늘어남:
        #   회피 궤적 충돌 검사, 차체 앞 금지영역, 비상정지 영역, 앞쪽 여유에 따른 속도
        self.bumper = max(0.0, float(self.declare_parameter('bumper', 0.07).value))
        self.front_length = 0.161 + self.bumper + 0.04
        # 애커만으로 돌 때 범퍼 모서리가 그리는 반경 (차체 가운데 기준) + 여유
        self.rotate_clearance = math.hypot(self.front_length, self.half_width) + 0.02

        self.global_speed = v_max
        self.approach_speed = min(0.4, v_max)
        self.min_speed = 0.25
        self.local_speed = 0.25
        self.max_speed = min(0.5, v_max)
        self.local_max_speed = min(0.5, v_max)
        self.gap_max_speed = min(0.4, v_max)
        self.gap_speed = min(0.35, v_max)
        self.backup_speed = 0.10

        # [추가] 빠를수록 장애물 회피를 일찍 시작 (0.4 m/s 이하는 기존 그대로)
        # 애커만은 최소 회전 반경(약 0.38 m) 때문에 옆으로 비키는 데 거리가 필요하고,
        # 0.6 m/s 에서는 같은 반응 시간 동안 1.5배 더 가까워짐
        # (실측 agilex 0.6: 1.56 m 에서 감지했지만 비킬 거리가 부족해 비상정지 -> 후진 반복)
        extra = max(0.0, v_max - 0.4)
        # [수정 12/12] 덜 예민하게: 1.6 -> 1.3 (0.4 m/s 1.3 m, 0.6 m/s 1.6 m)
        self.avoid_start_dist = 1.3 + 1.5 * extra      # 회피 시작 거리: 0.6 m/s 에서 1.6 m
        self.approach_end_dist = 1.0 + 1.0 * extra     # 접근 감속이 끝나는 거리: 0.6 m/s 에서 1.2 m
        self.approach_start_dist = 2.0 + 1.0 * extra   # 접근 감속 시작 거리: 0.6 m/s 에서 2.2 m
        self.slow_dist = max(self.slow_dist, self.approach_start_dist)

        # [추가] LIMO 컴퓨터(Jetson Nano)는 노트북보다 계산이 10배쯤 느림
        # (실측: 1회 계산 중앙 518 ms, 상위 10% 1초 이상 -> 상태 신호가 늦어 pure_pursuit 가 가다 서다 반복)
        # -> 계산량 줄이기 (실제 코스는 폭 1.6 m 이상의 넓은 방이라 거친 격자로도 충분)
        self.grid_res = 0.10                 # 격자 0.05 -> 0.10 m (칸 수 1/4)
        self.grid_half = 2.0                 # 격자 범위 로봇 중심 ±2.4 -> ±2.0 m
        self.s_curve_min_omega = 99.0        # 꺾었다가 펴는(S자) 추가 후보 끄기 (후보 수 약 1/3)
        self.omega_samples = [i * 0.1 for i in range(-13, 14)]   # 애커만 최대 회전(약 1.3 rad/s) 범위만
        # 계산이 늦어도 '센서 오래됨'으로 멈추지 않게 기다리는 시간 늘리기
        self.odom_timeout = 1.5
        self.scan_timeout = 1.5

        # [추가] 실제 라이다는 장애물 점이 매 프레임 조금씩 흔들려서 감지가 끊겼다 이어짐
        # (실측: 회피로 바꾼 지 1초도 안 돼 일반 주행 복귀 -> 다시 회피 반복)
        # -> 장애물이 한 번 보이면 1.5초 동안은 회피 모드 유지 (Gazebo 는 0.4초)
        self.avoid_hold_time = 1.5

        self.get_logger().info(
            f'agilex LIMO (ROS1) 모드: 최고 속도 {v_max:.2f} m/s, '
            + (f'애커만 (회피 궤적 최대 곡률 {MAX_KAPPA:.2f} 1/m)' if self.ackermann else '차동')
            + (f' (motion_mode={mode} 자동 판단)' if mode is not None else '')
            + f', 범퍼 {self.bumper * 100:.0f} cm (차체 앞면 판정 {self.front_length:.2f} m)'
        )

    def robot_pose(self):
        return ros1_compat.tf_robot_pose(self)

    # ---------------- 장애물 기억 (실제 라이다용) ----------------
    # 이 LIMO 라이다는 빔의 약 절반이 값 없음(0)으로 돌아오고, 장애물에 다가갈수록 점이 사라지는 경우가 있음
    # (실측: 1.5 m 에서 48개 -> 0.7 m 에서 4개 -> 0.3 m 에서 0개, '지나갔다'고 판단해 그대로 부딪힘)
    # 기존 사각지대 기억은 라이다 시야 안의 점을 바로 지워서 이 경우를 못 막음
    # -> 한 번 본 장애물 점을 persist_time 동안 기억하고,
    #    그 방향의 빔이 그 점보다 멀리까지 실제로 돌아왔을 때만(= 그 자리가 비었음) 지움
    #    빔이 값 없음(0/inf)이면 지우지 않음
    persist_time = 3.0          # 기억 시간 (s)
    persist_range = 2.5         # 로봇에서 이 거리 안의 점만 기억 (m)
    persist_clear_margin = 0.15 # 빔이 점보다 이만큼 더 멀리 돌아오면 지움 (m)

    def _persist_update(self, x, y, yaw, obstacles):
        import numpy as np
        now = self.now()
        mem = getattr(self, '_persist', np.zeros((0, 3)))
        msg = self.scan

        if len(mem):
            mem = mem[(now - mem[:, 2] <= self.persist_time)
                      & (np.hypot(mem[:, 0] - x, mem[:, 1] - y) <= self.persist_range + 0.3)]

        if len(mem) and msg is not None and len(msg.ranges):
            lx = x + math.cos(yaw) * self.lidar_x - math.sin(yaw) * self.lidar_y
            ly = y + math.sin(yaw) * self.lidar_x + math.cos(yaw) * self.lidar_y
            d = np.hypot(mem[:, 0] - lx, mem[:, 1] - ly)
            a = np.arctan2(mem[:, 1] - ly, mem[:, 0] - lx) - (yaw + self.lidar_yaw)
            a = np.arctan2(np.sin(a), np.cos(a))
            idx = np.round((a - msg.angle_min) / msg.angle_increment).astype(int)
            inside = (idx >= 0) & (idx < len(msg.ranges))
            r = np.full(len(mem), np.nan)
            r[inside] = np.asarray(msg.ranges, dtype=float)[idx[inside]]
            valid = np.isfinite(r) & (r > max(msg.range_min, 0.05)) & (r < msg.range_max)
            cleared = valid & (r > d + self.persist_clear_margin)
            mem = mem[~cleared]

        if len(obstacles):
            cur = obstacles[np.hypot(obstacles[:, 0] - x, obstacles[:, 1] - y) <= self.persist_range]
            if len(cur):
                mem = np.vstack((mem, np.c_[cur, np.full(len(cur), now)]))

        if len(mem):
            mem = mem[np.argsort(-mem[:, 2])]
            key = np.floor(mem[:, :2] / 0.04).astype(np.int64)
            _, keep = np.unique(key, axis=0, return_index=True)
            mem = mem[keep]

        self._persist = mem
        return mem[:, :2]

    def update_blind_memory(self, x, y, yaw, obstacles):
        # 기존 사각지대 기억(시야 밖) + 기억한 장애물 점 -> 회피 경로 계산과 비상정지 판단에 사용
        import numpy as np
        base = super().update_blind_memory(x, y, yaw, obstacles)
        self._persist_pts = self._persist_update(x, y, yaw, obstacles)
        if len(self._persist_pts):
            return np.vstack((base, self._persist_pts)) if len(base) else self._persist_pts
        return base

    def update_avoidance(self, x, y, yaw, obstacles, path_ok, blind=None):
        # 장애물 감지(경로 위 장애물 판단)에도 기억한 점을 포함
        import numpy as np
        mem = getattr(self, '_persist_pts', None)
        if mem is not None and len(mem):
            obstacles = np.vstack((obstacles, mem)) if len(obstacles) else mem
        return super().update_avoidance(x, y, yaw, obstacles, path_ok, blind)

    def rollout(self, x, y, yaw, omega, speed, switch=None, omega2=0.0):
        if self.ackermann:
            limit = abs(speed) * MAX_KAPPA
            omega = max(-limit, min(limit, omega))
            omega2 = max(-limit, min(limit, omega2))
        return super().rollout(x, y, yaw, omega, speed, switch=switch, omega2=omega2)


def main():
    AgilexPlanner()
    rospy.spin()


if __name__ == '__main__':
    main()
