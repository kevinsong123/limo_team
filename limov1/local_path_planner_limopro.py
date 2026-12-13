import math
import os
import sys

import rclpy

# [LIMO Pro (실제 로봇, 애커만 조향) 전용] local_path_planner.py 를 그대로 쓰고 아래만 바꿈
#   python3 local_path_planner_limopro.py                             # 최고 속도 0.6 m/s 기준
#   python3 local_path_planner_limopro.py --ros-args -p v_max:=0.4     # pure_pursuit_limopro.py 와 같은 값으로
#
# 1) 회피 후보 궤적을 애커만이 실제로 돌 수 있는 곡률(최대 조향 0.48 rad, 축간거리 0.2 m
#    -> 최소 회전 반경 약 0.38 m) 안으로 제한 (제자리 회전처럼 급한 원호는 만들지 않음)
# 2) 속도(접근 감속, 틈 통과, 회피 최고 속도)를 실제 로봇용으로 낮춤
# 3) use_sim_time 기본값 false
# 장애물 감지 / 회피 판단 / 비상정지 / 후진 복구 / /avoid_status 형식은 local_path_planner.py 와 같음
# (후진 복구의 제자리 회전 명령은 pure_pursuit_limopro.py 가 '천천히 후진하며 회전'으로 바꿔 실행)

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from local_path_planner import ObstacleDWA  # noqa: E402
from avoid_relax import RelaxedAvoidMixin  # noqa: E402  회피 모드 진입/복귀 기준 완화 (실제 로봇용)
from odom_fix import FilteredOdomMixin  # noqa: E402  /odometry/filtered 사용 (TF 와 같은 오도메트리)

WHEELBASE = 0.2
MAX_STEER = 0.48
# [수정 12/13] 이론값 tan(0.48)/0.2 = 2.6 -> 실측 1.3 (최소 회전 반경 0.38 -> 약 0.77 m)
# (처음 2.14 로 했으나 그건 /odom 값 = 드라이버가 명령으로 계산한 값. 실제(/odometry/filtered, AMCL 방향 변화)는
#  최대 조향에서 곡률 1.14~1.26, p90 1.55 -> 회피 궤적이 실제보다 많이 도는 것으로 계산돼 덜 돌아 장애물과 겹쳤음)
# 이렇게 하면 최대로 꺾어도 못 피하는 방향은 일찍 버리고, 더 일찍/더 크게 도는 궤적을 고름
MAX_KAPPA_THEORY = math.tan(MAX_STEER) / WHEELBASE
# [수정 12/13 저녁] 1.3 -> 2.2: limo_base 드라이버 안쪽 바퀴 제한 28도 -> 42도(조종기와 같게)로 바꾼 뒤 실측
#  (run_1213_1745: 끝까지 꺾을 때 모터 보드 보고 곡률 3.27, 실제(/odometry/filtered) 곡률 중간값 2.29)
#  드라이버 원본: ~/limo_driver.h.orig (max_inner_angle_ = 0.48869)
MAX_KAPPA = 2.2                                   # 최대 곡률 (1/m), 실측


class LimoProPlanner(FilteredOdomMixin, RelaxedAvoidMixin, ObstacleDWA):

    def __init__(self):
        super().__init__()

        v_max = float(self.declare_parameter('v_max', 1.0).value)   # [수정 12/13] 기본 최고 속도 0.6 -> 1.0
        self.require_rear_view = bool(os.environ.get('LIMO_REAL_SESSION'))

        # [추가] 진행 방향 고정: 트랙은 반시계 방향(+1)으로 돎 (12/12 사용자 확인)
        # (자동 결정은 출발 위치가 반대 방향으로 잡히면 -1 로 정해짐 -> 위치를 바로잡는 순간 경로가 뒤쪽 -> 후진 반복.
        #  12/12 실측: -1 로 정해진 주행 4번 모두 후진 반복, +1 은 정상 주행)
        # 반대로 돌 때: --ros-args -p direction:=-1
        d = int(self.declare_parameter('direction', 1).value)
        self.path_direction = 1 if d >= 0 else -1
        self.auto_direction = False
        self.get_logger().info(f'경로 진행 방향 고정: path_direction={self.path_direction} '
                               f'({"반시계" if self.path_direction > 0 else "시계"} 방향, 바꾸려면 -p direction:=-1)')

        # 속도 (pure_pursuit_limopro.py 와 맞춤)
        self.global_speed = v_max                # 접근 감속 시작 속도
        # [수정 12/13] 회피 속도 올림 (사용자: 회피할 때 너무 느림)
        self.approach_speed = min(0.8, v_max)    # 장애물 앞 속도 0.4 -> 0.8
        self.min_speed = 0.5                     # 0.25 -> 0.5
        self.local_speed = 0.5                   # 틈 통과 최저 속도 0.25 -> 0.5
        self.max_speed = min(0.9, v_max)         # 0.5 -> 0.9
        self.local_max_speed = min(0.9, v_max)   # 0.5 -> 0.9
        self.gap_max_speed = min(0.7, v_max)     # 0.4 -> 0.7
        self.gap_speed = min(0.6, v_max)         # 0.35 -> 0.6
        self.backup_speed = 0.10
        if self.require_rear_view:
            self.min_speed = min(self.min_speed, v_max)
            self.local_speed = min(self.local_speed, v_max)

        # [추가] 빠를수록 장애물 회피를 일찍 시작 (0.4 m/s 이하는 기존 그대로)
        # 애커만은 최소 회전 반경(약 0.38 m) 때문에 옆으로 비키는 데 거리가 필요하고,
        # 0.6 m/s 에서는 같은 반응 시간 동안 1.5배 더 가까워짐
        # (실측 agilex 0.6: 1.56 m 에서 감지했지만 비킬 거리가 부족해 비상정지 -> 후진 반복)
        extra = max(0.0, v_max - 0.4)
        # [수정 12/12] 덜 예민하게: 1.6 -> 1.3 (0.4 m/s 1.3 m, 0.6 m/s 1.6 m)
        # [수정 12/13] 1.3 -> 1.7: 애커만은 감속해도 회전 반경(0.47 m)이 그대로라 일찍 꺾기 시작해야 함
        # (run_1213_1704: 오른쪽 끝 코너 장애물, 1.40 m 에서 LOCAL -> 2.3~5.6초 왼쪽 최대 조향으로도 덜 돌아 오른쪽이 겹침)
        self.avoid_start_dist = 1.7 + 1.5 * extra      # 회피 시작 거리: 0.4 m/s 1.7 m, 0.6 m/s 2.0 m
        self.approach_end_dist = 1.0 + 1.0 * extra     # 접근 감속이 끝나는 거리: 0.6 m/s 에서 1.2 m
        self.approach_start_dist = 2.0 + 1.0 * extra   # 접근 감속 시작 거리: 0.6 m/s 에서 2.2 m
        # [추가 12/13] 최고 속도 1.0 이면 회피 시작(2.6 m)과 감속 시작(2.6 m)이 같아져 감속 구간이 없어짐
        #  -> 감속은 회피 시작보다 최소 0.5 m 앞에서 시작 (1.0 m/s: 3.1 m 부터 감속, 2.6 m 에서 회피)
        self.approach_start_dist = max(self.approach_start_dist, self.avoid_start_dist + 0.5)
        self.slow_dist = max(self.slow_dist, self.approach_start_dist)

        # [추가 12/13] 회피할 때 차체 옆 최소 여유 5 cm -> 10 cm
        # (run_1213_1639: 회피 경로가 벽 쪽 물건에 차체 18~21 cm 로 붙어 가다 오른쪽 앞 모서리가 걸침)
        #  - hard_margin: DWA 궤적이 차체에서 이 거리 안으로 장애물에 다가가면 탈락
        #  - inflate: 격자 경로 계획에서 장애물 부풀림 = 차 반폭 0.15 + 여유 (기존 0.20)
        #  지나갈 수 있는 최소 틈: 차 폭 0.30 + 양쪽 0.10 = 0.50 m
        self.hard_margin = 0.10
        self.inflate = 0.25

        # [추가 12/13] DWA 원호 예측 거리: 저속에서도 1.0 m (기존 sim_time 2.5초 -> 0.25 m/s 에서 0.63 m 만 봄)
        # 최대 조향으로 돌아도 0.6~1.0 m 앞에서 겹치는 방향을 일찍 알아채고 버리도록
        # (속도 0.25 m/s 이상이면 max_horizon 1.0 m 에서 잘림 -> 모든 속도에서 1.0 m)
        self.sim_time = 4.0

        # [추가 12/13] 딱 피할 만큼이 아니라 넉넉히(과감히) 돌도록: 이 거리보다 가까이 지나가는 궤적 추가 감점 0.10 -> 0.25 m
        # (실제 차는 계획보다 덜 돌 수 있으므로 계획 단계에서 여유를 크게. hard_margin 0.10(탈락 기준)은 그대로)
        self.safety_margin = 0.25

        self.get_logger().info(
            f'LIMO Pro 모드: 최고 속도 {v_max:.2f} m/s, 회피 궤적 최대 곡률 {MAX_KAPPA:.2f} 1/m '
            f'(최소 회전 반경 {1.0 / MAX_KAPPA:.2f} m)'
        )

    def rear_clear(self, x, y, yaw, pts):
        if self.require_rear_view:
            scan = self.scan
            if scan is None or not self.lidar_from_tf or scan.angle_increment <= 0:
                return False
            # Check the center and corners behind the footprint are within measured beams.
            rear_x = -self.rear_length - self.rear_check_dist - self.lidar_x
            scan_mid = scan.angle_min + (len(scan.ranges) - 1) * scan.angle_increment / 2.
            for offset in (-self.half_width, 0., self.half_width):
                rear_y = offset - self.lidar_y
                angle = math.atan2(rear_y, rear_x) - self.lidar_yaw
                angle = scan_mid + math.remainder(angle - scan_mid, math.tau)
                beam = round((angle - scan.angle_min) / scan.angle_increment)
                if not 0 <= beam < len(scan.ranges):
                    return False
                distance = scan.ranges[beam]
                required_distance = math.hypot(rear_x, rear_y)
                if math.isnan(distance) or min(distance, scan.range_max) < required_distance:
                    return False
        return super().rear_clear(x, y, yaw, pts)

    def rollout(self, x, y, yaw, omega, speed, switch=None, omega2=0.0):
        # 회전 속도를 이 속도에서 낼 수 있는 최대값(속도 x 최대 곡률)으로 제한
        limit = abs(speed) * MAX_KAPPA
        omega = max(-limit, min(limit, omega))
        omega2 = max(-limit, min(limit, omega2))
        return super().rollout(x, y, yaw, omega, speed, switch=switch, omega2=omega2)


def main(args=None):
    if args is None:
        args = list(sys.argv)
        if not any('use_sim_time' in a for a in args):
            if '--ros-args' in args:
                args += ['-p', 'use_sim_time:=false']
            else:
                args += ['--ros-args', '-p', 'use_sim_time:=false']

    rclpy.init(args=args)
    node = LimoProPlanner()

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
