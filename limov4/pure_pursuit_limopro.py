import math
import os
import sys
import time

import rclpy
try:
    from ackermann_msgs.msg import AckermannDrive
except ModuleNotFoundError as exc:
    if exc.name != 'ackermann_msgs':
        raise
    AckermannDrive = None
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from std_msgs.msg import Bool, Int8
from rclpy.qos import QoSProfile, DurabilityPolicy
from rclpy.signals import SignalHandlerOptions

# [LIMO Pro (실제 로봇, 애커만 조향) 전용] pure_pursuit.py 를 그대로 쓰고 아래만 바꿈
#   python3 pure_pursuit_limopro.py                                  # 최고 속도 1.0 m/s
#   python3 pure_pursuit_limopro.py --ros-args -p v_max:=0.4          # 최고 속도 지정
#   python3 pure_pursuit_limopro.py q1                                # 장애물 회피 없이 주행만 (Q1)
# 장애물 회피(local_path_planner_limopro.py)를 같은 파라미터로 같이 켬 (start_local.py)
#
# 1) 명령 출력: 로봇 드라이버가 /limo/ack_cmd 를 들으면 AckermannDrive 로 (조향각 = atan(축간거리 x 회전속도 / 속도), 최대 0.48 rad)
#    /cmd_vel 을 들으면 Twist 로 (드라이버가 조향각으로 바꿈) - 자동 선택
#    -> cmd_to_ack.py 를 따로 켤 필요 없음
# 2) 제자리 회전(속도 0, 회전만) 명령은 애커만 차량이 못 하므로
#    천천히 후진(CREEP_SPEED)하면서 같은 방향으로 돌도록 바꿈
# 3) Gazebo 4륜 스키드용 회전 보상(4배, 적응 보상, 회전 피드백)은 모두 끔 (실제 조향은 명령대로 돎)
# 4) 속도를 실제 로봇용으로 낮춤 (v_max 기준)
# 5) use_sim_time 기본값 false
#
# 장애물 감지는 pure_pursuit.py 와 같이 이 파일에 없음 (local_path_planner_limopro.py 담당)

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from pure_pursuit import SwitchingPurePursuit  # noqa: E402
from odom_fix import FilteredOdomMixin  # noqa: E402  /odometry/filtered 사용 (TF 와 같은 오도메트리)
from race_dynamics import LapSpeedProfile, MAX_CURVATURE, MAX_SPEED, MIN_FORWARD_SPEED, OBSTACLE_SPEED
from lidar_brake import LidarBrake

WHEELBASE = 0.2       # 앞뒤 바퀴 사이 거리 (m)
MAX_STEER = 0.48      # 최대 조향각 (rad)
CREEP_SPEED = 0.10    # 제자리 회전 대신 후진하며 돌 때 속도 (m/s)
# [추가 12/13] 조향 보정: 실제 회전이 명령의 약 60% (run_1213_1652/1704 /odometry/filtered 실측, AMCL 방향 변화와 일치)
#  /odom 은 드라이버가 명령 조향각으로 계산한 값이라 명령대로 도는 것처럼 보임 -> 속지 말 것
#  -> 회전 명령을 1.6배로 보내 실제로 의도한 만큼 돌게 함 (최대 조향각 넘지 않게 자름)
STEER_GAIN = 1.6
# [수정 12/13 저녁] 드라이버 42도로 바꾼 뒤: 실제 회전 = 모터 보드 보고 조향의 약 65~70% -> 1.5배
#  (planner 최대 2.2 x 1.5 = 3.3 = 끝까지 꺾음)
STEER_GAIN = 1.5
# [추가 12/13] 회피(LOCAL) 중에는 더 과감히: 2.0배
#  (run_1213_1729: 회피 계획이 최대 곡률 1.3 으로 제한 -> 1.6배 해도 명령 곡률 2.1 = 조향 0.39 rad, 최대 0.48 rad 의 80% 만 씀.
#   2.0배면 계획 최대(1.3)일 때 2.6 = 최대 조향각까지 꺾음)
STEER_GAIN_LOCAL = 1.5      # [수정 12/13 저녁] 2.0 -> 1.5 (planner 최대 곡률을 2.2 로 올려서 1.5배면 끝까지 꺾음)


class LocalizationGate:
    # [추가] relocalizer 가 '위치를 잃음'(/localization_ok = false)이라고 하면 정지 명령만 보냄
    # (시험 중 차를 다른 곳에 옮겼을 때 틀린 위치로 달리지 않게, 위치를 다시 찾으면 바로 재개)
    # relocalizer 가 안 켜져 있으면 아무 영향 없음
    def __init__(self, node, inner):
        self.inner = inner
        self.node = node
        self.ok = True
        self.stamp = 0.0
        self.stopped = False
        self.last_forward = 0.0
        self.brake = LidarBrake(node) if node.race_mode else None
        node.create_subscription(Bool, '/localization_ok', self.on_ok, 10)

    def on_ok(self, msg):
        self.ok = bool(msg.data)
        self.stamp = time.monotonic()

    def publish(self, twist):
        age = time.monotonic() - self.stamp
        lost = (not self.ok or age > 1.0) if self.brake else (not self.ok and age < 2.0)
        if lost != self.stopped:
            self.stopped = lost
            self.node.get_logger().info('위치를 잃음 -> 정지 (relocalizer 가 다시 찾는 중)' if lost
                                        else '위치 다시 잡힘 -> 주행 재개')
        if lost:
            twist = Twist()
        if self.brake:
            gain = STEER_GAIN_LOCAL if self.node.avoiding else STEER_GAIN
            speed, yaw = self.brake.limit(twist.linear.x, twist.angular.z, gain)
            if speed < MIN_FORWARD_SPEED:
                speed = yaw = 0.0
            twist.linear.x, twist.angular.z = speed, yaw
            self.node.previous_linear = speed
        self.inner.publish(twist)
        if not lost and twist.linear.x > 0.08:
            self.last_forward = time.time()     # 마지막으로 앞으로 달린 시각 (경로 반대 방향 판단용)


class AckermannOutput:
    # pure_pursuit.py 가 self.pub.publish(Twist) 하는 자리를 그대로 받아 로봇 드라이버가 듣는 토픽으로 보냄
    # [수정] LIMO Pro 드라이버(limo_base)가 듣는 토픽이 설정에 따라 다름
    #   (12/2: /limo/ack_cmd(AckermannDrive) 만 받음 -> 12/9 실측: /cmd_vel(Twist) 만 받음, /limo/ack_cmd 구독자 0
    #    -> 주행 노드가 /limo/ack_cmd 로만 보내서 차가 안 움직였음)
    #   -> 보낼 때마다 /limo/ack_cmd 를 듣는 노드가 있으면 그쪽(조향각 변환), 없으면 /cmd_vel(Twist) 로 보냄
    #      (/cmd_vel 을 받는 드라이버는 애커만 모드에서 속도/회전속도를 직접 조향각으로 바꿈)
    def __init__(self, node, twist_pub):
        self.node = node
        self.ack_pub = node.create_publisher(AckermannDrive, '/limo/ack_cmd', 10) if AckermannDrive else None
        self.twist_pub = twist_pub
        self.mode = None
        self.use_ack = False
        self.check_time = 0.0

    def driver_on_ack(self):
        if self.ack_pub is None:
            return False
        # [수정] 녹화(ros2 bag record)나 ros2 topic echo 도 구독자로 잡혀서, 드라이버는 /cmd_vel 을 듣는데
        # /limo/ack_cmd 로 보내 차가 안 움직였음 (12/12 실측) -> 그런 도구는 빼고 셈. 1초마다 확인
        now = time.time()
        if now - self.check_time < 1.0:
            return self.use_ack
        self.check_time = now
        tools = ('rosbag', 'recorder', 'ros2cli', '_ros2cli', 'topic_echo', 'rqt')
        try:
            infos = self.node.get_subscriptions_info_by_topic('/limo/ack_cmd')
            real = [i for i in infos if not any(t in i.node_name for t in tools)]
            self.use_ack = len(real) > 0
        except Exception:
            self.use_ack = self.node.count_subscribers('/limo/ack_cmd') > 0
        return self.use_ack

    def publish(self, twist):
        linear_speed = float(twist.linear.x)
        yaw_rate = float(twist.angular.z)
        if abs(linear_speed) >= 0.03:
            # [수정 12/13] 최대 조향각으로 자르지 않음 (사용자 요청) - 한계는 로봇 드라이버/하드웨어가 정함
            gain = STEER_GAIN_LOCAL if getattr(self.node, 'avoiding', False) else STEER_GAIN
            yaw_rate = yaw_rate * gain

        if self.node.race_mode:
            if linear_speed < 0.03:
                linear_speed = yaw_rate = 0.0
            else:
                bound = MAX_CURVATURE * gain * linear_speed
                yaw_rate = max(-bound, min(bound, yaw_rate))
        elif abs(linear_speed) < 0.03:
            if abs(yaw_rate) > 0.1:
                linear_speed = -CREEP_SPEED        # 제자리 회전 -> 천천히 후진하며 회전
            else:
                linear_speed = 0.0
                yaw_rate = 0.0

        use_ack = self.driver_on_ack()
        mode = '/limo/ack_cmd' if use_ack else '/cmd_vel'
        if mode != self.mode:
            self.mode = mode
            self.node.get_logger().info(f'명령 출력: {mode} (로봇 드라이버가 듣는 토픽)')

        if not use_ack:
            out = Twist()
            out.linear.x = linear_speed
            out.angular.z = yaw_rate
            self.twist_pub.publish(out)
            return

        if abs(linear_speed) < 0.03:
            steer = 0.0
        else:
            steer = math.atan(WHEELBASE * yaw_rate / linear_speed)

        out = AckermannDrive()
        out.speed = linear_speed
        out.steering_angle = steer      # [수정 12/13] 0.48 rad 로 자르지 않음 (드라이버가 하드웨어 한계로 자름)
        self.ack_pub.publish(out)

class LimoProPurePursuit(FilteredOdomMixin, SwitchingPurePursuit):

    def __init__(self):
        super().__init__()
        self.speed_profile = None
        self.profile_key = None

        # 출력: 드라이버가 듣는 토픽 (/limo/ack_cmd 또는 /cmd_vel) 자동 선택
        #       + relocalizer 가 위치를 잃었다고 하면 정지
        self.pub = LocalizationGate(self, AckermannOutput(self, self.pub))

        # [추가] 진행 방향 고정: 트랙은 반시계 방향(+1)으로 돎 (12/12 사용자 확인)
        # (자동 결정은 출발 위치가 반대 방향으로 잡히면 -1 로 정해짐 -> 위치를 바로잡는 순간 경로가 뒤쪽 -> 후진 반복.
        #  12/12 실측: -1 로 정해진 주행 4번 모두 후진 반복, +1 은 정상 주행)
        # 반대로 돌 때: --ros-args -p direction:=-1
        d = int(self.declare_parameter('direction', 1).value)
        self.path_direction = 1 if d >= 0 else -1
        self.auto_direction = False
        self.get_logger().info(f'경로 진행 방향 고정: path_direction={self.path_direction} '
                               f'({"반시계" if self.path_direction > 0 else "시계"} 방향, 바꾸려면 -p direction:=-1)')
        # [추가 12/13] 방향을 /path_direction 으로 알림 -> relocalizer 가 따라감 (localglobal 명령은 그대로)
        #  TRANSIENT_LOCAL: 나중에 켜진 노드도 마지막 값을 받음
        self.direction_pub = self.create_publisher(
            Int8, '/path_direction', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.direction_pub.publish(Int8(data=self.path_direction))

        # 속도 (실제 로봇용)
        v_max = float(self.declare_parameter('v_max', 1.0).value)   # [수정 12/13] 기본 최고 속도 0.6 -> 1.0
        self.global_speed = v_max
        self.turn_speed = 0.75 * v_max
        self.min_global_speed = 0.10
        # [수정 12/13] 회피 속도 올림 (사용자: 회피할 때 너무 느림) - 애커만은 속도와 무관하게 회전 반경 같음
        self.local_max_speed = min(0.9, v_max)      # 0.5 -> 0.9
        self.local_turn_speed = min(0.7, v_max)     # 0.35 -> 0.7
        self.passed_turn_speed = min(0.7, v_max)    # 0.35 -> 0.7
        self.local_speed = 0.5                      # 0.25 -> 0.5
        self.local_kappa_speed = 0.5                # 0.25 -> 0.5
        if self.race_mode:
            self.global_speed = min(MAX_SPEED, max(MIN_FORWARD_SPEED, v_max))
            self.turn_speed = self.global_speed
            self.local_max_speed = min(OBSTACLE_SPEED, self.global_speed)
            self.local_turn_speed = self.local_max_speed
            self.passed_turn_speed = self.local_max_speed

        # Gazebo 스키드용 회전 보상 끄기 (명령한 만큼 조향)
        self.turn_gain = 1.0
        self.turn_ratio = 1.0
        self.turn_ratio_min = 1.0
        self.turn_ratio_max = 1.0
        self.local_turn_offset = 0.0
        self.local_gain_slow = 1.0
        self.local_gain_fast = 1.0
        self.fb_ki = 0.0
        self.fb_kd = 0.0
        self.fb_int_max = 0.0

        # [추가 12/13] 드라이버 조향 제한 확인 (28도 그대로면 회피할 때 덜 돎) - 경고만, 주행은 막지 않음
        try:
            import install_driver_patch as dp
            if os.path.isfile(dp.HEADER):
                value = dp.current_value(open(dp.HEADER).read())
                if value is not None and abs(value - dp.PATCHED) > 1e-3:
                    self.get_logger().warning(
                        f'드라이버 조향 제한이 {value * 180 / math.pi:.0f}도입니다 (42도 아님) -> 회피할 때 덜 돎. '
                        'python3 install_driver_patch.py 실행 후 로봇을 다시 켜세요')
        except Exception:
            pass

        self.get_logger().info(
            f'LIMO Pro 모드: 드라이버가 듣는 토픽으로 출력(/limo/ack_cmd 또는 /cmd_vel), '
            f'최고 속도 {self.global_speed:.2f} m/s, 조향 보정 x{STEER_GAIN}(회피 x{STEER_GAIN_LOCAL})'
        )

        # [추가] 달리던 중 갑자기 '경로 반대 방향' -> 후진 회전 대신 정지하고 기다림
        # (12/12 실측: 장애물 앞에서 relocalizer 가 위치를 1.4 m / 86도 틀린 곳으로 옮김 -> 경로가 뒤에 있다고 보고
        #  제자리 회전 = 애커만 후진 회전 -> 장애물에 붙어 LOCAL -> 다시 후진 ... 3초마다 반복)
        # 서 있으면 relocalizer 가 지도 전체 확인을 하므로 보통 몇 초 안에 위치가 바로잡힘
        # 처음 출발할 때처럼 정말 반대로 서 있으면(최근에 달린 적 없음) 또는 flip_wait 지나면 기존대로 후진 회전
        self.flip_recent = 2.0      # 이 시간 안에 앞으로 달렸으면 '갑자기 뒤집힘'으로 봄 (s)
        # [수정 12/13] 8 -> 3초, relocalizer 가 위치를 바로잡았으면 1초 뒤 바로 출발
        # (run_1213_1652: 왼쪽 위 코너에서 근처 보정(0.2~0.4 m) 직후 목표점이 옆/뒤로 -> 8초씩 2번 정지,
        #  relocalizer 는 1.6초 만에 '다시 잡힘'. 지금은 ever_ok 규칙이 먼 순간이동을 막으므로 길게 기다릴 필요 없음)
        self.flip_wait = 3.0        # 최대 이만큼 정지해서 기다림 (s)
        self.flip_fixed_wait = 1.0  # 대기 직전(1초 안)/대기 중에 위치 보정(/initialpose)이 있었으면 이만큼만 기다림 (s)
        self.flip_since = None
        self.last_initialpose = 0.0
        self.create_subscription(PoseWithCovarianceStamped, '/initialpose', self.on_initialpose, 10)

    def on_global(self, msg):
        super().on_global(msg)
        if not self.race_mode:
            return
        key = None if self.global_path is None else tuple(
            (p.pose.position.x, p.pose.position.y) for p in msg.poses
        )
        if key == self.profile_key:
            return
        self.profile_key = key
        self.speed_profile = None
        if key:
            try:
                self.speed_profile = LapSpeedProfile(key, self.global_speed, self.path_direction)
            except ValueError as exc:
                self.get_logger().error(f'글로벌 속도 프로파일 생성 실패: {exc}')

    def race_speed_limit(self, x, y, global_mode):
        if not global_mode:
            return self.local_max_speed
        if self.speed_profile is None:
            return 0.0
        return self.speed_profile.limit_at(x, y, self.odom_speed)

    def on_initialpose(self, msg):
        self.last_initialpose = time.time()

    def align_to_path(self, x, y, yaw):
        if self.race_mode:
            self.stop_reason('로봇이 주행 방향을 향하도록 정렬한 뒤 2D Pose Estimate를 확인하세요.')
            return
        now = time.time()
        if self.flip_since is not None and self.pub.last_forward > self.flip_since:
            self.flip_since = None      # 그 뒤 다시 앞으로 달렸음 -> 지난 대기는 끝, 또 뒤집히면 새로 대기
        if self.flip_since is None and now - self.pub.last_forward < self.flip_recent:
            self.flip_since = now
            self.get_logger().warning('달리던 중 경로가 갑자기 뒤쪽 -> 위치가 틀렸을 가능성: '
                                      '후진 회전 대신 정지하고 relocalizer 확인 대기')
        if self.flip_since is not None:
            waited = now - self.flip_since
            fixed = self.last_initialpose > self.flip_since - 1.0
            if fixed and waited >= self.flip_fixed_wait:
                waited = self.flip_wait     # 위치 보정 반영됨 -> 대기 끝
        if self.flip_since is not None and waited < self.flip_wait:
            self.stop_reason(f'경로 반대 방향 대기 중 ({waited:.0f}/{self.flip_wait:.0f}초, 후진 안 함)')
            return
        super().align_to_path(x, y, yaw)

    # stop() 은 pure_pursuit.py 그대로: self.pub.publish(Twist()) -> 속도 0, 조향 0 으로 보냄


def main(args=None):
    from start_local import start_local_planner
    ros_args = sys.argv[sys.argv.index('--ros-args'):] if '--ros-args' in sys.argv else []
    start_local_planner('local_path_planner_limopro.py', ros_args,
                        ['ros2', 'topic', 'echo', '--once', '/avoid_status'])

    # 실제 로봇: use_sim_time 기본값 false
    if args is None:
        args = list(sys.argv)
        if not any('use_sim_time' in a for a in args):
            if '--ros-args' in args:
                args += ['-p', 'use_sim_time:=false']
            else:
                args += ['--ros-args', '-p', 'use_sim_time:=false']

    race_mode = os.environ.get('LIMO4_RACE') == '1'
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO if race_mode else None)
    node = LimoProPurePursuit()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
