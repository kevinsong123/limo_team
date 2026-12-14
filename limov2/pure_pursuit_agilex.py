#!/usr/bin/env python3
import math
import os
import sys
import time

# [agilex LIMO (ROS1 Melodic) 전용] pure_pursuit.py 를 그대로 쓰고 아래만 바꿈
#   python3 pure_pursuit_agilex.py                       # 최고 속도 0.6 m/s
#   python3 pure_pursuit_agilex.py _v_max:=0.4            # 최고 속도 지정 (ROS1 방식 파라미터)
#   python3 pure_pursuit_agilex.py _ackermann:=true       # 애커만 모드 직접 지정 (안 주면 /limo_status 로 자동 판단)
#   python3 pure_pursuit_agilex.py _direction:=-1         # 경로를 반대 방향으로 (회피 노드에도 같은 값)
#   python3 pure_pursuit_agilex.py q1                     # 장애물 회피 없이 주행만 (Q1)
# 장애물 회피(local_path_planner_agilex.py)를 같은 파라미터로 같이 켬 (start_local.py)
#
# 1) ROS2(rclpy) 대신 ROS1(rospy)로 실행 (ros1_compat.py 로 연결, 알고리즘 코드는 pure_pursuit.py 그대로)
# 2) 출력은 /cmd_vel (agilex limo_base 가 /cmd_vel 을 바로 받음)
# 3) Gazebo 4륜 스키드용 회전 보상(4배, 적응 보상, 회전 피드백)은 끔 (실제 로봇에서 다시 맞출 것)
# 4) 속도를 실제 로봇용으로 낮춤 (v_max 기준)
# 5) _ackermann:=true 이면 제자리 회전 명령을 '천천히 후진하며 회전'으로 바꿈 (애커만은 제자리 회전 불가)
# 장애물 감지는 이 파일에 없음 (local_path_planner_agilex.py 담당)

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
if __name__ == '__main__':
    from start_local import start_local_planner
    start_local_planner('local_path_planner_agilex.py',
                        [a for a in sys.argv[1:] if a.startswith('_') and ':=' in a],
                        ['rostopic', 'echo', '-n', '1', '/avoid_status'])

import ros1_compat  # noqa: E402
ros1_compat.install()

import rospy  # noqa: E402
from geometry_msgs.msg import Twist  # noqa: E402
from std_msgs.msg import Bool  # noqa: E402
from pure_pursuit import SwitchingPurePursuit  # noqa: E402

CREEP_SPEED = 0.10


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
        node.create_subscription(Bool, '/localization_ok', self.on_ok, 10)

    def on_ok(self, msg):
        self.ok = bool(msg.data)
        self.stamp = time.time()

    def publish(self, twist):
        lost = (not self.ok) and time.time() - self.stamp < 2.0
        if lost != self.stopped:
            self.stopped = lost
            self.node.get_logger().info('위치를 잃음 -> 정지 (relocalizer 가 다시 찾는 중)' if lost
                                        else '위치 다시 잡힘 -> 주행 재개')
        self.inner.publish(Twist() if lost else twist)


class AckermannSafeOutput:
    # 애커만 모드: 속도 0 + 회전 명령 -> 천천히 후진하며 같은 방향으로 회전
    def __init__(self, pub):
        self.pub = pub

    def publish(self, twist):
        if abs(twist.linear.x) < 0.03 and abs(twist.angular.z) > 0.1:
            out = Twist()
            out.linear.x = -CREEP_SPEED
            out.angular.z = twist.angular.z
            twist = out
        self.pub.publish(twist)


class AgilexPurePursuit(SwitchingPurePursuit):

    def __init__(self):
        super().__init__()

        v_max = float(self.declare_parameter('v_max', 0.6).value)

        # [추가] 진행 방향: 두 노드가 각자 켜질 때 로봇 방향으로 자동 판단하면 서로 다를 수 있음
        # (실측: 회피 노드 -1, 주행 노드 +1 -> 처음에 역주행 + 비상정지 + 후진 반복)
        # -> 둘 다 같은 값으로 고정. 기본 +1 (global_path.csv 순서), 반대로 돌려면 _direction:=-1
        self.path_direction = 1 if int(self.declare_parameter('direction', 1).value) >= 0 else -1
        self.auto_direction = False
        self.direction_fixed = True
        # 애커만 여부: _ackermann:=true/false 로 지정, 안 주면 /limo_status 의 motion_mode 로 자동 판단
        given = self.declare_parameter('ackermann', None).value
        if given is None:
            ackermann, mode = ros1_compat.detect_ackermann()
        else:
            ackermann, mode = bool(given), None

        self.global_speed = v_max
        self.turn_speed = 0.75 * v_max
        self.min_global_speed = 0.10
        self.local_max_speed = min(0.5, v_max)
        self.local_turn_speed = min(0.35, v_max)
        self.passed_turn_speed = min(0.35, v_max)
        self.local_speed = 0.25
        self.local_kappa_speed = 0.25

        # Gazebo 스키드용 회전 보상 끄기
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

        # [추가] LIMO 컴퓨터에서는 회피 노드 계산이 늦어서 상태 신호가 0.5초 넘게 비는 경우가 많음
        # -> 기다리는 시간 0.5 -> 1.5초 (그 사이에는 마지막 명령으로 계속 진행)
        self.status_timeout = 1.5
        self.local_timeout = 1.5
        self.odom_timeout = 1.0

        if ackermann:
            self.pub = AckermannSafeOutput(self.pub)
            # [추가] 애커만은 제자리 회전을 못 하므로, 회피 경로와 방향이 크게 틀어져도 제자리에서 방향을 맞추지 않음
            # (실측: 방향 오차가 +86/-87/+89/-90도로 뒤집히며 후진+회전을 반복 -> 제자리에서 빙빙 돎)
            # 목표점이 뒤쪽에 있을 때만 후진하며 회전 (경로를 등진 경우)
            self.local_align_heading = math.pi
        self.pub = LocalizationGate(self, self.pub)

        self.get_logger().info(
            f'agilex LIMO (ROS1) 모드: /cmd_vel 출력, 최고 속도 {v_max:.2f} m/s, '
            f'{"애커만" if ackermann else "차동"} 모드'
            + (f'(motion_mode={mode} 자동 판단)' if mode is not None else '')
            + ', 회전 보상 끔'
        )

    def robot_pose(self):
        # 위치는 TF(map -> base_link)로 (agilex 는 odom->base_link 를 robot_pose_ekf 가 내보냄)
        return ros1_compat.tf_robot_pose(self)


def main():
    node = AgilexPurePursuit()

    def stop():
        try:
            node.stop()
        except Exception:
            pass

    rospy.on_shutdown(stop)
    rospy.spin()


if __name__ == '__main__':
    main()
