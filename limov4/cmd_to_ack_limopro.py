#!/usr/bin/env python3
import math

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from ackermann_msgs.msg import AckermannDrive

# [LIMO Pro 전용] /cmd_vel(Twist) -> /limo/ack_cmd(AckermannDrive) 변환
#   python3 cmd_to_ack_limopro.py
# LIMO Pro 드라이버(limo_ackerman_base)는 /limo/ack_cmd 만 받으므로,
# teleop_twist_keyboard 처럼 /cmd_vel 을 보내는 프로그램을 쓸 때 필요 (mapping_teleop_limopro.py 가 자동으로 켬)
# LIMO Pro 홈 폴더의 ~/cmd_to_ack.py 와 같은 변환. 둘 중 하나만 켤 것
# (pure_pursuit_limopro.py 는 /limo/ack_cmd 로 바로 보내므로 이 파일이 필요 없음)

WHEELBASE = 0.2   # 앞뒤 바퀴 사이 거리 (m)
MAX_STEER = 0.48  # 최대 조향각 (rad)


class CmdToAck(Node):
    def __init__(self):
        super().__init__('cmd_vel_to_ackermann')
        self.pub = self.create_publisher(AckermannDrive, '/limo/ack_cmd', 10)
        self.create_subscription(Twist, '/cmd_vel', self.cb, 10)
        self.get_logger().info('/cmd_vel -> /limo/ack_cmd 변환 시작')

    def cb(self, msg):
        v = msg.linear.x
        w = msg.angular.z
        # 회전 속도를 조향각으로: w = v * tan(steer) / L
        steer = 0.0 if abs(v) < 1e-3 else math.atan(WHEELBASE * w / v)
        out = AckermannDrive()
        out.speed = float(v)
        out.steering_angle = float(max(-MAX_STEER, min(MAX_STEER, steer)))
        self.pub.publish(out)


def main():
    rclpy.init()
    node = CmdToAck()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    try:
        node.pub.publish(AckermannDrive())   # 종료할 때 정지 명령
    except Exception:
        pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
