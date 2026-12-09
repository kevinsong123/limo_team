"""Relay fresh controller commands as Twist or AckermannDrive."""
import functools
import time

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool

from .guard_policy import command_allowed, ackermann_command


class CommandGuard(Node):
    def __init__(self):
        super().__init__('live_cmd_guard')
        self.declare_parameter('command_timeout', .35)
        self.declare_parameter('heartbeat_timeout', .50)
        self.declare_parameter('guard_rate', 20.0)
        self.declare_parameter('ackermann', False)
        self.declare_parameter('enable_motion', False)
        self.declare_parameter('wheelbase', .20)
        self.declare_parameter('max_speed', .20)
        self.declare_parameter('max_reverse_speed', 0.)
        self.declare_parameter('max_steer', .42)
        self.command = Twist()
        self.command_seen = float('-inf')
        self.heartbeat_seen = float('-inf')
        self.enabled = False
        self.previous_allowed = False
        self.create_subscription(Twist, '/live/controller_cmd', self.on_cmd, 1)
        self.create_subscription(Bool, '/live/race_active', self.on_active, 1)
        if self.get_parameter('ackermann').value:
            from ackermann_msgs.msg import AckermannDrive

            real_output = self.get_parameter('enable_motion').value
            topic = '/limo/ack_cmd' if real_output else '/live/ackermann_preview'
            self.pub = self.create_publisher(AckermannDrive, topic, 1)
            convert = functools.partial(
                ackermann_command,
                wheelbase=self.get_parameter('wheelbase').value,
                max_speed=self.get_parameter('max_speed').value,
                max_reverse_speed=self.get_parameter('max_reverse_speed').value,
                max_steer=self.get_parameter('max_steer').value,
            )

            def to_output(twist):
                speed, steer = convert(twist.linear.x, twist.angular.z)
                return AckermannDrive(speed=speed, steering_angle=steer)

            self.to_output = to_output
            # Keep emitting stops on a steady clock even if wall time jumps.
            clock = Clock(clock_type=ClockType.STEADY_TIME)
        else:
            topic = '/cmd_vel'
            self.pub = self.create_publisher(Twist, topic, 1)
            self.to_output = lambda twist: twist
            clock = self.get_clock()
        self.create_timer(1./max(5., float(self.get_parameter('guard_rate').value)),
                          self.tick, clock=clock)
        self.get_logger().info(f'Command watchdog publishing {topic}; stale commands => STOP')

    def on_cmd(self, msg):
        self.command = msg
        self.command_seen = time.monotonic()

    def on_active(self, msg):
        enabled = bool(msg.data)
        if enabled != self.enabled:
            self.command_seen = float('-inf')
        self.enabled = enabled
        self.heartbeat_seen = time.monotonic()
        if not enabled and self.previous_allowed:
            self.pub.publish(self.to_output(Twist()))
            self.previous_allowed = False

    def tick(self):
        now = time.monotonic()
        allow = command_allowed(self.enabled, now-self.heartbeat_seen, now-self.command_seen,
                                self.get_parameter('heartbeat_timeout').value,
                                self.get_parameter('command_timeout').value)
        if not allow and self.previous_allowed:
            self.get_logger().warning('WATCHDOG STOP: controller disabled / stale command / missing heartbeat')
        self.previous_allowed = allow
        self.pub.publish(self.to_output(self.command if allow else Twist()))

    def destroy_node(self):
        if rclpy.ok():
            self.pub.publish(self.to_output(Twist()))
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = CommandGuard()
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
