#!/usr/bin/env python3
"""출발 신호: ros2 run limo_racing go   (멈추기: ros2 run limo_racing go stop)"""
import sys
import time

import rclpy
from std_msgs.msg import Bool


def main():
    stop = len(sys.argv) > 1 and sys.argv[1].lower() == 'stop'
    rclpy.init()
    node = rclpy.create_node('race_go')
    pub = node.create_publisher(Bool, '/race_start', 10)
    msg = Bool()
    msg.data = not stop
    t0 = time.time()
    while pub.get_subscription_count() == 0 and time.time() - t0 < 30.0:  # wait for racer (slow discovery on LIMO)
        rclpy.spin_once(node, timeout_sec=0.1)
    if pub.get_subscription_count() == 0:
        print('[FAIL] racer not found. Is racer running with the same ROS_DOMAIN_ID / ROS_LOCALHOST_ONLY?')
    else:
        t1 = time.time()
        while time.time() - t1 < 2.0:  # send a few times
            pub.publish(msg)
            rclpy.spin_once(node, timeout_sec=0.1)
        print('STOP sent' if stop else 'GO sent (racer found)')
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
