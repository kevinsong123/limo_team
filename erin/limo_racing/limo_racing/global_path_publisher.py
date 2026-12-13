#!/usr/bin/env python3
"""[Global Planner 출력] raceline CSV (x_m,y_m,v_mps) -> /global_path (nav_msgs/Path).

RViz에서 Path 디스플레이로 /global_path 를 추가하면 레이싱 라인이 보인다.
속도는 pose.position.z 에 넣어 둔다 (시각화/디버그용).
"""
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from nav_msgs.msg import Path
from geometry_msgs.msg import PoseStamped


def load_raceline(path):
    data = np.loadtxt(path, delimiter=',', comments='#')
    if data.ndim != 2 or data.shape[1] < 2:
        raise RuntimeError('raceline csv must have columns x_m,y_m[,v_mps]: ' + path)
    xy = data[:, :2]
    v = data[:, 2] if data.shape[1] >= 3 else np.ones(len(xy))
    return xy, v


class GlobalPathPublisher(Node):
    def __init__(self):
        super().__init__('global_path_publisher')
        self.declare_parameter('raceline_csv', '')
        self.declare_parameter('frame_id', 'map')
        csv = self.get_parameter('raceline_csv').value
        frame = self.get_parameter('frame_id').value
        xy, v = load_raceline(csv)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
        self.pub = self.create_publisher(Path, '/global_path', qos)
        msg = Path()
        msg.header.frame_id = frame
        yaw = np.arctan2(np.roll(xy[:, 1], -1) - xy[:, 1], np.roll(xy[:, 0], -1) - xy[:, 0])
        for (x, y), vv, th in zip(xy, v, yaw):
            p = PoseStamped()
            p.header.frame_id = frame
            p.pose.position.x, p.pose.position.y, p.pose.position.z = float(x), float(y), 0.0
            p.pose.orientation.z = float(np.sin(th / 2))
            p.pose.orientation.w = float(np.cos(th / 2))
            msg.poses.append(p)
        self.msg = msg
        self.create_timer(1.0, self.publish)
        self.publish()
        length = float(np.sum(np.hypot(*np.diff(np.r_[xy, xy[:1]], axis=0).T)))
        self.get_logger().info('global path: %d pts, %.2f m, from %s' % (len(xy), length, csv))

    def publish(self):
        self.msg.header.stamp = self.get_clock().now().to_msg()
        self.pub.publish(self.msg)


def main():
    rclpy.init()
    node = GlobalPathPublisher()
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
