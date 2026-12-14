#!/usr/bin/env python3
import os
import sys

# [agilex LIMO (ROS1 Melodic) 전용] global_path_publisher.py 를 ROS1(rospy)로 실행
#   python3 global_path_publisher_agilex.py
# 이 폴더의 global_path.csv 를 /global_path (frame: map) 로 1초마다 발행

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import ros1_compat  # noqa: E402
ros1_compat.install()

import rospy  # noqa: E402
from global_path_publisher import GlobalPathPublisher  # noqa: E402


def main():
    GlobalPathPublisher()
    rospy.spin()


if __name__ == '__main__':
    main()
