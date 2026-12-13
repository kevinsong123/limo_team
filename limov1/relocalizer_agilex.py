#!/usr/bin/env python3
import os
import sys

# [agilex LIMO (ROS1 Melodic) 전용] relocalizer.py (자동 위치 재추정) 를 ROS1 에서 실행
#   python3 relocalizer_agilex.py
#   python3 relocalizer_agilex.py _direction:=-1     # 주행 방향을 반대로 했을 때 (주행 노드와 같은 값)
# localglobal_agilex.py 가 자동으로 같이 켬. 하는 일은 relocalizer.py 설명 참고

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import ros1_compat  # noqa: E402
ros1_compat.install()

import rospy  # noqa: E402
from relocalizer import Relocalizer  # noqa: E402


class AgilexRelocalizer(Relocalizer):
    def __init__(self):
        super().__init__()
        # LIMO 컴퓨터(Jetson Nano)가 느려서, 정상일 때 지도 전체 확인은 15초마다 (회피 노드 계산 방해 줄이기)
        # 위치를 잃었을 때는 그대로 1초마다 찾음
        self.verify_interval = 15.0


def main():
    AgilexRelocalizer()
    rospy.spin()


if __name__ == '__main__':
    main()
