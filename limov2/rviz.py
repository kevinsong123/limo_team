#!/usr/bin/env python3
import os
import subprocess
import sys

# 기본 RViz 켜기 (agilex LIMO / LIMO Pro 자동 구분) - ssh -X 로 들어온 창에서
#   python3 rviz.py            # 주행 화면: 지도, 라이다, global path, local path(회피 경로),
#                              #            AMCL 위치, 로봇(TF), 2D Pose Estimate 버튼
#   python3 rviz.py mapping    # 매핑 화면
# ROS2(Humble)가 있으면 rviz_ros2.py, ROS1(Melodic)이면 rviz_ros1.py 를 실행

DIR = os.path.dirname(os.path.abspath(__file__))

if os.path.isdir('/opt/ros/humble'):
    script = 'rviz_ros2.py'
elif os.path.isdir('/opt/ros/melodic'):
    script = 'rviz_ros1.py'
else:
    print('[rviz] ROS(Humble/Melodic)를 찾지 못했습니다. LIMO 안에서 실행하세요.')
    sys.exit(1)

try:
    sys.exit(subprocess.call([sys.executable, os.path.join(DIR, script)] + sys.argv[1:]))
except KeyboardInterrupt:
    pass
