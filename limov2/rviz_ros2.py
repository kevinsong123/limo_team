#!/usr/bin/env python3
import os
import subprocess
import sys

# [LIMO Pro (ROS2) 안에서 실행] RViz2 켜기 - 노트북에서 ssh -X wego@<IP> 로 들어온 창에서
#   python3 rviz_ros2.py            # 주행/localization 화면
#   python3 rviz_ros2.py mapping    # 매핑 화면 (매핑 중인 지도가 그려지는 것 확인)
# 두 화면 모두: 지도, 라이다(빨강), global path(파랑), 회피 경로(주황), AMCL 위치(초록), 로봇 위치(TF)
# 매핑할 때는 global path / 회피 경로 / AMCL 은 아직 없어서 비어 있음
# 끄려면 RViz 창을 닫거나 Ctrl+C (다른 노드에는 영향 없음)

DIR = os.path.dirname(os.path.abspath(__file__))

if not os.environ.get('DISPLAY'):
    print('[rviz_ros2] 화면 전달이 없는 접속입니다. 노트북에서 ssh -X wego@<LIMO Pro IP> 로 다시 들어오세요.')
    sys.exit(1)

mode = sys.argv[1] if len(sys.argv) > 1 else 'drive'
# 매핑(cartographer)은 지도를 계속 다시 보내고, localization(map_server)은 한 번만 보내서
# 지도 받는 방식(QoS)이 달라야 함 -> 설정 파일 2개
cfg = os.path.join(DIR, 'limo_limopro_mapping.rviz' if mode == 'mapping' else 'limo_limopro.rviz')

print('[rviz_ros2] RViz2 시작 ({}) - 창이 뜨기까지 몇 초, 끄려면 창 닫기 또는 Ctrl+C'.format(
    '매핑 화면' if mode == 'mapping' else '주행 화면'))
try:
    subprocess.call(['bash', '-c', 'source /opt/ros/humble/setup.bash; '
                     'source ~/wego_ws/install/setup.bash 2>/dev/null; '
                     'export ROS_LOCALHOST_ONLY=${ROS_LOCALHOST_ONLY:-1}; exec rviz2 -d "' + cfg + '"'])
except KeyboardInterrupt:
    pass
