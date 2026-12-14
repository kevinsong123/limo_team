#!/usr/bin/env python3
import os
import subprocess
import sys

# [agilex LIMO (ROS1) 안에서 실행] RViz 켜기 - 노트북에서 ssh -X agilex@<IP> 로 들어온 창에서
#   python3 rviz_ros1.py            # 주행/localization 화면
#   python3 rviz_ros1.py mapping    # 매핑 화면 (매핑 중인 지도가 그려지는 것 확인)
# 두 화면 모두: 지도, 라이다(빨강), global path(파랑), 회피 경로(주황), AMCL 입자(초록), 로봇 위치(TF)
# 매핑할 때는 global path / 회피 경로 / AMCL 은 아직 없어서 비어 있음
# 끄려면 RViz 창을 닫거나 Ctrl+C (다른 노드에는 영향 없음)

DIR = os.path.dirname(os.path.abspath(__file__))

if not os.environ.get('DISPLAY'):
    print('[rviz_ros1] 화면 전달이 없는 접속입니다. 노트북에서 ssh -X agilex@<LIMO IP> 로 다시 들어오세요.')
    sys.exit(1)

mode = sys.argv[1] if len(sys.argv) > 1 else 'drive'
# ROS1 은 지도가 래치(latched)라 매핑/주행 같은 설정 사용
cfg = os.path.join(DIR, 'limo_agilex.rviz')

print('[rviz_ros1] RViz 시작 ({}) - 창이 뜨기까지 몇 초, 끄려면 창 닫기 또는 Ctrl+C'.format(
    '매핑 화면' if mode == 'mapping' else '주행 화면'))
try:
    subprocess.call(['bash', '-c', 'source /opt/ros/melodic/setup.bash; '
                     'source ~/limo_ws/devel/setup.bash 2>/dev/null; exec rviz -d "' + cfg + '"'])
except KeyboardInterrupt:
    pass
