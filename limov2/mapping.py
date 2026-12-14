if __name__ == '__main__':  # LIMO 위에서 실행하면 그 로봇용 파일(_agilex / _limopro)로 자동 전환
    import robot_select
    robot_select.redirect(__file__)

import os
import signal
import subprocess
import sys

# [Gazebo] 매핑(slam_toolbox)만 실행 (키보드 조종 없음)
#   python3 mapping.py
#
# 아래 명령과 같음:
#   ros2 launch slam_toolbox online_async_launch.py use_sim_time:=true slam_params_file:=<ws>/slam_limo.yaml
# 조종은 따로 (예: ros2 run teleop_twist_keyboard teleop_twist_keyboard)
# 매핑 + 키보드 조종을 한 번에 하려면: python3 mapping_teleop.py
# 지도 저장: 다른 터미널에서  python3 map_save.py 맵이름   (저장한 뒤 여기서 Ctrl+C)

WS_DIR = os.path.dirname(os.path.abspath(__file__))
SLAM_PARAMS = os.path.join(WS_DIR, 'slam_limo.yaml')


def main():
    out = subprocess.run(['ps', '-eo', 'cmd'], capture_output=True, text=True).stdout
    if any('slam_toolbox_node' in l for l in out.splitlines()):
        print('[mapping] slam_toolbox 가 이미 켜져 있습니다. 다시 켜지 않습니다.')
        sys.exit(0)

    print('[mapping] slam_toolbox 매핑 시작\n'
          '  지도 저장: 다른 터미널에서 python3 map_save.py 맵이름\n'
          '  저장한 뒤 여기서 Ctrl+C 로 종료 (저장 전에 끄면 지도가 사라짐)', flush=True)
    p = subprocess.Popen(['ros2', 'launch', 'slam_toolbox', 'online_async_launch.py',
                        'use_sim_time:=true', f'slam_params_file:={SLAM_PARAMS}'], cwd=WS_DIR)
    try:
        p.wait()
    except KeyboardInterrupt:
        # 매핑까지 확실히 종료 (Ctrl+C 가 이 스크립트에만 간 경우 대비)
        p.send_signal(signal.SIGINT)
        try:
            p.wait(timeout=10)
        except subprocess.TimeoutExpired:
            p.kill()


if __name__ == '__main__':
    main()
