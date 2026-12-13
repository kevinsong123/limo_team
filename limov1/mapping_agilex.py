#!/usr/bin/env python3
import os
import signal
import subprocess
import sys
import time

# [agilex LIMO (ROS1 Melodic) 전용] 매핑(gmapping)만 실행 (키보드 조종 없음, 조종기로 운전할 때)
#   python3 mapping_agilex.py
#   python3 mapping_agilex.py cartographer      # gmapping 대신 cartographer
#   python3 mapping_agilex.py norviz            # RViz 없이 (ssh -X 창이면 기본으로 전체 화면 RViz 도 켬)
#
# 먼저 켜 둘 것 (다른 터미널):
#   roslaunch limo_bringup limo_start.launch    # 로봇 드라이버 + 라이다
# 아래 명령과 같음:
#   roslaunch limo_bringup limo_gmapping.launch  (또는 limo_cartographer.launch)
# 매핑 + 키보드 조종을 한 번에 하려면: python3 mapping_teleop_agilex.py
# 지도 저장: 다른 터미널에서  python3 map_save_agilex.py 맵이름   (저장한 뒤 여기서 Ctrl+C)

WS_DIR = os.path.dirname(os.path.abspath(__file__))


def output(cmd):
    # 명령 출력 (종료 코드와 상관없이: 'timeout 4 rosrun tf tf_echo' 는 정상이어도 4초 뒤 실패 코드로 끝남)
    try:
        return subprocess.run(cmd, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL,
                              universal_newlines=True, timeout=15).stdout or ''
    except Exception:
        return ''


def start_ekf_if_needed(launch):
    # cartographer launch 에는 robot_pose_ekf 가 없어서 odom -> base_link TF 가 없을 수 있음
    # (gmapping launch 에는 들어 있음) -> 필요할 때만 AgileX launch 와 같은 설정으로 켬
    if launch != 'limo_cartographer.launch':
        return None
    if 'Translation' in output(['timeout', '4', 'rosrun', 'tf', 'tf_echo', 'odom', 'base_link']):
        return None
    print('[mapping] odom -> base_link TF 가 없어서 robot_pose_ekf 를 같이 켭니다.', flush=True)
    return subprocess.Popen(['rosrun', 'robot_pose_ekf', 'robot_pose_ekf',
                             '_output_frame:=odom', '_base_footprint_frame:=base_link'],
                            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, preexec_fn=os.setsid)


RVIZ_CFG = os.path.join(WS_DIR, 'limo_agilex.rviz')


def rviz_running():
    # 이 화면 설정으로 켠 RViz 가 이미 있는지
    return any(RVIZ_CFG in line for line in output(['ps', '-eo', 'args']).splitlines())


def start_rviz_if_display():
    # ssh -X 로 들어온 창(DISPLAY 있음)이면 전체 화면 RViz 를 노트북에 같이 띄움
    #   지도(만들어지는 중) / 라이다 / global path / 회피 경로 / AMCL / TF - 주행 때와 같은 화면
    # 끄고 싶으면 실행할 때 norviz 추가
    if 'norviz' in sys.argv[1:]:
        return None
    if not os.environ.get('DISPLAY'):
        print('[mapping] RViz 는 안 켭니다 (화면 전달 없음). 보려면 ssh -X 로 들어온 창에서 실행하세요.', flush=True)
        return None
    if rviz_running():
        return None
    print('[mapping] RViz 를 노트북 화면에 띄웁니다 (몇 초 걸림)', flush=True)
    return subprocess.Popen(['rviz', '-d', RVIZ_CFG],
                            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, preexec_fn=os.setsid)

def stop_group(p):
    if p is None or p.poll() is not None:
        return
    try:
        os.killpg(p.pid, signal.SIGINT)
        p.wait(timeout=10)
    except (ProcessLookupError, subprocess.TimeoutExpired):
        try:
            os.killpg(p.pid, signal.SIGKILL)
        except ProcessLookupError:
            pass


def main():
    args = [a for a in sys.argv[1:] if a != 'norviz']
    method = args[0] if args else 'gmapping'
    launch = 'limo_cartographer.launch' if method.startswith('carto') else 'limo_gmapping.launch'

    if any(p in output(['ps', '-eo', 'cmd']) for p in ('slam_gmapping', 'cartographer_node')):
        print('[mapping_agilex] 매핑(gmapping/cartographer)이 이미 켜져 있습니다. 다시 켜지 않습니다.')
        sys.exit(0)

    topics = output(['rostopic', 'list']).split()
    if '/scan' not in topics or '/odom' not in topics:
        print('[mapping_agilex] 주의: /scan 또는 /odom 이 안 보입니다. 로봇 드라이버를 먼저 켜세요:\n'
              '  roslaunch limo_bringup limo_start.launch', flush=True)

    print('[mapping_agilex] {} 매핑 시작 (조종기로 트랙을 한 바퀴 도세요)\n'
          '  지도 저장: 다른 터미널에서 python3 map_save_agilex.py 맵이름\n'
          '  저장한 뒤 여기서 Ctrl+C 로 종료 (저장 전에 끄면 지도가 사라짐)'.format(launch), flush=True)

    ekf = start_ekf_if_needed(launch)
    p = subprocess.Popen(['roslaunch', 'limo_bringup', launch], cwd=WS_DIR)
    rviz = None
    try:
        time.sleep(3.0)
        rviz = start_rviz_if_display()
        p.wait()
    except KeyboardInterrupt:
        p.send_signal(signal.SIGINT)
        try:
            p.wait(timeout=15)
        except subprocess.TimeoutExpired:
            p.kill()
    finally:
        stop_group(rviz)
        stop_group(ekf)


if __name__ == '__main__':
    main()
