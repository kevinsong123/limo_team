#!/usr/bin/env python3
import os
import signal
import subprocess
import sys
import time

# [agilex LIMO (ROS1 Melodic) 전용] 매핑(gmapping) + 키보드 조종(teleop)을 한 번에
#   python3 mapping_teleop_agilex.py
#   python3 mapping_teleop_agilex.py cartographer
#   python3 mapping_teleop_agilex.py norviz      # RViz 없이 (ssh -X 창이면 기본으로 전체 화면 RViz 도 켬)
#
# 먼저 켜 둘 것 (다른 터미널):
#   roslaunch limo_bringup limo_start.launch
# 하는 일:
#   1) roslaunch limo_bringup limo_gmapping.launch (또는 limo_cartographer.launch) - 뒤에서 실행
#   2) rosrun teleop_twist_keyboard teleop_twist_keyboard.py (속도 0.2, 회전 0.5 로 시작) - 이 터미널에서 조종
#      agilex LIMO 드라이버는 /cmd_vel 을 바로 받으므로 명령 변환은 필요 없음
# 지도 저장: 다른 터미널에서 python3 map_save_agilex.py 맵이름
# 조종을 끝내도(Ctrl+C) 매핑은 켜 둠 -> 저장 후 여기서 Enter 를 누르면 매핑 종료
# 로그: 이 폴더/log/mapping_agilex.log

WS_DIR = os.path.dirname(os.path.abspath(__file__))
LOG_DIR = os.path.join(WS_DIR, 'log')


def log(msg):
    print('\n[mapping_teleop_agilex] ' + msg, flush=True)


def output(cmd):
    # 명령 출력 (종료 코드와 상관없이: 'timeout 4 rosrun tf tf_echo' 는 정상이어도 4초 뒤 실패 코드로 끝남)
    try:
        return subprocess.run(cmd, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL,
                              universal_newlines=True, timeout=15).stdout or ''
    except Exception:
        return ''


def stop(p):
    if p is None or p.poll() is not None:
        return
    try:
        os.killpg(p.pid, signal.SIGINT)
        p.wait(timeout=15)
    except (ProcessLookupError, subprocess.TimeoutExpired):
        try:
            os.killpg(p.pid, signal.SIGKILL)
        except ProcessLookupError:
            pass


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

    topics = output(['rostopic', 'list']).split()
    if '/scan' not in topics or '/odom' not in topics:
        log('주의: /scan 또는 /odom 이 안 보입니다. 로봇 드라이버를 먼저 켜세요:\n'
            '  roslaunch limo_bringup limo_start.launch')

    slam = None
    ekf = None
    if any(p in output(['ps', '-eo', 'cmd']) for p in ('slam_gmapping', 'cartographer_node')):
        log('매핑이 이미 켜져 있어서 다시 켜지 않습니다.')
    else:
        ekf = start_ekf_if_needed(launch)
        os.makedirs(LOG_DIR, exist_ok=True)
        path = os.path.join(LOG_DIR, 'mapping_agilex.log')
        slam = subprocess.Popen(['roslaunch', 'limo_bringup', launch], cwd=WS_DIR,
                                stdout=open(path, 'w'), stderr=subprocess.STDOUT, preexec_fn=os.setsid)
        log('{} 매핑 시작 (로그: {})'.format(launch, path))
        time.sleep(3.0)
        if slam.poll() is not None:
            log('매핑 실행 실패 -> 로그 확인: ' + path)
            stop_group(ekf)
            sys.exit(1)

    rviz = start_rviz_if_display()

    log('키보드 조종 시작: i 전진 / u,o 돌면서 전진 (애커만이라 j,l 제자리 회전은 안 됨) / k 정지 / Ctrl+C 조종 끝\n'
        '  지도 저장은 다른 터미널에서: python3 map_save_agilex.py 맵이름')
    old = signal.signal(signal.SIGINT, signal.SIG_IGN)
    try:
        subprocess.call(['rosrun', 'teleop_twist_keyboard', 'teleop_twist_keyboard.py',
                         '_speed:=0.2', '_turn:=0.5'],
                        cwd=WS_DIR, preexec_fn=lambda: signal.signal(signal.SIGINT, signal.SIG_DFL))
    finally:
        signal.signal(signal.SIGINT, old)

    try:
        if slam is not None:
            log('조종 종료. 매핑은 계속 켜져 있습니다.\n'
                '  다른 터미널에서 지도 저장: python3 map_save_agilex.py 맵이름\n'
                '  저장이 끝나면 여기서 Enter (또는 Ctrl+C) -> 매핑 종료')
            try:
                input()
            except (EOFError, KeyboardInterrupt):
                pass
    finally:
        if slam is not None:
            log('매핑 종료')
            stop(slam)
        stop_group(rviz)
        stop_group(ekf)


if __name__ == '__main__':
    main()
