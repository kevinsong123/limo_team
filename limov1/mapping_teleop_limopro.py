import os
import signal
import subprocess
import sys
import time

# [LIMO Pro (실제 로봇, ROS2 Humble) 전용] 매핑(cartographer) + 키보드 조종(teleop)을 한 번에
#   python3 mapping_teleop_limopro.py
#   python3 mapping_teleop_limopro.py norviz     # RViz 없이 (ssh -X 창이면 기본으로 전체 화면 RViz 도 켬)
#
# 먼저 켜 둘 것 (다른 터미널):
#   ros2 launch wego teleop_launch.py          # 로봇 드라이버 + 라이다 + EKF
#
# 하는 일:
#   1) ros2 launch wego cartographer_launch.py  (WeGo 가 LIMO Pro 에 맞춰 둔 cartographer 매핑, 뒤에서 실행)
#   2) python3 cmd_to_ack_limopro.py            (teleop 의 /cmd_vel -> 로봇이 받는 /limo/ack_cmd, 뒤에서 실행)
#   3) ros2 run teleop_twist_keyboard teleop_twist_keyboard (속도 0.2, 회전 0.5 로 시작, 이 터미널에서 조종)
#      애커만 차량이라 j/l(제자리 회전)은 안 됨 -> u/o 로 돌면서 전진
# 지도 저장: 다른 터미널에서  python3 map_save.py 맵이름   (이 폴더에 저장)
# 조종을 끝내도(Ctrl+C) 매핑은 켜 둠 -> 저장 후 여기서 Enter 를 누르면 매핑과 변환 종료
# 로그: 이 폴더/log/mapping_limopro_*.log

WS_DIR = os.path.dirname(os.path.abspath(__file__))
LOG_DIR = os.path.join(WS_DIR, 'log')


def log(msg):
    print(f'\n[mapping_limopro] {msg}', flush=True)


def running(pattern):
    out = subprocess.run(['ps', '-eo', 'cmd'], capture_output=True, text=True).stdout
    return any(pattern in line for line in out.splitlines())


RVIZ_CFG = os.path.join(WS_DIR, 'limo_limopro_mapping.rviz')


def carto_env():
    # WeGo cartographer_launch.py 는 자기 RViz(cartographer.rviz)를 항상 켬
    # -> 그 launch 에만 화면 전달을 빼서 WeGo RViz 는 안 뜨게 하고, 아래 전체 화면 RViz 를 대신 띄움
    env = dict(os.environ)
    env.pop('DISPLAY', None)
    return env


def start_rviz_if_display():
    # ssh -X 로 들어온 창(DISPLAY 있음)이면 전체 화면 RViz2 를 노트북에 같이 띄움
    #   지도(만들어지는 중) / 라이다 / global path / 회피 경로 / AMCL 위치 / TF
    # 끄고 싶으면 실행할 때 norviz 추가
    if 'norviz' in sys.argv[1:]:
        return None
    if not os.environ.get('DISPLAY'):
        print('[mapping_limopro] RViz 는 안 켭니다 (화면 전달 없음). 보려면 ssh -X 로 들어온 창에서 실행하세요.', flush=True)
        return None
    out = subprocess.run(['ps', '-eo', 'args'], capture_output=True, text=True).stdout
    if RVIZ_CFG in out:
        return None
    print('[mapping_limopro] RViz 를 노트북 화면에 띄웁니다 (몇 초 걸림)', flush=True)
    return subprocess.Popen(['rviz2', '-d', RVIZ_CFG],
                            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, preexec_fn=os.setsid)


def stop_rviz(p):
    if p is None or p.poll() is not None:
        return
    try:
        os.killpg(p.pid, signal.SIGINT)
        p.wait(timeout=5.0)
    except (ProcessLookupError, subprocess.TimeoutExpired):
        try:
            os.killpg(p.pid, signal.SIGKILL)
        except ProcessLookupError:
            pass


def topic_exists(name):
    try:
        out = subprocess.run(['ros2', 'topic', 'list'], capture_output=True, text=True, timeout=10).stdout
    except subprocess.TimeoutExpired:
        return True
    return name in out.split()


def start_bg(cmd, log_name, env=None):
    os.makedirs(LOG_DIR, exist_ok=True)
    path = os.path.join(LOG_DIR, log_name)
    # 따로 프로세스 그룹: 조종 중 Ctrl+C 가 이쪽까지 끄지 않게
    p = subprocess.Popen(cmd, cwd=WS_DIR, stdout=open(path, 'w'), stderr=subprocess.STDOUT,
                         preexec_fn=os.setsid, env=env)
    return p, path


def stop(p):
    if p is None or p.poll() is not None:
        return
    try:
        os.killpg(p.pid, signal.SIGINT)
        p.wait(timeout=5.0)
    except (ProcessLookupError, subprocess.TimeoutExpired):
        try:
            os.killpg(p.pid, signal.SIGKILL)
        except ProcessLookupError:
            pass


def main():
    if not topic_exists('/scan') or not topic_exists('/odom'):
        log('주의: /scan 또는 /odom 이 안 보입니다. 로봇 드라이버를 먼저 켜세요:\n'
            '  ros2 launch wego teleop_launch.py')

    carto = conv = None

    # 1) cartographer
    if running('cartographer_node') or running('slam_toolbox'):
        log('매핑(cartographer/slam_toolbox)이 이미 켜져 있어서 다시 켜지 않습니다.')
    else:
        carto, path = start_bg(['ros2', 'launch', 'wego', 'cartographer_launch.py'], 'mapping_limopro_carto.log',
                               env=carto_env())
        log(f'cartographer 매핑 시작 (로그: {path})')
        time.sleep(3.0)
        if carto.poll() is not None:
            log(f'cartographer 실행 실패 -> 로그 확인: {path}')
            sys.exit(1)

    # 2) /cmd_vel -> /limo/ack_cmd 변환
    if running('cmd_to_ack'):
        log('cmd_vel -> ack_cmd 변환이 이미 켜져 있어서 다시 켜지 않습니다.')
    else:
        conv, path = start_bg(['python3', os.path.join(WS_DIR, 'cmd_to_ack_limopro.py')],
                              'mapping_limopro_cmd_to_ack.log')
        log('cmd_vel -> /limo/ack_cmd 변환 시작')

    rviz = start_rviz_if_display()

    # 3) 키보드 조종 (이 터미널)
    log('키보드 조종 시작: i 전진 / u,o 돌면서 전진 / k 정지 / Ctrl+C 조종 끝\n'
        '  지도 저장은 다른 터미널에서: python3 map_save.py 맵이름')
    old = signal.signal(signal.SIGINT, signal.SIG_IGN)
    try:
        subprocess.run(
            ['ros2', 'run', 'teleop_twist_keyboard', 'teleop_twist_keyboard',
             '--ros-args', '-p', 'speed:=0.2', '-p', 'turn:=0.5'],
            cwd=WS_DIR, preexec_fn=lambda: signal.signal(signal.SIGINT, signal.SIG_DFL)
        )
    finally:
        signal.signal(signal.SIGINT, old)

    try:
        if carto is not None or conv is not None:
            log('조종 종료. 매핑은 계속 켜져 있습니다.\n'
                '  다른 터미널에서 지도 저장: python3 map_save.py 맵이름\n'
                '  저장이 끝나면 여기서 Enter (또는 Ctrl+C) -> 매핑과 변환 종료')
            try:
                input()
            except (EOFError, KeyboardInterrupt):
                pass
    finally:
        stop_rviz(rviz)
        if conv is not None:
            stop(conv)
        if carto is not None:
            log('cartographer 종료')
            stop(carto)


if __name__ == '__main__':
    main()
