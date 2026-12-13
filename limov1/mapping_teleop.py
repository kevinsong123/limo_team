if __name__ == '__main__':  # LIMO 위에서 실행하면 그 로봇용 파일(_agilex / _limopro)로 자동 전환
    import robot_select
    robot_select.redirect(__file__)

import os
import signal
import subprocess
import sys
import time

# 매핑(slam_toolbox) + 키보드 조종(teleop)을 한 번에 실행
#   python3 mapping_teleop.py
#
# 아래 두 명령을 같이 실행하는 것과 같음
#   ros2 launch slam_toolbox online_async_launch.py use_sim_time:=true slam_params_file:=<ws>/slam_limo.yaml
#   ros2 run teleop_twist_keyboard teleop_twist_keyboard
#
# - slam_toolbox 는 뒤에서 실행 (로그는 ws_limo_humble/log/mapping_slam.log)
# - 이 터미널에서 바로 키보드 조종 (i: 전진, j/l: 회전, k: 정지, ...)
# - 지도 저장은 다른 터미널에서: python3 map_save.py [맵이름]  (ws_limo_humble 에 저장)
# - 조종을 끝내도(Ctrl+C) slam_toolbox 는 켜 둠 -> 저장 후 Enter 를 누르면 종료

WS_DIR = os.path.dirname(os.path.abspath(__file__))
SLAM_PARAMS = os.path.join(WS_DIR, 'slam_limo.yaml')
SLAM_LOG = os.path.join(WS_DIR, 'log', 'mapping_slam.log')


def log(msg):
    print(f'\n[mapping] {msg}', flush=True)


def slam_running():
    out = subprocess.run(['ps', '-eo', 'cmd'], capture_output=True, text=True).stdout
    return any('async_slam_toolbox_node' in line or 'sync_slam_toolbox_node' in line
               for line in out.splitlines())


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
    slam = None

    if slam_running():
        log('slam_toolbox 가 이미 켜져 있어서 다시 켜지 않습니다.')
    else:
        os.makedirs(os.path.dirname(SLAM_LOG), exist_ok=True)
        log(f'slam_toolbox 시작 (로그: {SLAM_LOG})')
        logf = open(SLAM_LOG, 'w')
        # 따로 프로세스 그룹으로 실행: 조종 중 Ctrl+C 가 slam_toolbox 까지 끄지 않게
        slam = subprocess.Popen(
            ['ros2', 'launch', 'slam_toolbox', 'online_async_launch.py',
             'use_sim_time:=true', f'slam_params_file:={SLAM_PARAMS}'],
            cwd=WS_DIR, stdout=logf, stderr=subprocess.STDOUT, preexec_fn=os.setsid
        )
        time.sleep(3.0)
        if slam.poll() is not None:
            log(f'slam_toolbox 실행 실패 -> 로그 확인: {SLAM_LOG}')
            sys.exit(1)

    log('키보드 조종 시작 (조종을 끝내려면 Ctrl+C)')
    # 조종 중 Ctrl+C 는 teleop 만 받도록 이 스크립트는 잠시 무시
    old = signal.signal(signal.SIGINT, signal.SIG_IGN)
    try:
        subprocess.run(
            ['ros2', 'run', 'teleop_twist_keyboard', 'teleop_twist_keyboard'],
            cwd=WS_DIR, preexec_fn=lambda: signal.signal(signal.SIGINT, signal.SIG_DFL)
        )
    finally:
        signal.signal(signal.SIGINT, old)

    # [수정] 저장은 map_save.py 로: 조종을 끝내도 slam_toolbox 는 저장할 때까지 계속 켜 둠
    try:
        if slam is not None:
            log('조종 종료. slam_toolbox 는 계속 켜져 있습니다.\n'
                '  다른 터미널에서 지도 저장: python3 map_save.py [맵이름]\n'
                '  저장이 끝나면 여기서 Enter (또는 Ctrl+C) -> slam_toolbox 종료')
            try:
                input()
            except (EOFError, KeyboardInterrupt):
                pass
    finally:
        if slam is not None:
            log('slam_toolbox 종료')
            stop(slam)


if __name__ == '__main__':
    main()
