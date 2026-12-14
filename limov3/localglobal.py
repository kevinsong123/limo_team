if __name__ == '__main__':  # LIMO 위에서 실행하면 그 로봇용 파일(_agilex / _limopro)로 자동 전환
    import robot_select
    robot_select.redirect(__file__)

import os
import signal
import subprocess
import sys
import threading
import time

# localization + global path 생성 + global path 발행을 한 번에 실행
#   python3 localglobal.py                       # 맵 이름 기본값 limo_ackermann_map
#   python3 localglobal.py 맵이름
#
# 아래 세 명령을 순서대로 실행하는 것과 같음 (Ctrl+C 한 번이면 모두 종료)
#   1) ros2 launch nav2_bringup localization_launch.py map:=<ws>/맵이름.yaml
#        params_file:=<ws>/nav2_params_limo_tuned.yaml use_sim_time:=true
#   2) python3 global_path_maker.py 맵이름           (localization 이 작동 상태가 된 뒤)
#   3) python3 global_path_publisher.py              (경로 생성이 성공하면, 계속 켜 둠)
#
# localization 이 이미 켜져 있으면 다시 켜지 않음 (두 번 켜면 map_server 가 충돌해서 실패함)

WS_DIR = os.path.dirname(os.path.abspath(__file__))
PARAMS_FILE = os.path.join(WS_DIR, 'nav2_params_limo_tuned.yaml')
READY_TIMEOUT = 60.0          # localization 이 작동 상태가 될 때까지 기다리는 최대 시간 (초)

procs = []                    # 이 스크립트가 켠 프로세스 (종료할 때 정리)


def log(msg):
    print(f'\n[localglobal] {msg}', flush=True)


def localization_running():
    # 같은 이름의 map_server / amcl 이 이미 떠 있는지
    out = subprocess.run(['ps', '-eo', 'cmd'], capture_output=True, text=True).stdout
    return any(
        ('nav2_map_server/map_server' in line or 'nav2_amcl/amcl' in line)
        for line in out.splitlines()
    )


def start(cmd, watch=None):
    # 프로세스 그룹으로 실행 (Ctrl+C 때 자식까지 같이 종료)
    p = subprocess.Popen(
        cmd, cwd=WS_DIR, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
        text=True, bufsize=1, preexec_fn=os.setsid
    )
    procs.append(p)

    def pump():
        for line in p.stdout:
            sys.stdout.write(line)
            sys.stdout.flush()
            if watch is not None:
                watch(line)

    threading.Thread(target=pump, daemon=True).start()
    return p


def stop_all():
    for p in reversed(procs):
        if p.poll() is None:
            try:
                os.killpg(p.pid, signal.SIGINT)
            except ProcessLookupError:
                pass

    deadline = time.time() + 5.0
    for p in reversed(procs):
        try:
            p.wait(timeout=max(0.1, deadline - time.time()))
        except subprocess.TimeoutExpired:
            try:
                os.killpg(p.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass


def main():
    map_name = sys.argv[1] if len(sys.argv) > 1 else 'limo_ackermann_map'
    if map_name.endswith('.yaml'):
        map_name = map_name[:-len('.yaml')]
    map_yaml = os.path.join(WS_DIR, f'{map_name}.yaml')

    if not os.path.isfile(map_yaml):
        log(f'지도가 없습니다: {map_yaml}')
        sys.exit(1)

    # ---------------- 1) localization ----------------
    if localization_running():
        log('localization 이 이미 켜져 있어서 다시 켜지 않습니다.')
    else:
        log(f'[1/3] localization 시작: {map_yaml}')
        state = {'ready': False, 'failed': False}

        def watch(line):
            if 'Managed nodes are active' in line:
                state['ready'] = True
            if 'Aborting bringup' in line or 'Failed to bring up' in line:
                state['failed'] = True

        loc = start([
            'ros2', 'launch', 'nav2_bringup', 'localization_launch.py',
            f'map:={map_yaml}',
            f'params_file:={PARAMS_FILE}',
            'use_sim_time:=true',
        ], watch)

        t0 = time.time()
        while not state['ready']:
            if state['failed'] or loc.poll() is not None:
                log('localization 실행 실패 -> 종료합니다.')
                stop_all()
                sys.exit(1)
            if time.time() - t0 > READY_TIMEOUT:
                log(f'{READY_TIMEOUT:.0f}초 안에 localization 이 작동 상태가 되지 않았습니다 '
                    '(Gazebo 가 켜져 있는지 확인) -> 종료합니다.')
                stop_all()
                sys.exit(1)
            time.sleep(0.2)

        log('localization 작동 중 (초기 위치는 설정 파일의 (0, 0, 0))')

    # ---------------- 2) global path 생성 ----------------
    log(f'[2/3] global path 생성: {map_name}')
    result = subprocess.run(
        ['python3', os.path.join(WS_DIR, 'global_path_maker.py'), map_name], cwd=WS_DIR
    )
    if result.returncode != 0:
        log('global path 생성 실패 -> 종료합니다.')
        stop_all()
        sys.exit(1)

    # ---------------- 3) global path 발행 ----------------
    log('[3/3] global path 발행 시작 (Ctrl+C 로 모두 종료)')
    pub = start(['python3', os.path.join(WS_DIR, 'global_path_publisher.py')])

    while True:
        time.sleep(0.5)
        if pub.poll() is not None:
            log('global_path_publisher 가 종료됐습니다 -> 모두 종료합니다.')
            break
        if any(p.poll() is not None for p in procs if p is not pub):
            log('localization 이 종료됐습니다 -> 모두 종료합니다.')
            break

    stop_all()


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        log('Ctrl+C -> 모두 종료합니다.')
        stop_all()
