import atexit
import os
import signal
import subprocess
import sys
import time

# pure_pursuit_agilex.py / pure_pursuit_limopro.py 가 켜질 때 장애물 회피(local_path_planner)도 같이 켜기
#   - 회피 노드에는 주행 노드와 같은 파라미터(v_max, direction 등)를 그대로 넘김
#   - 회피 노드가 첫 회피 상태(/avoid_status)를 보낼 때까지 기다린 뒤 주행 시작
#   - 주행을 끄면(Ctrl+C) 회피 노드도 같이 꺼짐
#   - 회피 없이 주행만(Q1): 명령 뒤에 q1
#   - 회피 노드가 이미 다른 창에서 켜져 있으면 또 켜지 않음

WS_DIR = os.path.dirname(os.path.abspath(__file__))
READY_TIMEOUT = 30.0


def _log(msg):
    print('[pure_pursuit] ' + msg, flush=True)


def _running(script):
    try:
        out = subprocess.check_output(['ps', '-eo', 'args'], universal_newlines=True)
    except Exception:
        return False
    # python 으로 실행 중인 그 파일만 (다른 명령 줄에 이름이 들어 있는 경우는 제외)
    for line in out.splitlines():
        parts = line.split()
        if len(parts) >= 2 and os.path.basename(parts[0]).startswith('python') \
                and any(os.path.basename(p) == script for p in parts[1:3]):
            return True
    return False


def _stop(p):
    if p.poll() is not None:
        return
    p.send_signal(signal.SIGINT)
    try:
        p.wait(timeout=5.0)
    except subprocess.TimeoutExpired:
        p.kill()


def start_local_planner(script, ros_args, ready_cmd):
    if 'q1' in sys.argv[1:]:
        sys.argv[:] = [a for a in sys.argv if a != 'q1']
        _log('q1: 장애물 회피 없이 global path 만 따라감')
        return None
    if _running(script):
        _log(script + ' 가 이미 켜져 있어서 따로 켜지 않습니다.')
        return None

    _log('장애물 회피 함께 시작: python3 {} {}'.format(script, ' '.join(ros_args)).rstrip())
    planner = subprocess.Popen(['python3', os.path.join(WS_DIR, script)] + list(ros_args), cwd=WS_DIR)
    atexit.register(_stop, planner)

    # 회피 노드가 첫 상태를 보낼 때까지 대기 (LIMO 컴퓨터에서 켜지는 데 몇 초 걸림)
    _log('장애물 회피 준비 기다리는 중 (최대 {:.0f}초)...'.format(READY_TIMEOUT))
    waiter = subprocess.Popen(ready_cmd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    t0 = time.time()
    while waiter.poll() is None:
        if planner.poll() is not None:
            waiter.kill()
            _log('장애물 회피가 꺼졌습니다 -> 위 메시지 확인. 주행도 시작하지 않습니다.')
            sys.exit(1)
        if time.time() - t0 > READY_TIMEOUT:
            waiter.kill()
            _log('회피 상태가 아직 안 옵니다 (global path / 위치 확인). 주행 노드를 그대로 시작합니다.')
            return planner
        time.sleep(0.3)
    _log('장애물 회피 준비 완료 -> 주행 시작')
    return planner
