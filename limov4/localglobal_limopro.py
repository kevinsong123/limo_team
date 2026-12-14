import os
import signal
import subprocess
import sys
import threading
import time

# [LIMO Pro (실제 로봇, ROS2 Humble) 전용] localization + global path 준비 + global path 발행을 한 번에
#   python3 localglobal_limopro.py 지도            # 지도: 이름(q2_map) 또는 .yaml 경로(~/q2_map.yaml)
#
# 먼저 켜 둘 것 (다른 터미널):
#   ros2 launch wego teleop_launch.py              # 로봇 드라이버 + 라이다 + EKF (/scan, /odom, odom->base_link)
#
# 하는 일:
#   1) ros2 launch nav2_bringup localization_launch.py map:=<지도.yaml>
#        params_file:=<이 폴더>/nav2_params_limopro.yaml use_sim_time:=false
#      (초기 위치는 설정 파일의 (0, 0, 0) = 매핑을 시작한 자리. 다르면 RViz 2D Pose Estimate 로 지정)
#   2) global path 준비
#      - maps/<로봇>/ 지도면 같이 저장된 <지도이름>_global_path.csv 사용 (q2_map 은 global_path.csv)
#      - Raceline-Optimization(이 폴더에 포함) + 패키지(python3 install_raceline.py)가 있으면 LIMO 안에서 새로 생성
#      - 없으면(LIMO Pro 기본) 이 폴더의 global_path.csv 를 그대로 사용
#        -> 노트북에서 같은 지도로 만든 global_path.csv 를 이 폴더에 복사해 두어야 함
#   3) python3 global_path_publisher.py (계속 켜 둠)
#
# Gazebo 와 다른 점: use_sim_time false, 설정 파일 nav2_params_limopro.yaml, 지도 위치를 직접 지정
# localization 이 이미 켜져 있으면 다시 켜지 않음. Ctrl+C 한 번이면 이 스크립트가 켠 것 모두 종료

WS_DIR = os.path.dirname(os.path.abspath(__file__))
PARAMS_FILE = os.path.join(WS_DIR, 'nav2_params_limopro.yaml')
GLOBAL_PATH_CSV = os.path.join(WS_DIR, 'global_path.csv')
READY_TIMEOUT = 60.0

procs = []


def log(msg):
    print(f'\n[localglobal_limopro] {msg}', flush=True)


def find_map(arg):
    # 이름 또는 경로 -> 지도 yaml 절대 경로 (이 폴더 -> 홈 -> 현재 폴더 순서로 찾음)
    map_filename = os.path.expanduser(arg)
    if not map_filename.endswith('.yaml'):
        map_filename += '.yaml'
    if os.path.isabs(map_filename):
        candidates = [map_filename]
    else:
        candidates = [
            os.path.join(directory, map_filename)
            for directory in (WS_DIR, os.path.expanduser('~'), os.getcwd(),
                              os.path.join(WS_DIR, 'maps', 'limopro'))
        ]
    for path in candidates:
        if os.path.isfile(path):
            return os.path.abspath(path), candidates
    return None, candidates


def stored_path(map_yaml, map_name):
    # [수정] maps/<로봇>/ 안의 지도별 경로: <지도이름>_global_path.csv (한 폴더에 지도 여러 개)
    #        예전 이름 global_path.csv 는 q2_map 것 (먼저 올린 지도)
    map_directory = os.path.dirname(map_yaml)
    if not map_directory.startswith(os.path.join(WS_DIR, 'maps') + os.sep):
        return None
    for route_filename in [map_name + '_global_path.csv'] + (['global_path.csv'] if map_name == 'q2_map' else []):
        if os.path.isfile(os.path.join(map_directory, route_filename)):
            return os.path.join(map_directory, route_filename)
    return None


def raceline_available():
    import robot_path
    return robot_path.available(log)


def localization_running():
    out = subprocess.run(['ps', '-eo', 'cmd'], capture_output=True, text=True).stdout
    return any(('nav2_map_server/map_server' in l or 'nav2_amcl/amcl' in l) for l in out.splitlines())


def topic_exists(name):
    try:
        out = subprocess.run(['ros2', 'topic', 'list'], capture_output=True, text=True, timeout=10).stdout
    except subprocess.TimeoutExpired:
        return True       # 확인 실패는 막지 않음
    return name in out.split()


def start(cmd, watch=None):
    p = subprocess.Popen(cmd, cwd=WS_DIR, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                         text=True, bufsize=1, start_new_session=True)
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


# ---------------- 노트북에서 실행했을 때 ----------------
# 노트북(Docker 컨테이너 limo_gazebo_humble 이 있는 PC)에서 같은 명령을 치면
# localglobal_limopro_remote.py 의 동작을 함:
#   LIMO 지도 가져오기 -> 노트북 컨테이너에서 global path 생성 -> LIMO 로 전송 -> ssh 로 LIMO 에서 이 스크립트 실행
#   옵션: --host wego@172.20.10.x / --skip-path / --max-half-width 0.8
def on_laptop():
    import shutil
    if shutil.which('docker') is None:
        return False
    return subprocess.call(['docker', 'inspect', 'limo_gazebo_humble'],
                           stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL) == 0


def main():
    validated_route = os.environ.get('LIMO4_ROUTE_CSV')
    if not validated_route and on_laptop():
        sys.path.insert(0, WS_DIR)
        import localglobal_limopro_remote as remote
        remote.main()
        return

    if len(sys.argv) < 2:
        print('사용법: python3 localglobal_limopro.py 지도이름_또는_지도.yaml경로\n'
              '  예) python3 localglobal_limopro.py q2_map\n'
              '      python3 localglobal_limopro.py ~/q2_map.yaml')
        sys.exit(1)

    map_yaml, candidates = find_map(sys.argv[1])
    if map_yaml is None:
        log('지도를 찾을 수 없습니다. 확인한 위치:\n  ' + '\n  '.join(candidates))
        sys.exit(1)
    map_name = os.path.splitext(os.path.basename(map_yaml))[0]

    # 로봇 드라이버가 켜져 있는지 (없으면 AMCL 이 위치를 못 잡음)
    if not topic_exists('/scan') or not topic_exists('/odom'):
        log('주의: /scan 또는 /odom 이 안 보입니다. 로봇 드라이버를 먼저 켜세요:\n'
            '  ros2 launch wego teleop_launch.py')

    # [추가] 매핑(cartographer / slam_toolbox / gmapping)이 켜져 있으면 그 지도가 /map 으로 계속 나와서
    # AMCL 이 1초마다 새 지도를 받고 처음부터 다시 시작함 (실측: LIMO Pro 에서 위치가 안 잡힘) -> 먼저 끄게 함
    mapping = [n for n in ('cartographer_node', 'slam_toolbox', 'slam_gmapping')
               if n in subprocess.run(['ps', '-eo', 'args'], stdout=subprocess.PIPE,
                                      universal_newlines=True).stdout]
    if mapping:
        log('매핑({})이 아직 켜져 있습니다. 매핑 지도가 localization 지도를 덮어써서 위치가 안 잡힙니다.\n'
            '  지도를 저장했는지 확인하고, 매핑 창에서 Ctrl+C 로 끈 뒤 다시 실행하세요.'.format(', '.join(mapping)))
        sys.exit(1)

    # ---------------- 1) localization ----------------
    if validated_route and (not os.path.isfile(validated_route) or localization_running()):
        log('검증 경로가 없거나 기존 위치추정 노드가 실행 중입니다. 기존 경로 창을 종료한 뒤 다시 실행하세요.')
        sys.exit(1)
    if localization_running():
        log('localization 이 이미 켜져 있어서 다시 켜지 않습니다.')
    else:
        log(f'[1/3] localization 시작 (실제 로봇, use_sim_time=false): {map_yaml}')
        state = {'ready': False, 'failed': False}

        def watch(line):
            if 'Managed nodes are active' in line:
                state['ready'] = True
            if 'Aborting bringup' in line or 'Failed to bring up' in line:
                state['failed'] = True

        loc = start(['ros2', 'launch', 'nav2_bringup', 'localization_launch.py',
                     f'map:={map_yaml}', f'params_file:={PARAMS_FILE}', 'use_sim_time:=false'], watch)

        t0 = time.time()
        while not state['ready']:
            if state['failed'] or loc.poll() is not None:
                log('localization 실행 실패 -> 종료합니다.')
                stop_all()
                sys.exit(1)
            if time.time() - t0 > READY_TIMEOUT:
                log(f'{READY_TIMEOUT:.0f}초 안에 localization 이 작동 상태가 되지 않았습니다 -> 종료합니다.')
                stop_all()
                sys.exit(1)
            time.sleep(0.2)
        log('localization 작동 중. RViz의 2D Pose Estimate로 초기 위치와 방향을 지정하세요.')

    # ---------------- 2) global path 준비 ----------------
    maker = os.path.join(WS_DIR, 'global_path_maker.py')
    stored = stored_path(map_yaml, map_name)
    if validated_route:
        log('[2/3] 선택한 지도에서 검사한 경로를 사용합니다: ' + validated_route)
    elif stored:
        # git 의 maps/<로봇>/ 지도를 쓰면 같이 저장된 경로를 복사해서 사용 (clone 만 해도 동작)
        import shutil
        shutil.copy2(stored, GLOBAL_PATH_CSV)
        log('[2/3] 지도와 같이 저장된 경로를 사용합니다: ' + stored)
    elif raceline_available() and os.path.isfile(maker):
        log('[2/3] global path 생성 (LIMO 안에서): ' + map_name)
        import robot_path
        if not robot_path.make(map_yaml, map_name, log):
            log('global path 생성 실패 -> 종료합니다.')
            stop_all()
            sys.exit(1)
    elif os.path.isfile(GLOBAL_PATH_CSV):
        log(f'[2/3] Raceline-Optimization 이 없어서 기존 경로를 사용합니다: {GLOBAL_PATH_CSV}\n'
            '  (같은 지도로 노트북에서 만든 global_path.csv 인지 확인하세요)')
    else:
        log('[2/3] global_path.csv 가 없습니다.\n'
            '  노트북 컨테이너에서 이 지도로 global_path_maker.py 를 돌려 만든 global_path.csv 를\n'
            f'  이 폴더({WS_DIR})에 복사한 뒤 다시 실행하세요.')
        stop_all()
        sys.exit(1)

    # ---------------- 3) global path 발행 ----------------
    log('[3/3] global path 발행 시작 (Ctrl+C 로 모두 종료)')
    pub = start(['python3', os.path.join(WS_DIR, 'global_path_publisher.py')])
    # [추가] 자동 위치 재추정: 주행 중 차를 다른 곳에 옮겨도 라이다로 위치를 다시 찾아 AMCL 을 다시 시작
    log('자동 위치 재추정(relocalizer) 시작 - 차를 옮기면 정지 -> 위치 다시 찾기 -> 주행 재개')
    rel = start(['python3', os.path.join(WS_DIR, 'relocalizer.py'), '--ros-args', '-p', 'use_sim_time:=false'])

    rel_alive = True
    while True:
        time.sleep(0.5)
        if pub.poll() is not None:
            log('global_path_publisher 가 종료됐습니다 -> 모두 종료합니다.')
            break
        if rel_alive and rel.poll() is not None:
            if validated_route:
                log('relocalizer가 종료됐습니다 -> 위치 확인과 경로 발행을 종료합니다.')
                break
            log('relocalizer 가 종료됐습니다 (자동 위치 재추정 없이 계속)')
            rel_alive = False
        if any(p.poll() is not None for p in procs if p is not pub and p is not rel):
            log('localization 이 종료됐습니다 -> 모두 종료합니다.')
            break

    stop_all()


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        log('Ctrl+C -> 모두 종료합니다.')
        stop_all()
