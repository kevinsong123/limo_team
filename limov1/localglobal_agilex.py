#!/usr/bin/env python3
import os
import signal
import subprocess
import sys
import threading
import time

# [agilex LIMO (ROS1 Melodic) 전용] localization + global path 준비 + global path 발행을 한 번에
#   python3 localglobal_agilex.py 지도            # 지도: 이름(q2_map) 또는 .yaml 경로
#
# 먼저 켜 둘 것 (다른 터미널):
#   roslaunch limo_bringup limo_start.launch      # 로봇 드라이버 + 라이다 (/scan, /odom, odom->base_link)
#
# 하는 일:
#   0) odom -> base_link TF 가 없으면 robot_pose_ekf 실행 (agilex 기본 상태는 없음)
#   1) localization (ROS1 map_server + amcl)
#        rosrun map_server map_server <지도.yaml>
#        rosrun amcl amcl scan:=/scan (초기 위치 0,0,0 / 차동 오도메트리 모델 / base_link, odom, map)
#      초기 위치는 (0, 0, 0) = 매핑을 시작한 자리. 다르면 RViz 2D Pose Estimate 로 지정
#   2) global path 준비
#      - maps/<로봇>/ 지도면 같이 저장된 <지도이름>_global_path.csv 사용 (q2_map 은 global_path.csv)
#      - Raceline-Optimization(이 폴더에 포함) + 패키지(python3 install_raceline.py)가 있으면 LIMO 안에서 새로 생성
#      - 없으면(agilex LIMO 기본) 이 폴더의 global_path.csv 를 그대로 사용
#        -> 노트북에서 같은 지도로 만든 global_path.csv 를 이 폴더에 복사해 두어야 함
#   3) python3 global_path_publisher_agilex.py (계속 켜 둠)
# localization 이 이미 켜져 있으면 다시 켜지 않음. Ctrl+C 한 번이면 이 스크립트가 켠 것 모두 종료

WS_DIR = os.path.dirname(os.path.abspath(__file__))
GLOBAL_PATH_CSV = os.path.join(WS_DIR, 'global_path.csv')
READY_TIMEOUT = 30.0

AMCL_PARAMS = [
    '_odom_model_type:=diff',
    '_base_frame_id:=base_link',
    '_odom_frame_id:=odom',
    '_global_frame_id:=map',
    '_use_map_topic:=true',
    '_initial_pose_x:=0.0',
    '_initial_pose_y:=0.0',
    '_initial_pose_a:=0.0',
    '_min_particles:=500',
    '_max_particles:=3000',
    '_laser_min_range:=0.1',
    '_laser_max_range:=8.0',
    '_update_min_d:=0.05',
    '_update_min_a:=0.1',
    '_transform_tolerance:=0.5',
    # [추가] 시작 위치(매핑 시작 자리)를 거의 확실하다고 보고 시작 -> 빨리 자리 잡음
    '_initial_cov_xx:=0.01',
    '_initial_cov_yy:=0.01',
    '_initial_cov_aa:=0.01',
    # [추가] 바퀴 오도메트리는 회전에서 덜 믿고 라이다를 더 믿음 (코너에서 위치 오차가 1 m 가까이 튐)
    '_odom_alpha1:=0.2',
    '_odom_alpha2:=0.2',
    '_odom_alpha3:=0.2',
    '_odom_alpha4:=0.2',
    '_laser_max_beams:=60',
]

# agilex LIMO 기본 상태(limo_start.launch)에서는 odom -> base_link TF 가 없음 (pub_odom_tf 기본 false)
# AgileX 의 limo_amcl.launch / limo_gmapping.launch 와 같은 설정으로 robot_pose_ekf 를 켜서 만들어 줌
EKF_CMD = ['rosrun', 'robot_pose_ekf', 'robot_pose_ekf',
           '_output_frame:=odom', '_base_footprint_frame:=base_link']

procs = []


def log(msg):
    print('\n[localglobal_agilex] ' + msg, flush=True)


def output(cmd):
    # 명령 출력 (종료 코드와 상관없이: 'timeout 4 rosrun tf tf_echo' 는 정상이어도 4초 뒤 실패 코드로 끝남)
    try:
        return subprocess.run(cmd, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL,
                              universal_newlines=True, timeout=15).stdout or ''
    except Exception:
        return ''


def find_map(arg):
    name = os.path.expanduser(arg)
    if not name.endswith('.yaml'):
        name += '.yaml'
    if os.path.isabs(name):
        candidates = [name]
    else:
        candidates = [os.path.join(d, name) for d in (WS_DIR, os.path.expanduser('~'), os.getcwd(),
                                                   os.path.join(WS_DIR, 'maps', 'agilex'))]
    for path in candidates:
        if os.path.isfile(path):
            return os.path.abspath(path), candidates
    return None, candidates


def odom_tf_ok():
    out = output(['timeout', '4', 'rosrun', 'tf', 'tf_echo', 'odom', 'base_link'])
    return 'Translation' in out


def stored_path(map_yaml, map_name):
    # [수정] maps/<로봇>/ 안의 지도별 경로: <지도이름>_global_path.csv (한 폴더에 지도 여러 개)
    #        예전 이름 global_path.csv 는 q2_map 것 (먼저 올린 지도)
    d = os.path.dirname(map_yaml)
    if not d.startswith(os.path.join(WS_DIR, 'maps') + os.sep):
        return None
    for name in [map_name + '_global_path.csv'] + (['global_path.csv'] if map_name == 'q2_map' else []):
        if os.path.isfile(os.path.join(d, name)):
            return os.path.join(d, name)
    return None


def raceline_available():
    import robot_path
    return robot_path.available(log)


def start(cmd, prefix):
    p = subprocess.Popen(cmd, cwd=WS_DIR, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                         universal_newlines=True, bufsize=1, preexec_fn=os.setsid)
    procs.append(p)

    def pump():
        for line in p.stdout:
            sys.stdout.write('[{}] {}'.format(prefix, line))
            sys.stdout.flush()

    threading.Thread(target=pump, daemon=True).start()
    return p


def stop_all():
    for p in reversed(procs):
        if p.poll() is None:
            try:
                os.killpg(p.pid, signal.SIGINT)
            except ProcessLookupError:
                pass
    deadline = time.time() + 8.0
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
# localglobal_agilex_remote.py 의 동작을 함:
#   LIMO 지도 가져오기 -> 노트북 컨테이너에서 global path 생성 -> LIMO 로 전송 -> ssh 로 LIMO 에서 이 스크립트 실행
#   옵션: --host agilex@172.20.10.x / --skip-path / --max-half-width 0.8
def on_laptop():
    import shutil
    if shutil.which('docker') is None:
        return False
    return subprocess.call(['docker', 'inspect', 'limo_gazebo_humble'],
                           stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL) == 0


def main():
    if on_laptop():
        sys.path.insert(0, WS_DIR)
        import localglobal_agilex_remote as remote
        remote.main()
        return

    if len(sys.argv) < 2:
        print('사용법: python3 localglobal_agilex.py 지도이름_또는_지도.yaml경로\n'
              '  예) python3 localglobal_agilex.py q2_map')
        sys.exit(1)

    map_yaml, candidates = find_map(sys.argv[1])
    if map_yaml is None:
        log('지도를 찾을 수 없습니다. 확인한 위치:\n  ' + '\n  '.join(candidates))
        sys.exit(1)
    map_name = os.path.splitext(os.path.basename(map_yaml))[0]

    nodes = output(['rosnode', 'list'])
    if not nodes:
        log('ROS master 에 연결할 수 없습니다. 먼저 로봇을 켜세요:\n  roslaunch limo_bringup limo_start.launch')
        sys.exit(1)
    topics = output(['rostopic', 'list']).split()
    if '/scan' not in topics or '/odom' not in topics:
        log('주의: /scan 또는 /odom 이 안 보입니다. 로봇 드라이버가 켜져 있는지 확인하세요.')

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
    if '/amcl' in nodes.split() or 'amcl/amcl' in output(['ps', '-eo', 'cmd']):
        log('localization(amcl) 이 이미 켜져 있어서 다시 켜지 않습니다.')
    else:
        if odom_tf_ok():
            log('odom -> base_link TF 확인')
        else:
            log('odom -> base_link TF 가 없어서 robot_pose_ekf 를 켭니다 (AgileX launch 와 같은 설정)')
            start(EKF_CMD, 'ekf')
            t0 = time.time()
            while not odom_tf_ok():
                if time.time() - t0 > 15.0:
                    log('robot_pose_ekf 를 켰지만 odom -> base_link TF 가 안 나옵니다.\n'
                        '  대신 로봇을 이렇게 켜 보세요: roslaunch limo_bringup limo_start.launch pub_odom_tf:=true')
                    stop_all()
                    sys.exit(1)
                time.sleep(1.0)
            log('odom -> base_link TF 확인')

        log('[1/3] localization 시작 (map_server + amcl): ' + map_yaml)
        start(['rosrun', 'map_server', 'map_server', map_yaml, '__name:=map_server'], 'map_server')
        # [참고] AgileX 의 amcl_params_omni.yaml 도 시험했지만 (update_min 0.25 m / 0.5 rad)
        # 시작 직후 위치를 늦게 잡아 오차 0.8 m, 불확실성 0.2~0.3 m / 12도 -> 아래 설정 사용
        # 예전에 불러온 /amcl 설정이 roscore 에 남아 있으면 섞이므로 지우고 시작
        subprocess.call(['rosparam', 'delete', '/amcl'], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        start(['rosrun', 'amcl', 'amcl', 'scan:=/scan'] + AMCL_PARAMS, 'amcl')

        t0 = time.time()
        while True:
            nodes = output(['rosnode', 'list']).split()
            # map_server 는 이름 뒤에 숫자가 붙을 수 있음 (예: /map_server_1796...)
            if any(n.startswith('/amcl') for n in nodes) and any(n.startswith('/map_server') for n in nodes):
                break
            if any(p.poll() is not None for p in procs):
                log('localization 실행 실패 -> 종료합니다.')
                stop_all()
                sys.exit(1)
            if time.time() - t0 > READY_TIMEOUT:
                log('{:.0f}초 안에 localization 이 켜지지 않았습니다 -> 종료합니다.'.format(READY_TIMEOUT))
                stop_all()
                sys.exit(1)
            time.sleep(0.5)
        time.sleep(2.0)
        log('localization 작동 중 (초기 위치 (0, 0, 0). 다르면 RViz 2D Pose Estimate 로 지정)')

    # ---------------- 2) global path 준비 ----------------
    maker = os.path.join(WS_DIR, 'global_path_maker.py')
    stored = stored_path(map_yaml, map_name)
    if stored:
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
        log('[2/3] LIMO 안에서 경로를 만들 수 없어서 기존 경로를 사용합니다: {}\n'
            '  (같은 지도로 노트북에서 만든 global_path.csv 인지 확인하세요)'.format(GLOBAL_PATH_CSV))
    else:
        log('[2/3] global_path.csv 가 없습니다.\n'
            '  노트북 컨테이너에서 이 지도로 global_path_maker.py 를 돌려 만든 global_path.csv 를\n'
            '  이 폴더({})에 복사한 뒤 다시 실행하세요.'.format(WS_DIR))
        stop_all()
        sys.exit(1)

    # ---------------- 3) global path 발행 ----------------
    log('[3/3] global path 발행 시작 (Ctrl+C 로 모두 종료)')
    pub = start(['python3', os.path.join(WS_DIR, 'global_path_publisher_agilex.py')], 'global_path')
    # [추가] 자동 위치 재추정: 주행 중 차를 다른 곳에 옮겨도 라이다로 위치를 다시 찾아 AMCL 을 다시 시작
    log('자동 위치 재추정(relocalizer) 시작 - 차를 옮기면 정지 -> 위치 다시 찾기 -> 주행 재개')
    rel = start(['python3', os.path.join(WS_DIR, 'relocalizer_agilex.py')], 'relocalizer')

    rel_alive = True
    while True:
        time.sleep(0.5)
        if pub.poll() is not None:
            log('global_path_publisher 가 종료됐습니다 -> 모두 종료합니다.')
            break
        if rel_alive and rel.poll() is not None:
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
