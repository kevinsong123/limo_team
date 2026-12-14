import os
import signal
import subprocess
import sys
import time

# [LIMO Pro (실제 로봇)] 매핑(cartographer)만 실행 (키보드 조종 없음, 로봇 조종기로 운전할 때)
#   python3 mapping_limopro.py
#   python3 mapping_limopro.py norviz     # RViz 없이 (ssh -X 창이면 기본으로 전체 화면 RViz 도 켬)
#
# 먼저 켜 둘 것 (다른 터미널):
#   ros2 launch wego teleop_launch.py          # 로봇 드라이버 + 라이다 + EKF
# 아래 명령과 같음:
#   ros2 launch wego cartographer_launch.py    # WeGo 가 LIMO Pro 에 맞춰 둔 cartographer 매핑
# 매핑 + 키보드 조종을 한 번에 하려면: python3 mapping_teleop_limopro.py
# 지도 저장: 다른 터미널에서  python3 map_save.py 맵이름   (저장한 뒤 여기서 Ctrl+C)

WS_DIR = os.path.dirname(os.path.abspath(__file__))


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


def main():
    out = subprocess.run(['ps', '-eo', 'cmd'], capture_output=True, text=True).stdout
    if any(('cartographer_node' in l or 'slam_toolbox_node' in l) for l in out.splitlines()):
        print('[mapping_limopro] 매핑(cartographer/slam_toolbox)이 이미 켜져 있습니다. 다시 켜지 않습니다.')
        sys.exit(0)

    if not topic_exists('/scan') or not topic_exists('/odom'):
        print('[mapping_limopro] 주의: /scan 또는 /odom 이 안 보입니다. 로봇 드라이버를 먼저 켜세요:\n'
              '  ros2 launch wego teleop_launch.py', flush=True)

    print('[mapping_limopro] cartographer 매핑 시작 (조종기로 트랙을 한 바퀴 도세요)\n'
          '  지도 저장: 다른 터미널에서 python3 map_save.py 맵이름\n'
          '  저장한 뒤 여기서 Ctrl+C 로 종료 (저장 전에 끄면 지도가 사라짐)', flush=True)
    p = subprocess.Popen(['ros2', 'launch', 'wego', 'cartographer_launch.py'], cwd=WS_DIR, env=carto_env())
    rviz = None
    try:
        time.sleep(3.0)
        rviz = start_rviz_if_display()
        p.wait()
    except KeyboardInterrupt:
        # 매핑까지 확실히 종료 (Ctrl+C 가 이 스크립트에만 간 경우 대비)
        p.send_signal(signal.SIGINT)
        try:
            p.wait(timeout=10)
        except subprocess.TimeoutExpired:
            p.kill()
    finally:
        stop_rviz(rviz)


if __name__ == '__main__':
    main()
