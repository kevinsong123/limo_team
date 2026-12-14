#!/usr/bin/env python3
import argparse
import os
import re
import shutil
import subprocess
import sys

# [노트북에서 실행] LIMO Pro (WeGo, ROS2 Humble) 의 localization + global path 생성 + global path 발행을 한 줄로
#   python3 localglobal_limopro_remote.py q2_map
#   python3 localglobal_limopro_remote.py q2_map --host wego@172.20.10.9
#   python3 localglobal_limopro_remote.py q2_map --skip-path        # 이미 만든 경로를 그대로 쓸 때
#   python3 localglobal_limopro_remote.py q2_map --max-half-width 0.8   # 폭을 직접 지정 (안 주면 1.0 부터 줄여 가며 자동 시도)
#
# LIMO Pro 에는 경로 최적화 프로그램(Raceline-Optimization)이 없어서,
# 경로 생성만 노트북의 Docker 컨테이너에서 하고 나머지는 LIMO 에서 함:
#   1) LIMO 의 ~/LIMO/맵이름.yaml/.pgm 을 노트북으로 가져옴 (scp)
#   2) 노트북 컨테이너에서 global_path_maker.py 로 global_path.csv 생성
#      (Gazebo 용 ws_limo_humble/global_path.csv 를 덮어쓰지 않도록 별도 폴더에서)
#   3) 만든 global_path.csv 를 LIMO 의 ~/LIMO 로 보냄 (scp)
#   4) LIMO 에서 python3 localglobal_limopro.py 맵이름 실행
#      -> localization(nav2 map_server + amcl) -> global_path_publisher
#      LIMO Pro 의 ~/.bashrc 는 접속할 때 환경 번호(1~3)를 입력받는 메뉴가 있어서 bash -i 로는 못 씀
#      -> ~/.bashrc 의 ROS 설정만 똑같이 불러옴 (ROS_LOCALHOST_ONLY=1, ROS_DOMAIN_ID 기본)
#         다른 창(teleop_launch 등)과 같은 설정이라 서로 통신됨
#      이 터미널에 LIMO 로그가 그대로 나오고, Ctrl+C 한 번이면 LIMO 쪽도 모두 종료
#
# 필요: 노트북 -> LIMO SSH 키 접속 (ssh-copy-id), 노트북 Docker 컨테이너 limo_gazebo_humble
# 먼저 LIMO 에서 로봇 드라이버를 켜 둘 것: ros2 launch wego teleop_launch.py

WS_DIR = os.path.dirname(os.path.abspath(__file__))
CONTAINER = 'limo_gazebo_humble'
RACELINE_DIR = '/home/hongsumin/Raceline-Optimization'      # 컨테이너 안 경로
ROBOT_DIR = '~/LIMO'
ROS2_SETUP = ('source /opt/ros/humble/setup.bash; source ~/wego_ws/install/setup.bash; '
              'export ROS_LOCALHOST_ONLY=1; export PYTHONPATH=/usr/lib/python3.10/dist-packages:$PYTHONPATH')


def log(msg):
    print(f'\n[localglobal_limopro_remote] {msg}', flush=True)


def run(cmd, **kw):
    return subprocess.run(cmd, **kw)


def ssh(host, command, tty=False, check=True, capture=False):
    cmd = ['ssh', '-o', 'BatchMode=yes', '-o', 'ConnectTimeout=8']
    if tty:
        cmd.append('-t')
    cmd += [host, command]
    r = run(cmd, capture_output=capture, text=True)
    if check and r.returncode != 0:
        raise RuntimeError(f'LIMO 명령 실패: {command}\n{(r.stderr or "") if capture else ""}')
    return r


def ensure_container():
    r = run(['docker', 'inspect', '-f', '{{.State.Running}}', CONTAINER], capture_output=True, text=True)
    if r.returncode != 0:
        raise RuntimeError(f'Docker 컨테이너 {CONTAINER} 가 없습니다.')
    if r.stdout.strip() != 'true':
        log(f'Docker 컨테이너 {CONTAINER} 가 꺼져 있어서 켭니다.')
        run(['docker', 'start', CONTAINER], check=True, capture_output=True)


def make_path(host, map_name, max_half_width=None):
    work = os.path.join(WS_DIR, 'remote_paths', host.split('@')[-1].replace('.', '_'))
    os.makedirs(work, exist_ok=True)

    # 1) 지도 가져오기
    log(f'[1/4] LIMO 지도 가져오기: {host}:{ROBOT_DIR}/{map_name}.yaml')
    yaml_text = ssh(host, f'cat {ROBOT_DIR}/{map_name}.yaml', capture=True).stdout
    m = re.search(r'^\s*image:\s*(.+)$', yaml_text, re.M)
    if not m:
        raise RuntimeError('지도 yaml 에 image 항목이 없습니다.')
    image = m.group(1).strip().strip('"').strip("'")
    remote_img = image if image.startswith('/') else f'{ROBOT_DIR}/{image}'
    img_name = os.path.basename(image)
    run(['scp', '-q', '-o', 'BatchMode=yes', f'{host}:{remote_img}', os.path.join(work, img_name)], check=True)
    # 이미지 경로를 파일 이름만 남김 (LIMO 의 절대 경로는 노트북에 없음)
    yaml_local = re.sub(r'^\s*image:.*$', f'image: {img_name}', yaml_text, flags=re.M)
    with open(os.path.join(work, f'{map_name}.yaml'), 'w') as f:
        f.write(yaml_local)

    # 2) 경로 생성 (컨테이너, 별도 폴더)
    shutil.copy2(os.path.join(WS_DIR, 'global_path_maker.py'), os.path.join(work, 'global_path_maker.py'))
    out_csv = os.path.join(work, 'global_path.csv')
    if os.path.exists(out_csv):
        os.replace(out_csv, out_csv + '.prev')
    ensure_container()
    log(f'[2/4] 노트북 컨테이너에서 global path 생성: {map_name}')
    # 실제 코스(넓은 방 + 가운데 칸막이)는 폭이 넓어 그대로 최적화하면 법선이 교차함 -> 양쪽 폭 상한
    # [추가] 실패하면 폭 상한을 줄여 가며 자동으로 다시 시도
    # (실측: LIMO Pro 로 만든 지도는 칸막이 끝 커브가 좁아 1.0 m 에서는 실패, 0.7 m 에서 성공)
    widths = [max_half_width] if max_half_width is not None else [1.0, 0.8, 0.7, 0.6, 0.5]
    keep = ('최적화용 트랙', '벽까지', '오류', '완료')
    for i, mh in enumerate(widths):
        log(f'  경로 계산 폭: 중심선 양쪽 최대 {mh:.1f} m' + (f' ({i + 1}/{len(widths)})' if len(widths) > 1 else ''))
        r = run(['docker', 'exec', '-e', f'LIMO_RACELINE_DIR={RACELINE_DIR}',
                 '-e', f'LIMO_MAX_HALF_WIDTH={mh}', '-w', work, CONTAINER,
                 'python3', 'global_path_maker.py', map_name], capture_output=True, text=True)
        ok = r.returncode == 0 and os.path.isfile(out_csv)
        for line in (r.stdout + r.stderr).splitlines():
            if any(k in line for k in keep) or (not ok and i == len(widths) - 1 and 'Error' in line):
                print('  ' + line)
        if ok:
            break
        if i < len(widths) - 1:
            log(f'  폭 {mh:.1f} m 로는 실패 -> 더 좁게 다시 시도')
    if not os.path.isfile(out_csv):
        raise RuntimeError('global path 생성 실패: 지도가 한 바퀴 닫혀 있는지(칸막이 둘레를 끝까지 돌았는지) 확인하세요')

    # 3) LIMO 로 보내기
    log(f'[3/4] global_path.csv 를 LIMO 로 보냄: {host}:{ROBOT_DIR}/global_path.csv')
    run(['scp', '-q', '-o', 'BatchMode=yes', out_csv, f'{host}:{ROBOT_DIR}/global_path.csv'], check=True)


def main():
    ap = argparse.ArgumentParser(description='LIMO Pro localization + global path (노트북에서 실행)')
    ap.add_argument('map_name', help='LIMO 의 ~/LIMO 에 저장한 지도 이름 (예: q2_map)')
    ap.add_argument('--host', default='wego@172.20.10.9', help='LIMO SSH 주소 (기본 wego@172.20.10.9)')
    ap.add_argument('--skip-path', action='store_true', help='경로 생성은 건너뛰고 LIMO 에 있는 global_path.csv 사용')
    ap.add_argument('--max-half-width', type=float, default=None,
                    help='경로 계산에 쓰는 중심선 양쪽 최대 폭 m (안 주면 1.0 -> 0.8 -> 0.7 -> 0.6 -> 0.5 순서로 자동 시도)')
    args = ap.parse_args()
    map_name = args.map_name[:-5] if args.map_name.endswith('.yaml') else args.map_name

    try:
        r = ssh(args.host, f'test -f {ROBOT_DIR}/{map_name}.yaml && test -f {ROBOT_DIR}/localglobal_limopro.py',
                check=False, capture=True)
        if r.returncode == 255:
            raise RuntimeError(f'LIMO({args.host})에 접속할 수 없습니다. 같은 핫스팟인지, IP가 맞는지 확인하세요.')
        if r.returncode != 0:
            raise RuntimeError(f'LIMO 에 {ROBOT_DIR}/{map_name}.yaml 또는 localglobal_limopro.py 가 없습니다.')

        if args.skip_path:
            log('[1~3/4] 경로 생성 건너뜀 (LIMO 의 global_path.csv 사용)')
        else:
            make_path(args.host, map_name, args.max_half_width)
    except (RuntimeError, subprocess.CalledProcessError) as e:
        log(f'중단: {e}')
        sys.exit(1)

    # 4) LIMO 에서 localization + 경로 발행 (이 터미널에 로그, Ctrl+C 로 종료)
    log('[4/4] LIMO 에서 localization + global path 발행 시작 (Ctrl+C 로 LIMO 쪽까지 모두 종료)')
    cmd = f'{ROS2_SETUP}; cd {ROBOT_DIR} && python3 localglobal_limopro.py {map_name}'
    try:
        ssh(args.host, cmd, tty=True, check=False)
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
