#!/usr/bin/env python3
import argparse
import os
import subprocess
import sys

# [노트북에서 실행] agilex LIMO 의 RViz 를 노트북 화면에 바로 띄우기
#   python3 rviz_agilex.py                 # 주행/localization 용 화면 (지도, 라이다, global path, 회피 경로, AMCL)
#   python3 rviz_agilex.py mapping         # 매핑 용 화면 (AgileX gmapping.rviz)
#   python3 rviz_agilex.py --host agilex@172.20.10.9     # IP 를 직접 줄 때 (안 주면 자동으로 찾음)
#
# 아래 명령과 같음:
#   ssh -X agilex@172.20.10.7
#   source /opt/ros/melodic/setup.bash; source ~/limo_ws/devel/setup.bash
#   rviz -d ~/LIMO/limo_agilex.rviz
# 화면 설정 파일(limo_agilex.rviz)이 LIMO 에 없거나 다르면 이 폴더의 것을 먼저 복사해 둠
# RViz 창을 닫거나 이 터미널에서 Ctrl+C 하면 종료

WS_DIR = os.path.dirname(os.path.abspath(__file__))
CONFIG = 'limo_agilex.rviz'
SETUP = 'source /opt/ros/melodic/setup.bash; source ~/limo_ws/devel/setup.bash'


def main():
    ap = argparse.ArgumentParser(description='agilex LIMO RViz 바로 켜기 (노트북에서)')
    ap.add_argument('mode', nargs='?', default='drive', choices=['drive', 'mapping'],
                    help='drive: 주행/localization 화면 (기본), mapping: 매핑 화면')
    ap.add_argument('--host', default=None, help='LIMO SSH 주소 (안 주면 같은 핫스팟에서 자동으로 찾음)')
    args = ap.parse_args()

    if args.host is None:
        # IP 가 매번 바뀌므로 limo_ssh.sh 로 찾음
        r = subprocess.run(['bash', os.path.join(WS_DIR, 'limo_ssh.sh'), '--ip'], stdout=subprocess.PIPE, text=True)
        ip = r.stdout.strip()
        if r.returncode != 0 or not ip:
            sys.exit(1)
        args.host = f'agilex@{ip}'

    base = ['ssh', '-o', 'BatchMode=yes', '-o', 'ConnectTimeout=8']

    if args.mode == 'mapping':
        rviz = 'rviz -d $(rospack find limo_bringup)/rviz/gmapping.rviz'
    else:
        local = os.path.join(WS_DIR, CONFIG)
        if os.path.isfile(local):
            r = subprocess.run(['scp', '-q', '-o', 'BatchMode=yes', '-o', 'ConnectTimeout=8',
                                local, f'{args.host}:~/LIMO/{CONFIG}'])
            if r.returncode != 0:
                print(f'[rviz_agilex] LIMO({args.host})에 접속할 수 없습니다. 같은 핫스팟인지, IP가 맞는지 확인하세요.')
                sys.exit(1)
        rviz = f'rviz -d ~/LIMO/{CONFIG}'

    print(f'[rviz_agilex] {args.host} 의 RViz 를 노트북 화면에 띄웁니다 ({args.mode}). 창이 뜨기까지 몇 초 걸립니다.')
    cmd = base + ['-X', args.host, f'{SETUP}; {rviz}']
    try:
        sys.exit(subprocess.run(cmd).returncode)
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
