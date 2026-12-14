if __name__ == '__main__':  # LIMO 위에서 실행하면 그 로봇용 파일(_agilex / _limopro)로 자동 전환
    import robot_select
    robot_select.redirect(__file__)

import os
import subprocess
import sys

# 매핑한 지도를 ws_limo_humble 에 저장 (mapping.py 가 켜져 있는 상태에서 다른 터미널에서 실행)
#   python3 map_save.py                 # limo_ackermann_map.yaml / .pgm 으로 저장
#   python3 map_save.py 맵이름          # 맵이름.yaml / .pgm 으로 저장
#
# 아래 명령과 같음:
#   ros2 run nav2_map_server map_saver_cli -f <ws_limo_humble>/맵이름
# 같은 이름의 지도가 있으면 덮어씀

WS_DIR = os.path.dirname(os.path.abspath(__file__))
DEFAULT_MAP = 'limo_ackermann_map'


def main():
    name = sys.argv[1] if len(sys.argv) > 1 else DEFAULT_MAP
    if name.endswith('.yaml'):
        name = name[:-len('.yaml')]

    target = os.path.join(WS_DIR, name)

    if os.path.isfile(target + '.yaml'):
        print(f'[map_save] 같은 이름의 지도가 있어서 덮어씁니다: {target}.yaml')

    print(f'[map_save] 지도 저장: {target}.yaml / .pgm')
    result = subprocess.run(
        ['ros2', 'run', 'nav2_map_server', 'map_saver_cli', '-f', target], cwd=WS_DIR
    )

    if result.returncode == 0 and os.path.isfile(target + '.yaml'):
        print(f'[map_save] 저장 완료: {target}.yaml')
        print(f'[map_save] 다음 단계: python3 localglobal.py {name}')
    else:
        print('[map_save] 저장 실패: 매핑(python3 mapping.py 등)이 켜져 있는지 확인하세요.')
        sys.exit(1)


if __name__ == '__main__':
    main()
