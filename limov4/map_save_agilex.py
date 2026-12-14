#!/usr/bin/env python3
import os
import subprocess
import sys

# [agilex LIMO (ROS1 Melodic) 전용] 매핑한 지도를 이 폴더에 저장 (매핑이 켜진 상태에서 다른 터미널에서)
#   python3 map_save_agilex.py              # limo_ackermann_map.yaml / .pgm
#   python3 map_save_agilex.py 맵이름
# 아래 명령과 같음:
#   rosrun map_server map_saver -f <이 폴더>/맵이름
# 같은 이름의 지도가 있으면 덮어씀

WS_DIR = os.path.dirname(os.path.abspath(__file__))
DEFAULT_MAP = 'limo_ackermann_map'


def main():
    name = sys.argv[1] if len(sys.argv) > 1 else DEFAULT_MAP
    if name.endswith('.yaml'):
        name = name[:-len('.yaml')]
    target = os.path.join(WS_DIR, name)

    if os.path.isfile(target + '.yaml'):
        print('[map_save_agilex] 같은 이름의 지도가 있어서 덮어씁니다: {}.yaml'.format(target))

    print('[map_save_agilex] 지도 저장: {}.yaml / .pgm'.format(target))
    result = subprocess.call(['rosrun', 'map_server', 'map_saver', '-f', target], cwd=WS_DIR)

    if result == 0 and os.path.isfile(target + '.yaml'):
        print('[map_save_agilex] 저장 완료: {}.yaml'.format(target))
        print('[map_save_agilex] 다음 단계: python3 localglobal_agilex.py {}'.format(name))
    else:
        print('[map_save_agilex] 저장 실패: 매핑(python3 mapping_agilex.py 등)이 켜져 있는지 확인하세요.')
        sys.exit(1)


if __name__ == '__main__':
    main()
