#!/usr/bin/env python3
import os
import re
import shutil
import subprocess
import sys

# [LIMO Pro] 로봇 드라이버(limo_base) 조향 제한 28도 -> 42도 (처음 한 번, 로봇 켜기 전에)
#   python3 install_driver_patch.py          # 42도로 바꾸고 limo_base 다시 빌드
#   python3 install_driver_patch.py --undo   # 원래 28도로 되돌리고 다시 빌드
#   python3 install_driver_patch.py --check  # 지금 값만 확인
#
# 왜: 조종기 모드는 안쪽 바퀴가 약 42도까지 꺾이는데(/odom 곡률 3.27),
#     코드 명령(/cmd_vel)은 드라이버가 28도(곡률 2.16)에서 잘라 회피할 때 덜 돌았음 (12/13 실측)
# 드라이버가 이미 켜져 있으면 빌드 후 로봇을 다시 켜야(ros2 launch wego teleop_launch.py) 적용됨
# agilex LIMO / 노트북에서는 해당 없음 (파일이 없으면 아무것도 안 함)

WS = os.path.expanduser('~/wego_ws')
HEADER = os.path.join(WS, 'src/limo_ros2/limo_base/include/limo_base/limo_driver.h')
BACKUP = os.path.expanduser('~/limo_driver.h.orig')
ORIGINAL = 0.48869     # 28도
PATCHED = 0.738        # 42도 (조종기 모드 실측과 같음)
PATTERN = re.compile(r'(static\s+constexpr\s+double\s+max_inner_angle_\s*=\s*)([0-9.]+)(\s*;)')


def current_value(text):
    m = PATTERN.search(text)
    return float(m.group(2)) if m else None


def build():
    print('[driver_patch] limo_base 다시 빌드 중 (1~2분)...', flush=True)
    cmd = ('source /opt/ros/humble/setup.bash && cd ' + WS +
           ' && colcon build --packages-select limo_base')
    if subprocess.call(['bash', '-c', cmd]) != 0:
        print('[driver_patch] 빌드 실패. 위 메시지를 확인하세요.')
        sys.exit(1)
    print('[driver_patch] 빌드 완료. 로봇이 켜져 있으면 끄고 다시 켜야 적용됩니다: ros2 launch wego teleop_launch.py')


def main():
    if not os.path.isfile(HEADER):
        print(f'[driver_patch] {HEADER} 없음 -> LIMO Pro(wego) 가 아니므로 할 일 없음')
        return
    text = open(HEADER).read()
    value = current_value(text)
    if value is None:
        print('[driver_patch] max_inner_angle_ 줄을 못 찾음 (드라이버 버전이 다름). 손으로 확인하세요: ' + HEADER)
        sys.exit(1)
    deg = value * 180.0 / 3.14159265
    args = sys.argv[1:]

    if '--check' in args:
        print(f'[driver_patch] 지금 조향 제한: {value} rad ({deg:.0f}도)'
              + (' -> 패치됨' if abs(value - PATCHED) < 1e-3 else ' -> 원래 값(28도), 패치 필요'))
        return

    target = ORIGINAL if '--undo' in args else PATCHED
    if abs(value - target) < 1e-3:
        print(f'[driver_patch] 이미 {target} rad ({target * 180 / 3.14159265:.0f}도) 입니다. 할 일 없음')
        return

    if target == PATCHED and not os.path.exists(BACKUP):
        shutil.copy2(HEADER, BACKUP)
        print(f'[driver_patch] 원본 백업: {BACKUP}')

    text = PATTERN.sub(lambda m: f'{m.group(1)}{target}{m.group(3)}', text, count=1)
    open(HEADER, 'w').write(text)
    print(f'[driver_patch] max_inner_angle_ {value} -> {target} ({target * 180 / 3.14159265:.0f}도)')
    build()


if __name__ == '__main__':
    main()
