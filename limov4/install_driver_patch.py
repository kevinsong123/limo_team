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
DRIVER = os.path.join(WS, 'src/limo_ros2/limo_base/src/limo_driver.cpp')
STOP_CASE = re.compile(
    r'case\s+MODE_ACKERMANN\s*:\s*\{\s*(?=double\s+r\s*=\s*msg->linear\.x\s*/\s*msg->angular\.z)'
)
STOP_GUARD = (
    'if (msg->linear.x == 0.0) {  // LIMO Pro manual race stop\n'
    '                setMotionCommand(0.0, 0.0, 0.0, 0.0);\n'
    '                break;\n'
    '            }\n'
    '            '
)
ORIGINAL = 0.48869     # 28도
PATCHED = 0.738        # 42도 (조종기 모드 실측과 같음)
PATTERN = re.compile(r'(static\s+constexpr\s+double\s+max_inner_angle_\s*=\s*)([0-9.]+)(\s*;)')


def current_value(text):
    m = PATTERN.search(text)
    return float(m.group(2)) if m else None


def build():
    print('[driver_patch] limo_base 다시 빌드 중 (1~2분)...', flush=True)
    cmd = 'source /opt/ros/humble/setup.bash && colcon build --packages-select limo_base'
    if subprocess.call(['bash', '-c', cmd], cwd=WS) != 0:
        return False
    print('[driver_patch] 빌드 완료. 로봇이 켜져 있으면 끄고 다시 켜야 적용됩니다: ros2 launch wego teleop_launch.py')
    return True


def main():
    args = sys.argv[1:]
    if not os.path.isfile(HEADER):
        print(f'[driver_patch] {HEADER} 없음 -> LIMO Pro(wego) 가 아니므로 할 일 없음')
        if '--fix-stop' in args:
            sys.exit(1)
        return
    text = open(HEADER).read()
    value = current_value(text)
    if value is None:
        print('[driver_patch] max_inner_angle_ 줄을 못 찾음 (드라이버 버전이 다름). 손으로 확인하세요: ' + HEADER)
        sys.exit(1)
    deg = value * 180.0 / 3.14159265
    driver_text = open(DRIVER).read() if os.path.isfile(DRIVER) else None

    if '--check' in args:
        print(f'[driver_patch] 지금 조향 제한: {value} rad ({deg:.0f}도)'
              + (' -> 패치됨' if abs(value - PATCHED) < 1e-3 else ' -> 원래 값(28도), 패치 필요'))
        if driver_text is not None and STOP_CASE.search(driver_text):
            print('[driver_patch] 알려진 속도 0 처리 문제가 있습니다. --fix-stop으로 수정할 수 있습니다.')
        return

    undo = '--undo' in args
    target = ORIGINAL if undo else PATCHED
    changes = {}
    if abs(value - target) >= 1e-3:
        if not undo and not os.path.exists(BACKUP):
            shutil.copy2(HEADER, BACKUP)
            print(f'[driver_patch] 원본 백업: {BACKUP}')
        changes[HEADER] = (text, PATTERN.sub(lambda m: f'{m.group(1)}{target}{m.group(3)}', text, count=1))
    if undo and driver_text is not None and STOP_GUARD in driver_text:
        changes[DRIVER] = (driver_text, driver_text.replace(STOP_GUARD, '', 1))
    elif '--fix-stop' in args:
        if driver_text is None:
            sys.exit(f'[driver_patch] 차체 드라이버 파일이 없습니다: {DRIVER}')
        if STOP_CASE.search(driver_text):
            if 'setMotionCommand(msg->linear.x, 0, 0, steering_angle);' not in driver_text:
                sys.exit('[driver_patch] 알려진 LIMO 드라이버와 모터 명령 형식이 다릅니다. 수정 없이 중단합니다.')
            fixed = STOP_CASE.sub(lambda match: match.group() + STOP_GUARD, driver_text, count=1)
            changes[DRIVER] = (driver_text, fixed)
        elif STOP_GUARD not in driver_text:
            sys.exit('[driver_patch] 설치된 드라이버에서 정지 처리를 확인할 수 없습니다. 드라이버 소스를 확인하세요.')
    if not changes:
        print('[driver_patch] 변경할 부분이 없습니다.')
        return
    for path, (_, updated) in changes.items():
        with open(path, 'w') as destination:
            destination.write(updated)
        print(f'[driver_patch] 수정: {path}')
    if not build():
        for path, (original, _) in changes.items():
            with open(path, 'w') as destination:
                destination.write(original)
        sys.exit('[driver_patch] 빌드 실패. 이번 소스 변경을 되돌렸습니다. 빌드 로그를 확인하세요.')


if __name__ == '__main__':
    main()
