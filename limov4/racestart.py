#!/usr/bin/env python3
"""Start the original LIMO Pro controller after confirming the pose in RViz."""

import argparse
import math
import os
import sys
from pathlib import Path

import install_driver_patch
from limostartup import SCRIPT_DIR, ros_command
from race_dynamics import MAX_SPEED, MIN_FORWARD_SPEED


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--direction', type=int, choices=(1, -1), default=1,
                        help='1: counterclockwise, -1: clockwise')
    parser.add_argument('--speed', type=float, default=MAX_SPEED, help='Command ceiling in m/s (default 1.00)')
    args = parser.parse_args()
    if not math.isfinite(args.speed) or not MIN_FORWARD_SPEED <= args.speed <= MAX_SPEED:
        parser.error(f'속도는 {MIN_FORWARD_SPEED:.2f}~{MAX_SPEED:.2f} m/s 범위로 지정하세요.')
    driver = Path(install_driver_patch.DRIVER)
    if not driver.is_file() or install_driver_patch.STOP_GUARD not in driver.read_text():
        parser.exit(1, '차체 드라이버의 정지 처리가 필요합니다. limostartup.py로 차체를 먼저 실행하세요.\n')
    os.environ['LIMO4_RACE'] = '1'
    command = ros_command(sys.executable, SCRIPT_DIR / 'pure_pursuit_limopro.py',
                          '--ros-args', '-p', f'direction:={args.direction}', '-p', f'v_max:={args.speed}')
    os.execvp(command[0], command)


if __name__ == '__main__':
    main()
