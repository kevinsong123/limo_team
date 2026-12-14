#!/usr/bin/env python3
"""Prepare the original LIMO Pro driver and raceline tools, then launch the robot."""

import argparse
import fcntl
import os
from pathlib import Path
import subprocess
import sys

import install_driver_patch
import robot_path


SCRIPT_DIR = Path(__file__).resolve().parent
HUMBLE_SETUP = Path('/opt/ros/humble/setup.bash')
WEGO_WS = Path(install_driver_patch.WS)
WEGO_SETUP = WEGO_WS / 'install' / 'setup.bash'


def ros_command(*command):
    for setup_file in (HUMBLE_SETUP, WEGO_SETUP):
        if not setup_file.is_file():
            raise SystemExit(f'ROS 환경 파일을 찾을 수 없습니다: {setup_file}')
    return [
        'bash', '-c',
        'source "$1" && source "$2" && shift 2 && '
        'export ROS_LOCALHOST_ONLY="${ROS_LOCALHOST_ONLY:-1}" && exec "$@"',
        'limov3', str(HUMBLE_SETUP), str(WEGO_SETUP), *map(str, command),
    ]


def driver_running():
    processes = subprocess.check_output(['ps', '-eo', 'args='], text=True)
    for line in processes.splitlines():
        args = line.split()
        if not args:
            continue
        executable = Path(args[0]).name
        if executable in ('limo_base', 'limo_base_node', 'limo_ackerman_node', 'limo_ackermann_node'):
            return True
        if 'wego' in args and 'teleop_launch.py' in args:
            return True
    return False


def prepare_driver():
    header = Path(install_driver_patch.HEADER)
    if not header.is_file():
        raise SystemExit(f'LIMO Pro 드라이버 소스를 찾을 수 없습니다: {header}')
    original_header = header.read_bytes()
    try:
        subprocess.run([sys.executable, str(SCRIPT_DIR / 'install_driver_patch.py')],
                       cwd=SCRIPT_DIR, check=True)
    except (OSError, subprocess.CalledProcessError, KeyboardInterrupt):
        if header.read_bytes() != original_header:
            header.write_bytes(original_header)
            print('드라이버 패치가 끝나지 않아 이번 소스 변경을 되돌렸습니다.', file=sys.stderr)
        raise


def main():
    argparse.ArgumentParser(description=__doc__).parse_args()
    launch = ros_command('ros2', 'launch', 'wego', 'teleop_launch.py')
    optimizer = robot_path.raceline_dir()
    if optimizer is None:
        raise SystemExit('Raceline-Optimization 폴더를 찾을 수 없습니다.')

    lock = os.open(WEGO_WS, os.O_RDONLY | os.O_DIRECTORY)
    try:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            raise SystemExit('이미 다른 limostartup 창이 실행 중입니다.') from None

        if driver_running():
            raise SystemExit('차체 드라이버가 실행 중입니다. 기존 실행 창에서 종료한 뒤 시작하세요.')

        print('[1/3] LIMO Pro 조향 드라이버 준비', flush=True)
        prepare_driver()

        print('[2/3] 글로벌 경로 생성 도구 준비', flush=True)
        for directory in ('maps', 'inputs/tracks', 'outputs'):
            (Path(optimizer) / directory).mkdir(parents=True, exist_ok=True)
        subprocess.run([sys.executable, str(SCRIPT_DIR / 'install_raceline.py')],
                       cwd=SCRIPT_DIR, check=True)

        print('[3/3] 차체·LiDAR 실행', flush=True)
        return subprocess.call(launch)
    except subprocess.CalledProcessError as exc:
        raise SystemExit(f'준비 단계가 중단됐습니다 (종료 코드 {exc.returncode}). 위 로그를 확인하세요.') from None
    except KeyboardInterrupt:
        return 130
    finally:
        os.close(lock)


if __name__ == '__main__':
    sys.exit(main())
