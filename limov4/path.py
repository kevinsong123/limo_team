#!/usr/bin/env python3
"""Start AMCL, relocalization, and global-path publishing for the selected map."""

import argparse
import os
from pathlib import Path
import sys

import yaml

from limostartup import SCRIPT_DIR, ros_command
from race_map import prepare


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('map_yaml', nargs='?', type=Path,
                        default=SCRIPT_DIR.parent / 'maps' / 'limo_track.yaml')
    parser.add_argument('--route', type=Path, help='CSV for this map')
    parser.add_argument('--check-only', action='store_true', help='Prepare and check the route without ROS')
    args = parser.parse_args()
    map_yaml = args.map_yaml.expanduser().resolve()
    route = args.route.expanduser().resolve() if args.route is not None else None
    try:
        checked_map, checked_route = prepare(map_yaml, route)
    except (OSError, ValueError, KeyError, TypeError, yaml.YAMLError) as exc:
        parser.exit(1, f'지도·경로 준비 실패: {exc}\n')
    print(f'검증된 글로벌 경로: {checked_route}', flush=True)
    if args.check_only:
        return
    os.environ['LIMO4_RACE'] = '1'
    os.environ['LIMO4_ROUTE_CSV'] = str(checked_route)
    command = ros_command(sys.executable, SCRIPT_DIR / 'localglobal_limopro.py', checked_map)
    os.execvp(command[0], command)


if __name__ == '__main__':
    main()
