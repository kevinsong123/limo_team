#!/usr/bin/env python3
"""Start the original LIMO Pro controller after confirming the pose in RViz."""

import argparse
import os
import sys

from limostartup import SCRIPT_DIR, ros_command


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--direction', type=int, choices=(1, -1), default=1,
                        help='1: counterclockwise, -1: clockwise on the original track')
    args = parser.parse_args()
    command = ros_command(sys.executable, SCRIPT_DIR / 'pure_pursuit_limopro.py',
                          '--ros-args', '-p', f'direction:={args.direction}', '-p', 'v_max:=0.20')
    os.execvp(command[0], command)


if __name__ == '__main__':
    main()
