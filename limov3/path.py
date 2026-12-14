#!/usr/bin/env python3
"""Start AMCL, relocalization, and global-path publishing for the selected map."""

import argparse
import os
from pathlib import Path
import sys

from limostartup import SCRIPT_DIR, ros_command


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('map_yaml', nargs='?', type=Path,
                        default=SCRIPT_DIR.parent / 'maps' / 'limo_track.yaml')
    args = parser.parse_args()
    map_yaml = args.map_yaml.expanduser().resolve()
    command = ros_command(sys.executable, SCRIPT_DIR / 'localglobal_limopro.py', map_yaml)
    os.execvp(command[0], command)


if __name__ == '__main__':
    main()
