"""Small entry point for `ros2 run limo_racing localization`.

It starts the Nav2 map server + AMCL + lifecycle manager from the same
package's localization.launch.py. It does not duplicate their algorithms.
"""
import argparse
import os

DEFAULT_MAP = '/home/lcb/LIMO_GAZEBO/ws_limo_humble/maps/completemap.yaml'


def launch_cmd(map_file=DEFAULT_MAP, rviz=True, static_world=True, real=False):
    cmd = [
        'ros2', 'launch', 'limo_racing', 'localization.launch.py',
        f'map:={map_file}',
        f'rviz:={str(bool(rviz)).lower()}',
        f'static_world:={str(bool(static_world and not real)).lower()}',
    ]
    if real:
        cmd.append('use_sim_time:=false')
    return cmd


def main():
    parser = argparse.ArgumentParser(description='Launch LIMO map_server + AMCL localization')
    parser.add_argument('--map', help='ROS map YAML path')
    parser.add_argument('--rviz', dest='rviz', action='store_true', default=True, help='Open RViz with the map display (default)')
    parser.add_argument('--no-rviz', dest='rviz', action='store_false', help='Do not open a second RViz window')
    parser.add_argument('--real', action='store_true', help='Use the real robot clock and TF tree')
    parser.add_argument('--no-static-world', action='store_true',
                        help='Do not publish static map->world TF')
    opts = parser.parse_args()
    if opts.real and not opts.map:
        parser.error('--real requires --map with your saved course YAML')
    cmd = launch_cmd(opts.map or DEFAULT_MAP, opts.rviz, not opts.no_static_world, opts.real)
    os.execvp(cmd[0], cmd)


if __name__ == '__main__':
    main()
