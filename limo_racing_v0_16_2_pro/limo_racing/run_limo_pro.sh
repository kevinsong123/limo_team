#!/usr/bin/env bash
set -e

if [[ $# -eq 0 || "$1" == --help || "$1" == -h ]]; then
    echo "Usage: bash $0 /path/to/track.yaml [--preview] [--pro-launch PACKAGE FILE]"
    exit 0
fi
if [[ ! -r /opt/ros/humble/setup.bash ]]; then
    echo 'LIMO Pro: ROS 2 Humble 환경에서 실행하세요.' >&2
    exit 2
fi

if [[ -z ${LIMO_DRIVER_SETUP:-} ]]; then
    for workspace in "$HOME/limo_ros2_ws" "$HOME/agilex_ws" "$HOME/wego_ws" /home/agilex/limo_ros2_ws; do
        if [[ -r "$workspace/install/setup.bash" ]]; then
            LIMO_DRIVER_SETUP="$workspace/install/setup.bash"
            break
        fi
    done
fi
if [[ ! -r ${LIMO_DRIVER_SETUP:-} ]]; then
    echo 'LIMO Pro 드라이버의 install/setup.bash 경로를 LIMO_DRIVER_SETUP으로 지정하세요.' >&2
    exit 2
fi
export LIMO_DRIVER_SETUP

repo=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
map=$1
shift
exec bash "$repo/run_real_race.sh" "$map" --pro-bringup --rviz "$@"
