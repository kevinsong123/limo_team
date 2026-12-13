#!/usr/bin/env bash
set -e

if [[ $# -eq 0 ]]; then
    echo "Usage: bash $0 /path/to/track.yaml [--limo-twist] [--pro-bringup] [--preview] [--rviz] [--max-speed SPEED]" >&2
    exit 2
fi
if [[ ! -r "$1" && "$1" != "--help" && "$1" != "-h" ]]; then
    echo "Cannot read map YAML: $1" >&2
    exit 2
fi

race_repo=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
driver_setup=${LIMO_DRIVER_SETUP:-/home/agilex/Documents/limo_basic_ws/install/setup.bash}
if [[ ! -r "$driver_setup" ]]; then
    echo "Missing LIMO driver setup: $driver_setup. Set LIMO_DRIVER_SETUP to its actual path." >&2
    exit 2
fi
export LIMO_DRIVER_SETUP="$driver_setup"

source /opt/ros/humble/setup.bash
source "$driver_setup"
if [[ ${ROS_DISTRO:-} != humble ]]; then
    echo "This race package requires ROS 2 Humble. Check the selected driver workspace." >&2
    exit 2
fi
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-30}
default_rmw=rmw_cyclonedds_cpp
for arg in "${@:2}"; do
    if [[ $arg == --pro-bringup ]] && ! ros2 pkg prefix "$default_rmw" >/dev/null 2>&1; then
        default_rmw=rmw_fastrtps_cpp
        break
    fi
done
export RMW_IMPLEMENTATION=${RMW_IMPLEMENTATION:-$default_rmw}
export ROS_LOCALHOST_ONLY=${ROS_LOCALHOST_ONLY:-0}

# Keep colcon isolated from any sources in the vendor workspace or caller's CWD.
(
    cd "$race_repo"
    colcon build --base-paths "$race_repo" --packages-select limo_racing --symlink-install
)
source "$race_repo/install/local_setup.bash"
exec ros2 run limo_racing real_race "$@"
