#!/usr/bin/env bash
set -eo pipefail

repo=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
map_file="$repo/../maps/limo_track.yaml"
if [[ $# -gt 0 && $1 != -* ]]; then
    map_file=$1
    shift
fi
platform=limo1
localize_only=false
driver_launch=()
options=()
while [[ $# -gt 0 ]]; do
    case "$1" in
        --limo1) platform=limo1; shift ;;
        --limo-pro) platform=limo-pro; shift ;;
        --localize-only) localize_only=true; shift ;;
        --pro-launch)
            if [[ $# -lt 3 || $2 == -* || $3 == -* ]]; then
                echo 'Usage: --pro-launch PACKAGE FILE' >&2
                exit 2
            fi
            driver_launch=(--pro-launch "$2" "$3")
            shift 3
            ;;
        -h|--help)
            echo 'Usage: bash run.sh [MAP.yaml] [--limo1 | --limo-pro] [--localize-only] [--rviz] [--pro-launch PACKAGE FILE]'
            exit 0
            ;;
        *) options+=("$1"); shift ;;
    esac
done

ros_setup=/opt/ros/humble/setup.bash
if [[ ! -r $ros_setup ]]; then
    echo "ROS 2 Humble setup not found: $ros_setup" >&2
    exit 2
fi

if [[ $platform == limo1 ]]; then
    LIMO_DRIVER_SETUP=${LIMO_DRIVER_SETUP:-/home/agilex/Documents/limo_basic_ws/install/setup.bash}
    if [[ ${#driver_launch[@]} -eq 0 ]]; then
        driver_launch=(--pro-launch wego teleop_launch.py)
    fi
elif [[ -z ${LIMO_DRIVER_SETUP:-} ]]; then
    for workspace in "$HOME/limo_ros2_ws" "$HOME/agilex_ws" "$HOME/wego_ws" "$HOME/limo_ws" \
                     "$HOME/ros2_ws" "$HOME/Documents/limo_basic_ws"; do
        install_dir="$workspace/install"
        [[ -r "$install_dir/setup.bash" ]] || continue
        for package in limo_base limo_bringup wego; do
            marker="share/ament_index/resource_index/packages/$package"
            if [[ -f "$install_dir/$marker" || -f "$install_dir/$package/$marker" ]]; then
                LIMO_DRIVER_SETUP="$install_dir/setup.bash"
                break 2
            fi
        done
    done
fi
if [[ ! -r $LIMO_DRIVER_SETUP ]]; then
    echo "Cannot find the $platform driver setup. Set LIMO_DRIVER_SETUP=/path/to/install/setup.bash." >&2
    exit 2
fi
export LIMO_DRIVER_SETUP
source "$ros_setup"
source "$LIMO_DRIVER_SETUP"
if [[ ${ROS_DISTRO:-} != humble ]]; then
    echo 'limov1 requires ROS 2 Humble.' >&2
    exit 2
fi
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-30}
export ROS_LOCALHOST_ONLY=${ROS_LOCALHOST_ONLY:-0}
if [[ -z ${RMW_IMPLEMENTATION:-} ]] && ros2 pkg prefix rmw_cyclonedds_cpp >/dev/null 2>&1; then
    export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
fi
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 OPENCV_FOR_THREADS_NUM=1

(
    flock 9
    cd "$repo"
    fingerprint=$({
        printf '%s\n' "$LIMO_DRIVER_SETUP"
        find package.xml setup.py setup.cfg README.md resource launch rviz limo_racing \
            -type f ! -path '*/__pycache__/*' -print0 | sort -z | xargs -0 sha256sum
    } | sha256sum)
    stamp=install/.limov1-build.sha256
    if [[ ! -r install/local_setup.bash || ! -r $stamp || $(<"$stamp") != "$fingerprint" ]]; then
        colcon build --base-paths "$repo" --packages-select limo_racing --symlink-install
        printf '%s\n' "$fingerprint" > "$stamp"
    fi
) 9>"$repo/.limov1-build.lock"
source "$repo/install/local_setup.bash"
if [[ $localize_only == true ]]; then
    exec ros2 run limo_racing auto_localization "$map_file" --no-rviz "${driver_launch[@]}" "${options[@]}"
fi
exec ros2 run limo_racing real_race "$map_file" --auto-localize --pro-bringup "${driver_launch[@]}" "${options[@]}"
