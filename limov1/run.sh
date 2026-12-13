#!/usr/bin/env bash
set -e

script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
if [[ $# == 0 ]]; then
    exec python3 "$script_dir/run_pro.py" --help
fi
for arg in "$@"; do
    case "$arg" in
        --check-map|--prepare-map|-h|--help) exec python3 "$script_dir/run_pro.py" "$@" ;;
    esac
done

driver_setup="${LIMO_DRIVER_SETUP:-$HOME/wego_ws/install/setup.bash}"
if [[ ! -f /opt/ros/humble/setup.bash || ! -f $driver_setup ]]; then
    printf 'ROS 2 Humble 또는 LIMO Pro 드라이버 환경이 없습니다. 확인한 경로: %s\n' "$driver_setup" >&2
    exit 1
fi
if [[ -z ${DISPLAY:-} && -z ${WAYLAND_DISPLAY:-} ]]; then
    printf '%s\n' 'RViz가 필요합니다. LIMO Pro 본체의 바탕화면에서 터미널을 열어 실행하세요.' >&2
    exit 1
fi
source /opt/ros/humble/setup.bash
source "$driver_setup"
export LIMO_DRIVER_SETUP="$driver_setup"
export ROS_LOCALHOST_ONLY="${ROS_LOCALHOST_ONLY:-1}"
exec python3 "$script_dir/run_pro.py" "$@"
