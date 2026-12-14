#!/bin/bash
# LIMO Pro 1:1 race - one terminal on the LIMO screen does everything.
#
#   bash exam.sh <map.yaml> [v_max] [param:=value ...]
#   e.g. bash exam.sh map.yaml 0.5 steer_gain:=1.5 ld_tight:=0.3
#
#   1) copies the given map -> maps/exam_map.yaml and builds the raceline
#   2) starts chassis + LiDAR, localization (AMCL) and RViz in the background (logs in logs/)
#   3) runs racer in this terminal:  RViz 2D Pose Estimate -> READY -> ENTER = GO, s + ENTER = STOP
#   Ctrl+C stops everything.
#
# Works on both robots (auto-detected):
#   LIMO Pro docker (agilex): /home/agilex/Documents/{erin_ws,limo_humble_ws}, limo_bringup limo_start.launch.py
#   WeGo LIMO (wego, no docker): ~/Documents/erin_ws, ~/wego_ws, wego teleop_launch.py
# Override without editing:  LIMO_WS=... DRIVER_WS=... BRINGUP="pkg file.launch.py" bash exam.sh map.yaml
# (no "set -u": ROS setup.bash uses unset variables)
MAP_YAML=$(readlink -f "${1:?usage: bash exam.sh <map.yaml> [v_max] [param:=value ...]}")
VMAX=${2:-1.0}
EXTRA=()
for a in "${@:3}"; do EXTRA+=(-p "$a"); done

export LIMO_REAL=1
if [ -z "${LIMO_WS:-}" ]; then
  if [ -d /home/agilex/Documents/erin_ws ]; then LIMO_WS=/home/agilex/Documents/erin_ws; else LIMO_WS=$HOME/Documents/erin_ws; fi
fi
export LIMO_WS
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-30}
# exam: Wi-Fi is turned off -> talk only inside the robot (turning Wi-Fi off mid-run breaks DDS links)
export ROS_LOCALHOST_ONLY=${ROS_LOCALHOST_ONLY:-1}
# CycloneDDS only if this robot has it (WeGo LIMO Pro: not installed -> ROS default)
if [ -z "${RMW_IMPLEMENTATION:-}" ] && ls /opt/ros/humble/lib/librmw_cyclonedds_cpp.so >/dev/null 2>&1; then
  export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
fi
export DISPLAY=${DISPLAY:-:0}
if [ -z "${DRIVER_WS:-}" ]; then
  for d in /home/agilex/Documents/limo_humble_ws $HOME/wego_ws /home/wego/wego_ws; do
    [ -f "$d/install/setup.bash" ] && { DRIVER_WS=$d; break; }
  done
fi

source /opt/ros/humble/setup.bash
if [ -n "${DRIVER_WS:-}" ]; then source "$DRIVER_WS/install/setup.bash"; echo "driver ws: $DRIVER_WS"; fi
cd "$LIMO_WS" || exit 1
source install/local_setup.bash   # add erin_ws on top, keep the driver ws already sourced
mkdir -p maps logs
if [ -z "${BRINGUP:-}" ]; then
  if ros2 pkg prefix limo_bringup >/dev/null 2>&1; then BRINGUP="limo_bringup limo_start.launch.py"
  elif ros2 pkg prefix wego >/dev/null 2>&1; then BRINGUP="wego teleop_launch.py"
  else echo "[FAIL] no chassis launch found (set BRINGUP=\"pkg file.launch.py\")"; exit 1; fi
fi
echo "chassis launch: $BRINGUP"

# ---------- 1) map + raceline ----------
IMG=$(grep -E '^image:' "$MAP_YAML" | awk '{print $2}' | tr -d '"'"'")
case "$IMG" in /*) IMG_PATH="$IMG" ;; *) IMG_PATH="$(dirname "$MAP_YAML")/$IMG" ;; esac
if [ "$MAP_YAML" != "$LIMO_WS/maps/exam_map.yaml" ]; then
  cp "$IMG_PATH" maps/ || { echo "[FAIL] map image not found: $IMG_PATH"; exit 1; }
  sed "s|^image:.*|image: $(basename "$IMG_PATH")|" "$MAP_YAML" > maps/exam_map.yaml
fi
echo "== raceline =="
ros2 run limo_racing make_raceline maps/exam_map.yaml maps/exam_raceline.csv || { echo "[FAIL] raceline"; exit 1; }

# ---------- 2) background nodes ----------
PIDS=()
cleanup() {
  echo; echo "== stopping =="
  for p in "${PIDS[@]}"; do kill -TERM "$p" 2>/dev/null; done
  sleep 3
  for p in "${PIDS[@]}"; do kill -9 "$p" 2>/dev/null; done
  # leftovers of the launches (a half-dead launch once left limo_base running alone)
  pkill -f -9 'limo_base|ydlidar|rf2o|amcl|map_server|lifecycle_manager|rviz2' 2>/dev/null
}
trap cleanup EXIT
ros2 daemon stop >/dev/null 2>&1   # stale daemon from before Wi-Fi change

if ros2 node list --no-daemon 2>/dev/null | grep -q limo_base; then
  echo "[WARN] an old limo_base was still running -> stopped it. Run exam.sh again."; exit 1
fi

echo "== chassis + LiDAR  (logs/bringup.log) =="
ros2 launch $BRINGUP > logs/bringup.log 2>&1 &
PIDS+=($!)
for i in $(seq 1 30); do
  sleep 1
  ros2 topic info /scan 2>/dev/null | grep -q "Publisher count: [1-9]" && break
done
ros2 topic info /scan 2>/dev/null | grep -q "Publisher count: [1-9]" || { echo "[FAIL] no /scan - see logs/bringup.log"; exit 1; }
echo "   /scan OK"

echo "== localization  (logs/localization.log) =="
ros2 launch nav2_bringup localization_launch.py map:=maps/exam_map.yaml \
  params_file:=nav2_localization_params.yaml use_sim_time:=false > logs/localization.log 2>&1 &
PIDS+=($!)
sleep 5

echo "== RViz  (logs/rviz.log) =="
rviz2 -d install/limo_racing/share/limo_racing/config/racing.rviz > logs/rviz.log 2>&1 &
PIDS+=($!)

echo
echo "##########################################################"
echo "  RViz: 2D Pose Estimate (robot position + heading)"
echo "  wait for READY below, then press ENTER at the start call"
echo "  s + ENTER = stop,  ENTER = restart,  Ctrl+C = quit all"
echo "  other terminals: export ROS_DOMAIN_ID=$ROS_DOMAIN_ID ROS_LOCALHOST_ONLY=$ROS_LOCALHOST_ONLY"
echo "##########################################################"
ros2 run limo_racing racer --ros-args -p v_max:=$VMAX "${EXTRA[@]}"
