#!/usr/bin/env bash
# Start the robot in a mode:
#   ./start_robot.sh            auto mode — asks ESP32 3-pin toggle (Mode A = explore + poweroff, Mode B = voice)
#   ./start_robot.sh auto       same
#   ./start_robot.sh command    force command mode (voice + drivetrain)
#   ./start_robot.sh explore    force explore mode (SLAM + plant photos, no voice)
# Anything after the mode is passed to `ros2 launch`, e.g. `voice:=false`.
#
# Exists because systemd cannot `source` a setup file, and ROS 2 is entirely
# built around sourcing two of them: the distro overlay and this workspace's.
# Without both, `ros2 launch` is not on PATH and robot_interfaces cannot be
# imported.
set -euo pipefail

REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

MODE=auto
case "${1:-}" in
  auto|command|explore) MODE="$1"; shift ;;
  -h|--help) sed -n '2,7p' "$0"; exit 0 ;;
esac

# ROS setup files read variables that may be unset, so they can't run under `set -u`.
set +u
source /opt/ros/jazzy/setup.bash
source "$REPO/ros2_ws/install/setup.bash"

# The Pi's Python environment (created with --system-site-packages), if there is one.
[ -f "$REPO/.venv/bin/activate" ] && source "$REPO/.venv/bin/activate"
set -u

# Keep DDS off the wifi. Without this every ROS process multicasts to the whole
# subnet looking for peers, which costs real CPU on a Pi and finds your laptop.
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}"
export ROS_AUTOMATIC_DISCOVERY_RANGE="${ROS_AUTOMATIC_DISCOVERY_RANGE:-LOCALHOST}"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-42}"
export PYTHONUNBUFFERED=1

cd "$REPO"

AUTO_POWEROFF=0
if [ "$MODE" = "auto" ]; then
  DETECTED="$(python3 -m robot_core.power mode 2>/dev/null || echo none)"
  case "$DETECTED" in
    explore)
      echo "[start_robot] ESP32 toggle = Mode A (scheduled room mapping)"
      MODE=explore
      AUTO_POWEROFF=1
      ;;
    off)
      echo "[start_robot] ESP32 toggle = Center OFF — powering Pi off cleanly"
      python3 -m robot_core.power poweroff SWITCH_OFF
      exit 0
      ;;
    command)
      echo "[start_robot] ESP32 toggle = Mode B (always-on voice)"
      MODE=command
      ;;
    *)
      echo "[start_robot] No answer from the ESP32 — starting nothing (systemd retries; force with: $0 command)" >&2
      exit 1
      ;;
  esac
fi

if [ "$AUTO_POWEROFF" -eq 1 ]; then
  # Mode A scheduled job: run explore to completion, then notify ESP32 ($K) and halt cleanly.
  ros2 launch robot_bringup "$MODE.launch.py" "$@"
  echo "[start_robot] Mode A explore complete — notifying ESP32 and shutting down"
  python3 -m robot_core.power task-done
  exit 0
fi

exec ros2 launch robot_bringup "$MODE.launch.py" "$@"
