#!/usr/bin/env bash
# Usage: bash run.sh [--install | --check | --build-only]
set -eo pipefail
cd "$(dirname "$0")"
mode=${1:-gui}
case "$mode" in
  --install)
    sudo apt-get update
    sudo apt-get install gazebo ros-humble-gazebo-ros ros-humble-gazebo-plugins python3-numpy python3-pytest python3-colcon-common-extensions
    ;;
  --check|--build-only|gui) ;;
  *) echo "Usage: bash run.sh [--install | --check | --build-only]" >&2; exit 2 ;;
esac
source /opt/ros/humble/setup.bash
colcon build --packages-select exitnav
source install/setup.bash
colcon test --packages-select exitnav --return-code-on-test-failure
colcon test-result --verbose
if [[ "$mode" == --build-only ]]; then exit 0; fi
if ! command -v gzserver >/dev/null || ! ros2 pkg prefix gazebo_ros >/dev/null || ! ros2 pkg prefix gazebo_plugins >/dev/null; then
  echo "Missing Gazebo Classic or Humble plugins. On Ubuntu 22.04 with ROS 2 Humble, run bash run.sh --install." >&2
  exit 1
fi
export GAZEBO_MODEL_DATABASE_URI=""
if [[ "$mode" == --check ]]; then
  exec bash src/exitnav/tools/run_gazebo_check.sh
fi
exec ros2 launch exitnav exitnav.launch.py
