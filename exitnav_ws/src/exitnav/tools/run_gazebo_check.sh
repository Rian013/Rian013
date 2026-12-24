#!/usr/bin/env bash
# Run from the workspace root with ROS and install/setup.bash sourced.
set -eo pipefail
export GAZEBO_MODEL_DATABASE_URI=""
ros2 launch exitnav exitnav.launch.py gui:=false >gazebo_runtime.log 2>&1 &
server=$!
cleanup() {
  kill -INT "$server" 2>/dev/null || true
  tail -60 gazebo_runtime.log
}
trap cleanup EXIT
python3 src/exitnav/tools/gazebo_check.py
