#!/usr/bin/env bash
set -e
cd "$(dirname "$0")"
source /opt/ros/humble/setup.bash
source install/setup.bash
dir="$PWD/3rdparty/ardupilot_gazebo/build"
test -f "$dir/libArduPilotPlugin.so" || { echo "Missing $dir/libArduPilotPlugin.so"; exit 1; }
export GZ_SIM_SYSTEM_PLUGIN_PATH="$dir${GZ_SIM_SYSTEM_PLUGIN_PATH:+:$GZ_SIM_SYSTEM_PLUGIN_PATH}"
exec ros2 launch basic_robot heavy.launch.py "$@"
