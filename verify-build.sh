#!/usr/bin/env bash
# Independent colcon output paths. Keep the working build untouched.
set -eo pipefail
cd "$(dirname "$0")"
source /opt/ros/humble/setup.bash
mkdir -p log
out=$(mktemp -d "$PWD/log/verify-XXXXXXXX")
echo "Build logs: $out"
colcon --log-base "$out/events" build --build-base "$out/build" --install-base "$out/install" 2>&1 | tee "$out/output.txt"
source "$out/install/setup.bash"
share="$(ros2 pkg prefix basic_robot)/share/basic_robot"
for file in models/heavy/model.sdf models/heavy/display.urdf models/heavy/model.config worlds/heavy.sdf launch/heavy.launch.py rviz/wildthumper_config.rviz meshes/puma_link{1..7}.stl; do
  test -s "$share/$file" || { echo "Missing: $file"; exit 1; }
done
echo "Installed resources OK. Review colcon warnings in $out/output.txt"
