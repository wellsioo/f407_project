#!/usr/bin/env bash
set -e
cd ~/gx_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select gx_mission --cmake-args -DBUILD_TESTING=ON -DCMAKE_BUILD_TYPE=Release
ctest --test-dir build/gx_mission --output-on-failure
source install/setup.bash
export ROS_DOMAIN_ID=94 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
install/gx_mission/lib/gx_mission/mission --ros-args -r __ns:=/gx_test -p cx:=320 -p cy:=240 &
pid=$!
trap 'kill -INT "$pid" 2>/dev/null || true' EXIT
ros2 run gx_mission replay.py --ros-args -r __ns:=/gx_test
