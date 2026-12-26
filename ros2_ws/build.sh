#!/usr/bin/env bash
# Build the workspace. Uses the system Python: ROS needs its packages, and CMake
# may otherwise pick a newer one (such as in ~/.local/bin) that lacks them.
set -e
cd "$(dirname "$0")"
source /opt/ros/lyrical/setup.bash
colcon build --symlink-install --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3 "$@"
echo
echo "Done. Now run:  source $PWD/install/setup.bash && ros2 launch lidar_bot sim.launch.py"
