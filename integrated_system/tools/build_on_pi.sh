#!/usr/bin/env bash
set -eo pipefail
root_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/jazzy/setup.bash
cd "$root_dir"
python3 tools/validate_bundle.py
python3 -B -m unittest discover -s tests -v
python3 -B -m unittest -v test_workbench test_vision
cd ros2_ws
colcon build --symlink-install
source install/setup.bash
ros2 interface show amr_robot_msgs/msg/RobotState
ros2 interface show amr_vision_msgs/msg/LaneEstimate
echo 'Build passed. Run bash tools/ros_acceptance.sh before hardware mode.'
