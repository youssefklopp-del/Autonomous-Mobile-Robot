#!/usr/bin/env bash
set -eo pipefail
root_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/jazzy/setup.bash
source "$root_dir/ros2_ws/install/setup.bash"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-77}"
cd "$root_dir"
python3 tools/ros_acceptance.py --task 1
python3 tools/ros_acceptance.py --task 2
for fault in feedback_loss esp_reboot estop vision_loss; do
  python3 tools/ros_acceptance.py --task 1 --fault "$fault" --timeout 20
done
