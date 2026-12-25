#!/usr/bin/env bash
# Run with bash tools/check_on_pi.sh [--ros-build]. No installs or camera ownership changes.
set -eo pipefail
root_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$root_dir"
python3 workbench.py doctor
python3 -B -m unittest -v test_workbench test_vision
python3 workbench.py demo --out runs/pi_check/synthetic
python3 workbench.py evaluate --config runs/pi_check/synthetic/demo_config.json --labels runs/pi_check/synthetic/labels.csv --out runs/pi_check/evaluation
if [[ "${1:-}" == "--ros-build" ]]; then
  source /opt/ros/jazzy/setup.bash
  cd "$root_dir/ros2_ws"
  colcon build --symlink-install --packages-select amr_vision_msgs amr_vision
  source install/setup.bash
  ros2 interface show amr_vision_msgs/msg/LaneEstimate
  cd "$root_dir"
  python3 -B tools/ros_smoke.py --config runs/pi_check/synthetic/demo_config.json
elif [[ -n "${1:-}" ]]; then
  echo 'Usage: bash tools/check_on_pi.sh [--ros-build]' >&2
  exit 2
fi
