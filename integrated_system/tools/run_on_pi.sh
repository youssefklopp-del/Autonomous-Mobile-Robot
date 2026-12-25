#!/usr/bin/env bash
set -eo pipefail
root_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
mode="${1:-mock}"
task="${2:-1}"
if [[ "$mode" != mock && "$mode" != bench && "$mode" != hardware ]] || [[ "$task" != 1 && "$task" != 2 ]]; then
  echo 'Usage: bash tools/run_on_pi.sh [mock|bench|hardware] [1|2] [config_file]' >&2
  exit 2
fi
config_file="${3:-$root_dir/integration/system.$mode.task$task.json}"
source /opt/ros/jazzy/setup.bash
source "$root_dir/ros2_ws/install/setup.bash"
exec ros2 launch amr_system system.launch.py mode:="$mode" config_file:="$config_file"
