#!/usr/bin/env bash
set -euo pipefail

script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
project_root="$(cd "$script_dir/.." && pwd)"
workspace_root="$(cd "$project_root/../.." && pwd)"
workspace_tmp="${WORKSPACE_TMP:-$workspace_root/tmp}"

[[ -f /opt/ros/noetic/setup.bash ]] || {
  printf 'ERROR: ROS Noetic setup is missing: /opt/ros/noetic/setup.bash\n' >&2
  exit 64
}

source_ros_noetic() {
  source /opt/ros/noetic/setup.bash
}
source_ros_noetic
unset -f source_ros_noetic
export PATH="/opt/ros/noetic/bin:/usr/bin:/bin:/usr/sbin:/sbin"
export ROS_PACKAGE_PATH="$project_root/ros_ws/src:${ROS_PACKAGE_PATH:-}"
export PYTHONPATH="$project_root/src:${PYTHONPATH:-}"
export PYTHONPYCACHEPREFIX="$workspace_tmp/pycache"

exec /usr/bin/python3 -m qrs_patrol.system_launcher \
  --config "$project_root/configs/runtime/system.yaml" \
  --workspace-tmp "$workspace_tmp" "$@"
