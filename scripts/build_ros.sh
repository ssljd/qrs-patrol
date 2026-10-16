#!/usr/bin/env bash
set -euo pipefail

script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
project_root="$(cd "$script_dir/.." && pwd)"
workspace_root="$(cd "$project_root/../.." && pwd)"
workspace_tmp="${WORKSPACE_TMP:-$workspace_root/tmp}"
catkin_root="$workspace_tmp/qrs-catkin"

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

mkdir -p "$catkin_root/workspace"
exec catkin_make \
  -C "$catkin_root/workspace" \
  --source "$project_root/ros_ws/src" \
  --build "$catkin_root/build" \
  --cmake-args -DCATKIN_DEVEL_PREFIX="$catkin_root/devel" "$@"
