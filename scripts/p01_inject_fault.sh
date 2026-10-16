#!/usr/bin/env bash
set -euo pipefail

fault="${1:-}"
case "$fault" in
  sensor_interruption|message_delay|data_freeze|localization_jump|road_blockage|action_delay|external_push|inference_stop) ;;
  *)
    printf 'Usage: p01_inject_fault.sh {%s}\n' \
      'sensor_interruption|message_delay|data_freeze|localization_jump|road_blockage|action_delay|external_push|inference_stop' >&2
    exit 64
    ;;
esac

[[ -f /opt/ros/noetic/setup.bash ]] || {
  printf 'ERROR: ROS Noetic setup is missing: /opt/ros/noetic/setup.bash\n' >&2
  exit 64
}
source_ros_noetic() {
  source /opt/ros/noetic/setup.bash
}
source_ros_noetic
unset -f source_ros_noetic

payload="{\"fault_id\":\"$fault\"}"
exec rostopic pub -1 /p01/fault/inject std_msgs/String "data: '$payload'"
