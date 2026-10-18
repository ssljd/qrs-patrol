#!/usr/bin/env bash
set -euo pipefail

script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
project_root="${PROJECT_ROOT:-$(cd "$script_dir/../.." && pwd)}"
workspace_root="${WORKSPACE_ROOT:-$(cd "$project_root/../.." && pwd)}"
workspace_tmp="${WORKSPACE_TMP:-$workspace_root/tmp}"
batch_id="${BATCH_ID:-$(date +%Y%m%d)}"
ros_python="${ROS_PYTHON:-/usr/bin/python3}"
mode="formal"

usage() {
  printf '%s\n' \
    'Usage: p01_e10_validate_tf_sensors.sh [--dry-run|--debug]' \
    '' \
    'Build and launch E10, validate TF/sensors/time, record a bag, then replay it.' \
    '' \
    'Environment: BATCH_ID, WORKSPACE_TMP, ROS_PYTHON'
}

case "${1:-}" in
  -h|--help) usage; exit 0 ;;
  --dry-run) mode="dry-run" ;;
  --debug) mode="debug" ;;
  "") ;;
  *) printf 'ERROR: unknown argument: %s\n' "$1" >&2; exit 64 ;;
esac
[[ "$batch_id" =~ ^[0-9]{8}$ ]] || { printf 'ERROR: BATCH_ID must use YYYYMMDD\n' >&2; exit 64; }

formal_run="$project_root/runs/P01/e10_sensors/$batch_id"
printf 'project_root=%s\nworkspace_tmp=%s\nbatch_id=%s\nmode=%s\n' \
  "$project_root" "$workspace_tmp" "$batch_id" "$mode"
if [[ "$mode" == "dry-run" ]]; then
  printf 'run_dir=%s\nDry run: no build, launch, recording, or files created.\n' "$formal_run"
  exit 0
fi

[[ -f /opt/ros/noetic/setup.bash ]] || { printf 'ERROR: ROS Noetic setup is missing\n' >&2; exit 64; }
source /opt/ros/noetic/setup.bash
export PATH="/opt/ros/noetic/bin:/usr/bin:/bin:/usr/sbin:/sbin"
for command in catkin_make rosbag roslaunch roscore rosdep; do
  command -v "$command" >/dev/null || { printf 'ERROR: %s is required\n' "$command" >&2; exit 64; }
done
[[ -x "$ros_python" ]] || { printf 'ERROR: ROS Python not found: %s\n' "$ros_python" >&2; exit 64; }

if [[ "$mode" == "formal" ]]; then
  [[ -z "$(git -C "$project_root" status --porcelain)" ]] || { printf 'ERROR: project worktree must be clean\n' >&2; exit 64; }
  [[ ! -e "$formal_run" ]] || { printf 'ERROR: refusing to overwrite E10 run: %s\n' "$formal_run" >&2; exit 64; }
  run_dir="$formal_run"
  runtime_tmp="$workspace_tmp/e10-formal-$batch_id"
  [[ ! -e "$runtime_tmp" ]] || { printf 'ERROR: refusing to overwrite E10 temporary runtime: %s\n' "$runtime_tmp" >&2; exit 64; }
else
  mkdir -p "$workspace_tmp"
  run_dir="$(mktemp -d "$workspace_tmp/e10-debug.XXXXXX")"
  runtime_tmp="$run_dir/runtime"
fi

evidence="$run_dir/evidence"
bag_dir="$evidence/bags"
tf_dir="$evidence/tf"
catkin_base="$runtime_tmp/catkin"
catkin_build="$runtime_tmp/catkin-build"
catkin_devel="$runtime_tmp/catkin-devel"
ros_home="$runtime_tmp/ros-home"
ros_log_dir="$runtime_tmp/ros-log"
gazebo_log_path="$runtime_tmp/gazebo-log"
mkdir -p "$evidence" "$bag_dir" "$tf_dir" "$catkin_base" "$ros_home" "$ros_log_dir" "$gazebo_log_path"
cp "$project_root/configs/experiments/e10_sensor_validation.json" "$evidence/e10_sensor_validation.json"
printf 'run_dir=%s\nruntime_tmp=%s\n' "$run_dir" "$runtime_tmp"

account_home="$(getent passwd "$(id -u)" | cut -d: -f6)"
if [[ -d "$account_home/.ros/rosdep" ]]; then
  mkdir -p "$ros_home/rosdep"
  cp -a "$account_home/.ros/rosdep/." "$ros_home/rosdep/"
else
  printf 'ERROR: existing rosdep cache not found under the account ROS directory\n' >&2
  exit 64
fi

export ROS_HOME="$ros_home"
export ROS_LOG_DIR="$ros_log_dir"
export GAZEBO_LOG_PATH="$gazebo_log_path"
export GAZEBO_MODEL_DATABASE_URI=""
export ROS_MASTER_URI="http://127.0.0.1:11320"
export GAZEBO_MASTER_URI="http://127.0.0.1:11350"
export ROS_IP="127.0.0.1"
export PYTHONPYCACHEPREFIX="$runtime_tmp/pycache"

{
  printf 'experiment_id=P01-E10\nmode=%s\nproject_commit=%s\n' "$mode" "$(git -C "$project_root" rev-parse HEAD)"
  printf 'ros_distribution=%s\n' "$(rosversion -d)"
  printf 'gazebo_version=%s\n' "$(gzserver --version 2>&1 | sed -n '1p')"
  printf 'ros_python=%s\n' "$($ros_python --version 2>&1)"
} >"$evidence/experiment-metadata.txt"

rosdep check --from-paths "$project_root/ros_ws/src" --ignore-src >"$evidence/rosdep-check.log" 2>&1
printf '0\n' >"$evidence/rosdep-check.status"
catkin_make -C "$catkin_base" --source "$project_root/ros_ws/src" --build "$catkin_build" \
  --no-color -DPYTHON_EXECUTABLE="$ros_python" -DCATKIN_DEVEL_PREFIX="$catkin_devel" \
  >"$evidence/catkin-build.log" 2>&1
printf '0\n' >"$evidence/catkin-build.status"
source "$catkin_devel/setup.bash"

xacro "$project_root/ros_ws/src/qrs_patrol_description/urdf/experiments/qrs_anymal_e09.urdf.xacro" -o "$runtime_tmp/qrs_anymal_e09.urdf"
check_urdf "$runtime_tmp/qrs_anymal_e09.urdf" >"$evidence/check-urdf.log" 2>&1
printf '0\n' >"$evidence/check-urdf.status"

roslaunch_pid=""
rosbag_pid=""
roscore_pid=""
cleanup() {
  for pid in "$rosbag_pid" "$roslaunch_pid" "$roscore_pid"; do
    if [[ -n "$pid" ]] && kill -0 "$pid" 2>/dev/null; then
      kill -INT "$pid" 2>/dev/null || true
      wait "$pid" 2>/dev/null || true
    fi
  done
}
trap cleanup EXIT INT TERM

roslaunch qrs_patrol_bringup sensor_validation.launch gui:=false rviz:=false >"$evidence/roslaunch.log" 2>&1 &
roslaunch_pid=$!
ready=0
for _ in $(seq 1 60); do
  kill -0 "$roslaunch_pid" 2>/dev/null || break
  if rosservice list 2>/dev/null | grep -qx '/gazebo/get_model_state' && \
     rostopic list 2>/dev/null | grep -qx '/qrs_anymal/front_camera/depth/points'; then
    ready=1
    break
  fi
  sleep 1
done
if ((ready == 0)); then
  tail -n 160 "$evidence/roslaunch.log" >&2
  printf '1\n' >"$evidence/roslaunch.status"
  exit 1
fi
sleep 5

rosnode list >"$evidence/rosnode-list.txt"
rostopic list >"$evidence/rostopic-list.txt"
rosparam get /use_sim_time >"$evidence/use-sim-time.txt"

bag_file="$bag_dir/sensor_check.bag"
topics=(
  /tf /tf_static /clock
  /qrs_anymal/imu/data /qrs_anymal/joint_states /qrs_anymal/scan
  /qrs_anymal/front_camera/rgb/image_raw
  /qrs_anymal/front_camera/depth/image_raw
  /qrs_anymal/front_camera/depth/points
  /qrs_anymal/e10_reference_path
)
rosbag record --lz4 --duration=14 -O "$bag_file" "${topics[@]}" >"$evidence/rosbag-record.log" 2>&1 &
rosbag_pid=$!
sleep 1

set +e
PYTHONPATH="$project_root/src:${PYTHONPATH:-}" "$ros_python" -m qrs_patrol.simulation.sensors \
  --config "$project_root/configs/experiments/e10_sensor_validation.json" \
  --output "$evidence/live-validation.json" --mode live >"$evidence/live-validation.log" 2>&1
live_status=$?
set -e
printf '%s\n' "$live_status" >"$evidence/live-validation.status"
if ((live_status != 0)); then
  tail -n 160 "$evidence/live-validation.log" >&2
  exit "$live_status"
fi

(cd "$tf_dir" && rosrun tf2_tools view_frames.py >"$evidence/view-frames.log" 2>&1)
printf '0\n' >"$evidence/view-frames.status"
set +e
timeout 4s rosrun tf tf_echo base_link camera_depth_optical_frame >"$tf_dir/base-link-to-camera.txt" 2>&1
tf_echo_status=$?
set -e
if ((tf_echo_status != 0 && tf_echo_status != 124)); then
  printf '%s\n' "$tf_echo_status" >"$evidence/tf-echo.status"
  exit "$tf_echo_status"
fi
grep -q 'Translation:' "$tf_dir/base-link-to-camera.txt"
printf '0\n' >"$evidence/tf-echo.status"

set +e
wait "$rosbag_pid"
record_status=$?
set -e
rosbag_pid=""
printf '%s\n' "$record_status" >"$evidence/rosbag-record.status"
((record_status == 0)) || exit "$record_status"
[[ -s "$bag_file" ]] || { printf 'ERROR: rosbag is missing or empty\n' >&2; exit 1; }
rosbag info --yaml "$bag_file" >"$evidence/rosbag-info.yaml"

kill -INT "$roslaunch_pid" 2>/dev/null || true
wait "$roslaunch_pid" 2>/dev/null || true
roslaunch_pid=""
printf '0\n' >"$evidence/roslaunch.status"

roscore -p 11320 >"$evidence/replay-roscore.log" 2>&1 &
roscore_pid=$!
replay_ready=0
for _ in $(seq 1 30); do
  if rosparam list >/dev/null 2>&1; then replay_ready=1; break; fi
  sleep 1
done
((replay_ready == 1)) || { printf 'ERROR: replay roscore did not start\n' >&2; exit 1; }
rosparam set /use_sim_time true

set +e
PYTHONPATH="$project_root/src:${PYTHONPATH:-}" "$ros_python" -m qrs_patrol.simulation.sensors \
  --config "$project_root/configs/experiments/e10_sensor_validation.json" \
  --output "$evidence/replay-validation.json" --mode replay >"$evidence/replay-validation.log" 2>&1 &
replay_probe_pid=$!
sleep 1
rosbag play --quiet "$bag_file" >"$evidence/rosbag-play.log" 2>&1
play_status=$?
wait "$replay_probe_pid"
replay_status=$?
set -e
printf '%s\n' "$play_status" >"$evidence/rosbag-play.status"
printf '%s\n' "$replay_status" >"$evidence/replay-validation.status"
((play_status == 0 && replay_status == 0)) || {
  tail -n 160 "$evidence/rosbag-play.log" >&2
  tail -n 160 "$evidence/replay-validation.log" >&2
  exit 1
}

kill -INT "$roscore_pid" 2>/dev/null || true
wait "$roscore_pid" 2>/dev/null || true
roscore_pid=""
trap - EXIT INT TERM
printf 'DONE E10 run=%s\n' "$run_dir"
