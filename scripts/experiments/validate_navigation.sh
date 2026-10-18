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
    'Usage: validate_navigation.sh [--dry-run|--debug]' \
    '' \
    'Run E11 M0 noisy-odometry SLAM, save a map, then validate AMCL localization.' \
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

formal_run="$project_root/runs/P01/e11_navigation/$batch_id"
printf 'project_root=%s\nworkspace_tmp=%s\nbatch_id=%s\nmode=%s\n' \
  "$project_root" "$workspace_tmp" "$batch_id" "$mode"
if [[ "$mode" == "dry-run" ]]; then
  printf 'run_dir=%s\nDry run: no build, Gazebo, SLAM, localization, or files created.\n' "$formal_run"
  exit 0
fi

[[ -f /opt/ros/noetic/setup.bash ]] || { printf 'ERROR: ROS Noetic setup is missing\n' >&2; exit 64; }
source /opt/ros/noetic/setup.bash
export PATH="/opt/ros/noetic/bin:/usr/bin:/bin:/usr/sbin:/sbin"
for command in catkin_make roslaunch rosdep; do
  command -v "$command" >/dev/null || { printf 'ERROR: %s is required\n' "$command" >&2; exit 64; }
done
for package in gmapping map_server amcl robot_localization; do
  rospack find "$package" >/dev/null 2>&1 || { printf 'ERROR: ROS package is missing: %s\n' "$package" >&2; exit 64; }
done
[[ -x "$ros_python" ]] || { printf 'ERROR: ROS Python not found: %s\n' "$ros_python" >&2; exit 64; }

if [[ "$mode" == "formal" ]]; then
  [[ -z "$(git -C "$project_root" status --porcelain)" ]] || { printf 'ERROR: project worktree must be clean\n' >&2; exit 64; }
  [[ ! -e "$formal_run" ]] || { printf 'ERROR: refusing to overwrite E11 run: %s\n' "$formal_run" >&2; exit 64; }
  run_dir="$formal_run"
  runtime_tmp="$workspace_tmp/e11-formal-$batch_id"
  [[ ! -e "$runtime_tmp" ]] || { printf 'ERROR: refusing to overwrite E11 temporary runtime: %s\n' "$runtime_tmp" >&2; exit 64; }
else
  mkdir -p "$workspace_tmp"
  run_dir="$(mktemp -d "$workspace_tmp/e11-debug.XXXXXX")"
  runtime_tmp="$run_dir/runtime"
fi

evidence="$run_dir/evidence"
map_dir="$evidence/maps"
tf_dir="$evidence/tf"
catkin_base="$runtime_tmp/catkin"
catkin_build="$runtime_tmp/catkin-build"
catkin_devel="$runtime_tmp/catkin-devel"
ros_home="$runtime_tmp/ros-home"
ros_log_dir="$runtime_tmp/ros-log"
gazebo_log_path="$runtime_tmp/gazebo-log"
mkdir -p "$evidence" "$map_dir" "$tf_dir" "$catkin_base" "$ros_home" "$ros_log_dir" "$gazebo_log_path"
cp "$project_root/configs/experiments/navigation_validation.json" "$evidence/navigation_validation.json"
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
export ROS_MASTER_URI="http://127.0.0.1:11321"
export GAZEBO_MASTER_URI="http://127.0.0.1:11351"
export ROS_IP="127.0.0.1"
export PYTHONPYCACHEPREFIX="$runtime_tmp/pycache"

{
  printf 'experiment_id=P01-E11-M0\nmode=%s\nproject_commit=%s\n' "$mode" "$(git -C "$project_root" rev-parse HEAD)"
  printf 'ros_distribution=%s\n' "$(rosversion -d)"
  printf 'gazebo_version=%s\n' "$(gzserver --version 2>&1 | sed -n '1p')"
  printf 'ros_python=%s\n' "$($ros_python --version 2>&1)"
  dpkg-query -W -f='${Package}=${Version}\n' ros-noetic-gmapping ros-noetic-map-server ros-noetic-amcl ros-noetic-robot-localization
  printf 'capability_boundary=M0 uses bounded noisy simulator truth odometry; M1 legged state estimation and PPO control are not claimed.\n'
} >"$evidence/experiment-metadata.txt"

rosdep check --from-paths "$project_root/ros_ws/src" --ignore-src >"$evidence/rosdep-check.log" 2>&1
printf '0\n' >"$evidence/rosdep-check.status"
catkin_make -C "$catkin_base" --source "$project_root/ros_ws/src" --build "$catkin_build" \
  --no-color -DPYTHON_EXECUTABLE="$ros_python" -DCATKIN_DEVEL_PREFIX="$catkin_devel" \
  >"$evidence/catkin-build.log" 2>&1
printf '0\n' >"$evidence/catkin-build.status"
source "$catkin_devel/setup.bash"

launch_pid=""
cleanup() {
  if [[ -n "$launch_pid" ]] && kill -0 "$launch_pid" 2>/dev/null; then
    kill -INT "$launch_pid" 2>/dev/null || true
    wait "$launch_pid" 2>/dev/null || true
  fi
}
trap cleanup EXIT INT TERM

wait_for_mapping() {
  local ready=0
  for _ in $(seq 1 75); do
    kill -0 "$launch_pid" 2>/dev/null || break
    if rosservice list 2>/dev/null | grep -qx '/qrs_anymal/e11/reset_pose' && \
       rostopic list 2>/dev/null | grep -qx '/map' && \
       rostopic list 2>/dev/null | grep -qx '/qrs_anymal/scan'; then
      ready=1
      break
    fi
    sleep 1
  done
  ((ready == 1))
}

roslaunch qrs_patrol_navigation mapping.launch gui:=false rviz:=false >"$evidence/mapping-roslaunch.log" 2>&1 &
launch_pid=$!
if ! wait_for_mapping; then
  tail -n 180 "$evidence/mapping-roslaunch.log" >&2
  printf '1\n' >"$evidence/mapping-roslaunch.status"
  exit 1
fi
sleep 5

set +e
PYTHONPATH="$project_root/src:${PYTHONPATH:-}" "$ros_python" -m qrs_patrol.navigation.validation.localization \
  --mode explore --config "$project_root/configs/experiments/navigation_validation.json" \
  --output "$evidence/mapping-exploration.json" >"$evidence/mapping-exploration.log" 2>&1
explore_status=$?
set -e
printf '%s\n' "$explore_status" >"$evidence/mapping-exploration.status"
if ((explore_status != 0)); then
  tail -n 180 "$evidence/mapping-exploration.log" >&2
  tail -n 180 "$evidence/mapping-roslaunch.log" >&2
  exit "$explore_status"
fi

rosrun map_server map_saver -f "$map_dir/e11_m0" >"$evidence/map-saver.log" 2>&1
printf '0\n' >"$evidence/map-saver.status"
PYTHONPATH="$project_root/src:${PYTHONPATH:-}" "$ros_python" -m qrs_patrol.navigation.validation.localization \
  --mode map-audit --config "$project_root/configs/experiments/navigation_validation.json" \
  --map-yaml "$map_dir/e11_m0.yaml" --output "$evidence/map-audit.json" \
  >"$evidence/map-audit.log" 2>&1
printf '0\n' >"$evidence/map-audit.status"

(cd "$tf_dir" && rosrun tf2_tools view_frames.py >"$evidence/mapping-view-frames.log" 2>&1)
printf '0\n' >"$evidence/mapping-view-frames.status"
mv "$tf_dir/frames.pdf" "$tf_dir/mapping-frames.pdf"
mv "$tf_dir/frames.gv" "$tf_dir/mapping-frames.gv"
kill -INT "$launch_pid" 2>/dev/null || true
wait "$launch_pid" 2>/dev/null || true
launch_pid=""
printf '0\n' >"$evidence/mapping-roslaunch.status"

roslaunch qrs_patrol_navigation localization.launch \
  map_file:="$map_dir/e11_m0.yaml" gui:=false rviz:=false >"$evidence/localization-roslaunch.log" 2>&1 &
launch_pid=$!
if ! wait_for_mapping || ! rostopic list 2>/dev/null | grep -qx '/amcl_pose'; then
  tail -n 180 "$evidence/localization-roslaunch.log" >&2
  printf '1\n' >"$evidence/localization-roslaunch.status"
  exit 1
fi
sleep 5
rosnode list >"$evidence/rosnode-list.txt"
rostopic list >"$evidence/rostopic-list.txt"

set +e
PYTHONPATH="$project_root/src:${PYTHONPATH:-}" "$ros_python" -m qrs_patrol.navigation.validation.localization \
  --mode localize --config "$project_root/configs/experiments/navigation_validation.json" \
  --output "$evidence/localization-validation.json" >"$evidence/localization-validation.log" 2>&1
localization_status=$?
set -e
printf '%s\n' "$localization_status" >"$evidence/localization-validation.status"
if ((localization_status != 0)); then
  tail -n 180 "$evidence/localization-validation.log" >&2
  tail -n 180 "$evidence/localization-roslaunch.log" >&2
  exit "$localization_status"
fi

(cd "$tf_dir" && rosrun tf2_tools view_frames.py >"$evidence/localization-view-frames.log" 2>&1)
printf '0\n' >"$evidence/localization-view-frames.status"
mv "$tf_dir/frames.pdf" "$tf_dir/localization-frames.pdf"
mv "$tf_dir/frames.gv" "$tf_dir/localization-frames.gv"
set +e
timeout 4s rosrun tf tf_echo map base_footprint >"$tf_dir/map-to-base-footprint.txt" 2>&1
tf_echo_status=$?
set -e
if ((tf_echo_status != 0 && tf_echo_status != 124)); then
  printf '%s\n' "$tf_echo_status" >"$evidence/tf-echo.status"
  exit "$tf_echo_status"
fi
grep -q 'Translation:' "$tf_dir/map-to-base-footprint.txt"
printf '0\n' >"$evidence/tf-echo.status"

kill -INT "$launch_pid" 2>/dev/null || true
wait "$launch_pid" 2>/dev/null || true
launch_pid=""
printf '0\n' >"$evidence/localization-roslaunch.status"
trap - EXIT INT TERM
printf 'DONE E11 M0 run=%s\n' "$run_dir"
