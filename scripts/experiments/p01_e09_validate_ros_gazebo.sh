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
    'Usage: p01_e09_validate_ros_gazebo.sh [--dry-run|--debug]' \
    '' \
    'Build the isolated catkin workspace, launch the E09 world, and validate ROS/Gazebo.' \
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

formal_run="$project_root/runs/P01/e09_gazebo/$batch_id"
printf 'project_root=%s\nworkspace_tmp=%s\nbatch_id=%s\nmode=%s\n' \
  "$project_root" "$workspace_tmp" "$batch_id" "$mode"
if [[ "$mode" == "dry-run" ]]; then
  printf 'run_dir=%s\nDry run: no build, launch, or files created.\n' "$formal_run"
  exit 0
fi

[[ -f /opt/ros/noetic/setup.bash ]] || { printf 'ERROR: ROS Noetic setup is missing\n' >&2; exit 64; }
source /opt/ros/noetic/setup.bash
# ROS Noetic's Python tools use /usr/bin/env python3. Put the Ubuntu system
# interpreter ahead of Conda so spawn_model and controller_manager see rospy,
# rospkg, and the apt-installed ROS modules.
export PATH="/opt/ros/noetic/bin:/usr/bin:/bin:/usr/sbin:/sbin"
command -v roslaunch >/dev/null || { printf 'ERROR: roslaunch is required\n' >&2; exit 64; }
command -v catkin_make >/dev/null || { printf 'ERROR: catkin_make is required\n' >&2; exit 64; }
[[ -x "$ros_python" ]] || { printf 'ERROR: ROS Python not found: %s\n' "$ros_python" >&2; exit 64; }

if [[ "$mode" == "formal" ]]; then
  [[ -z "$(git -C "$project_root" status --porcelain)" ]] || { printf 'ERROR: project worktree must be clean\n' >&2; exit 64; }
  [[ ! -e "$formal_run" ]] || { printf 'ERROR: refusing to overwrite E09 run: %s\n' "$formal_run" >&2; exit 64; }
  run_dir="$formal_run"
  runtime_tmp="$workspace_tmp/e09-formal-$batch_id"
  [[ ! -e "$runtime_tmp" ]] || { printf 'ERROR: refusing to overwrite E09 temporary runtime: %s\n' "$runtime_tmp" >&2; exit 64; }
else
  mkdir -p "$workspace_tmp"
  run_dir="$(mktemp -d "$workspace_tmp/e09-debug.XXXXXX")"
  runtime_tmp="$run_dir/runtime"
fi
evidence="$run_dir/evidence"
catkin_base="$runtime_tmp/catkin"
catkin_build="$runtime_tmp/catkin-build"
catkin_devel="$runtime_tmp/catkin-devel"
ros_home="$runtime_tmp/ros-home"
ros_log_dir="$runtime_tmp/ros-log"
gazebo_log_path="$runtime_tmp/gazebo-log"

mkdir -p "$evidence" "$catkin_base" "$ros_home" "$ros_log_dir" "$gazebo_log_path"
cp "$project_root/configs/experiments/e09_gazebo_preflight.json" "$evidence/e09_gazebo_preflight.json"
printf 'run_dir=%s\nruntime_tmp=%s\n' "$run_dir" "$runtime_tmp"

# rosdep stores downloaded indexes under ROS_HOME. Seed the isolated temporary
# ROS_HOME from the host's existing read-only cache instead of writing new
# intermediate data into the user profile or contacting the network.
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
export ROS_MASTER_URI="http://127.0.0.1:11319"
export GAZEBO_MASTER_URI="http://127.0.0.1:11349"
export ROS_IP="127.0.0.1"

{
  printf 'experiment_id=P01-E09\nmode=%s\nproject_commit=%s\n' \
    "$mode" "$(git -C "$project_root" rev-parse HEAD)"
  printf 'ros_distribution=%s\n' "$(rosversion -d)"
  printf 'gazebo_version=%s\n' "$(gzserver --version 2>&1 | sed -n '1p')"
  printf 'ros_python=%s\n' "$($ros_python --version 2>&1)"
} >"$evidence/experiment-metadata.txt"

rosdep check --from-paths "$project_root/ros_ws/src" --ignore-src \
  >"$evidence/rosdep-check.log" 2>&1
printf '0\n' >"$evidence/rosdep-check.status"

catkin_make -C "$catkin_base" \
  --source "$project_root/ros_ws/src" \
  --build "$catkin_build" \
  --no-color \
  -DPYTHON_EXECUTABLE="$ros_python" \
  -DCATKIN_DEVEL_PREFIX="$catkin_devel" \
  >"$evidence/catkin-build.log" 2>&1
printf '0\n' >"$evidence/catkin-build.status"
source "$catkin_devel/setup.bash"

xacro "$project_root/ros_ws/src/qrs_patrol_description/urdf/experiments/qrs_anymal_e09.urdf.xacro" \
  -o "$runtime_tmp/qrs_anymal_e09.urdf"
check_urdf "$runtime_tmp/qrs_anymal_e09.urdf" >"$evidence/check-urdf.log" 2>&1
printf '0\n' >"$evidence/check-urdf.status"

roslaunch_pid=""
cleanup() {
  if [[ -n "$roslaunch_pid" ]] && kill -0 "$roslaunch_pid" 2>/dev/null; then
    kill -INT "$roslaunch_pid" 2>/dev/null || true
    wait "$roslaunch_pid" 2>/dev/null || true
  fi
}
trap cleanup EXIT INT TERM

roslaunch qrs_patrol_bringup simulation.launch gui:=false \
  >"$evidence/roslaunch.log" 2>&1 &
roslaunch_pid=$!

ready=0
for _ in $(seq 1 60); do
  kill -0 "$roslaunch_pid" 2>/dev/null || break
  if rosservice list 2>/dev/null | grep -qx '/gazebo/get_model_state' && \
     rosservice list 2>/dev/null | grep -qx '/qrs_anymal/controller_manager/list_controllers'; then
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

rosnode list >"$evidence/rosnode-list.txt"
rostopic list >"$evidence/rostopic-list.txt"
rosparam get /use_sim_time >"$evidence/use-sim-time.txt"
rostopic echo -n 1 /clock >"$evidence/clock-sample.txt"

set +e
PYTHONPATH="$project_root/src:${PYTHONPATH:-}" "$ros_python" -m qrs_patrol.simulation.gazebo \
  --config "$project_root/configs/experiments/e09_gazebo_preflight.json" \
  --output "$evidence/runtime-preflight.json" \
  >"$evidence/runtime-preflight.log" 2>&1
probe_status=$?
set -e
printf '%s\n' "$probe_status" >"$evidence/runtime-preflight.status"
if ((probe_status != 0)); then
  tail -n 160 "$evidence/runtime-preflight.log" >&2
  tail -n 160 "$evidence/roslaunch.log" >&2
  exit "$probe_status"
fi

printf '0\n' >"$evidence/roslaunch.status"
cleanup
roslaunch_pid=""
trap - EXIT INT TERM
printf 'DONE E09 run=%s\n' "$run_dir"
