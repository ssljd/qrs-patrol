#!/usr/bin/env bash
set -euo pipefail

script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
project_root="${PROJECT_ROOT:-$(cd "$script_dir/../.." && pwd)}"
workspace_root="${WORKSPACE_ROOT:-$(cd "$project_root/../.." && pwd)}"
workspace_tmp="${WORKSPACE_TMP:-$workspace_root/tmp}"
batch_id="${BATCH_ID:-$(date +%Y%m%d)}"
e11_batch_id="${NAVIGATION_BATCH_ID:-20261013}"
ros_python="${ROS_PYTHON:-/usr/bin/python3}"
mode="formal"

usage() {
  printf '%s\n' \
    'Usage: validate_obstacle_avoidance.sh [--dry-run|--debug]' \
    '' \
    'Run the frozen E13 move_base/DWA scenarios twice and audit route' \
    'completion, collisions, replanning latency, and blocked-path stopping.' \
    '' \
    'Environment: BATCH_ID, NAVIGATION_BATCH_ID, WORKSPACE_TMP, ROS_PYTHON'
}

case "${1:-}" in
  -h|--help) usage; exit 0 ;;
  --dry-run) mode="dry-run" ;;
  --debug) mode="debug" ;;
  "") ;;
  *) printf 'ERROR: unknown argument: %s\n' "$1" >&2; exit 64 ;;
esac
[[ "$batch_id" =~ ^[0-9]{8}$ ]] || { printf 'ERROR: BATCH_ID must use YYYYMMDD\n' >&2; exit 64; }
[[ "$e11_batch_id" =~ ^[0-9]{8}$ ]] || { printf 'ERROR: NAVIGATION_BATCH_ID must use YYYYMMDD\n' >&2; exit 64; }

formal_run="$project_root/runs/P01/e13_obstacle_avoidance/$batch_id"
source_map_root="$project_root/runs/P01/e11_navigation/$e11_batch_id/evidence/maps/e11_m0"
protocol="$project_root/configs/experiments/obstacle_scenarios.yaml"
printf 'project_root=%s\nworkspace_tmp=%s\nbatch_id=%s\ne11_batch_id=%s\nmode=%s\n' \
  "$project_root" "$workspace_tmp" "$batch_id" "$e11_batch_id" "$mode"
if [[ "$mode" == "dry-run" ]]; then
  printf 'run_dir=%s\nsource_map=%s.yaml\nprotocol=%s\n' "$formal_run" "$source_map_root" "$protocol"
  printf 'Dry run: no build, Gazebo, move_base, scenarios, or files created.\n'
  exit 0
fi

[[ -f /opt/ros/noetic/setup.bash ]] || { printf 'ERROR: ROS Noetic setup is missing\n' >&2; exit 64; }
[[ -f "$source_map_root.yaml" && -f "$source_map_root.pgm" ]] || {
  printf 'ERROR: E11 map is missing: %s.{yaml,pgm}\n' "$source_map_root" >&2
  exit 64
}
[[ -f "$protocol" ]] || { printf 'ERROR: E13 protocol is missing: %s\n' "$protocol" >&2; exit 64; }
source /opt/ros/noetic/setup.bash
export PATH="/opt/ros/noetic/bin:/usr/bin:/bin:/usr/sbin:/sbin"
export ROS_PACKAGE_PATH="$project_root/ros_ws/src:${ROS_PACKAGE_PATH:-}"
for command in catkin_make roslaunch rosdep; do
  command -v "$command" >/dev/null || { printf 'ERROR: %s is required\n' "$command" >&2; exit 64; }
done
for package in amcl map_server move_base move_base_msgs global_planner dwa_local_planner costmap_2d; do
  rospack find "$package" >/dev/null 2>&1 || { printf 'ERROR: ROS package is missing: %s\n' "$package" >&2; exit 64; }
done
[[ -x "$ros_python" ]] || { printf 'ERROR: ROS Python not found: %s\n' "$ros_python" >&2; exit 64; }

if [[ "$mode" == "formal" ]]; then
  [[ -z "$(git -C "$project_root" status --porcelain)" ]] || { printf 'ERROR: project worktree must be clean\n' >&2; exit 64; }
  [[ ! -e "$formal_run" ]] || { printf 'ERROR: refusing to overwrite E13 run: %s\n' "$formal_run" >&2; exit 64; }
  run_dir="$formal_run"
  runtime_tmp="$workspace_tmp/e13-formal-$batch_id"
  [[ ! -e "$runtime_tmp" ]] || { printf 'ERROR: refusing to overwrite E13 temporary runtime: %s\n' "$runtime_tmp" >&2; exit 64; }
else
  mkdir -p "$workspace_tmp"
  run_dir="$(mktemp -d "$workspace_tmp/e13-debug.XXXXXX")"
  runtime_tmp="$run_dir/runtime"
fi

evidence="$run_dir/evidence"
map_dir="$evidence/maps"
planner_dir="$evidence/planner-configs"
catkin_base="$runtime_tmp/catkin"
catkin_build="$runtime_tmp/catkin-build"
catkin_devel="$runtime_tmp/catkin-devel"
ros_home="$runtime_tmp/ros-home"
ros_log_dir="$runtime_tmp/ros-log"
gazebo_log_path="$runtime_tmp/gazebo-log"
mkdir -p "$evidence" "$map_dir" "$planner_dir" "$catkin_base" "$ros_home" "$ros_log_dir" "$gazebo_log_path"
cp "$protocol" "$evidence/obstacle_scenarios.yaml"
cp "$source_map_root.yaml" "$map_dir/e11_m0.yaml"
cp "$source_map_root.pgm" "$map_dir/e11_m0.pgm"
sed -i 's#^image:.*#image: e11_m0.pgm#' "$map_dir/e11_m0.yaml"
cp "$project_root/ros_ws/src/qrs_patrol_navigation/config/experiments/dwa_local_planner.yaml" "$planner_dir/"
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
export ROS_MASTER_URI="http://127.0.0.1:11327"
export GAZEBO_MASTER_URI="http://127.0.0.1:11357"
export ROS_IP="127.0.0.1"
export PYTHONPYCACHEPREFIX="$runtime_tmp/pycache"
export PYTHONPATH="$project_root/src:${PYTHONPATH:-}"

{
  printf 'experiment_id=P01-E13-M0\nmode=%s\nproject_commit=%s\n' "$mode" "$(git -C "$project_root" rev-parse HEAD)"
  printf 'ros_distribution=%s\n' "$(rosversion -d)"
  printf 'gazebo_version=%s\n' "$(gzserver --version 2>&1 | sed -n '1p')"
  printf 'move_base_version=%s\n' "$(dpkg-query -W -f='${Version}' ros-noetic-move-base)"
  printf 'protocol_sha256=%s\n' "$(sha256sum "$protocol" | cut -d' ' -f1)"
  printf 'robot_model=ANYmal C from legged_gym revision 8fa29acc6fd1910c3d9659eef6310bdd301cde0a\n'
  printf 'capability_boundary=E13 M0 uses AMCL plus the E11 kinematic motion adapter; legged dynamics and PPO-Gazebo control are not claimed.\n'
} >"$evidence/experiment-metadata.txt"

rosdep check --from-paths "$project_root/ros_ws/src" --ignore-src >"$evidence/rosdep-check.log" 2>&1
printf '0\n' >"$evidence/rosdep-check.status"
catkin_make -C "$catkin_base" --source "$project_root/ros_ws/src" --build "$catkin_build" \
  --no-color -DPYTHON_EXECUTABLE="$ros_python" -DCATKIN_DEVEL_PREFIX="$catkin_devel" \
  >"$evidence/catkin-build.log" 2>&1
printf '0\n' >"$evidence/catkin-build.status"
source "$catkin_devel/setup.bash"

results="$evidence/obstacle-results.json"
launch_pid=""
cleanup() {
  if [[ -n "$launch_pid" ]] && kill -0 "$launch_pid" 2>/dev/null; then
    kill -INT "$launch_pid" 2>/dev/null || true
    wait "$launch_pid" 2>/dev/null || true
  fi
}
trap cleanup EXIT INT TERM

roslaunch qrs_patrol_navigation obstacle_validation.launch \
  map_file:="$map_dir/e11_m0.yaml" protocol:="$protocol" results_file:="$results" \
  gui:=false rviz:=false >"$evidence/e13-roslaunch.log" 2>&1 &
launch_pid=$!
ready=0
for _ in $(seq 1 90); do
  kill -0 "$launch_pid" 2>/dev/null || break
  if rosservice list 2>/dev/null | grep -qx '/move_base/clear_costmaps' && \
     rostopic list 2>/dev/null | grep -qx '/p01/e13/state'; then
    ready=1
    break
  fi
  sleep 1
done
if ((ready != 1)); then
  tail -n 200 "$evidence/e13-roslaunch.log" >&2
  printf '1\n' >"$evidence/e13-roslaunch.status"
  exit 1
fi

finished=0
for _ in $(seq 1 420); do
  kill -0 "$launch_pid" 2>/dev/null || break
  if [[ -f "$results" ]]; then finished=1; break; fi
  sleep 1
done
if ((finished != 1)); then
  tail -n 240 "$evidence/e13-roslaunch.log" >&2
  printf '1\n' >"$evidence/e13-roslaunch.status"
  exit 1
fi
rosnode list >"$evidence/rosnode-list.txt"
rostopic list >"$evidence/rostopic-list.txt"
"$ros_python" -c 'import json,sys; p=json.load(open(sys.argv[1])); assert p["experiment_id"] == "P01-E13-M0" and len(p["episodes"]) == 10; print("FINISHED")' \
  "$results" >"$evidence/final-state.txt"
rosparam get /move_base >"$evidence/move-base-parameters.yaml"

"$ros_python" -m qrs_patrol.navigation.validation.obstacles \
  --protocol "$protocol" --results "$results" --output "$evidence/obstacle-audit.json" \
  >"$evidence/obstacle-audit.log" 2>&1
printf '0\n' >"$evidence/obstacle-audit.status"

kill -INT "$launch_pid" 2>/dev/null || true
wait "$launch_pid" 2>/dev/null || true
launch_pid=""
printf '0\n' >"$evidence/e13-roslaunch.status"
trap - EXIT INT TERM
printf 'DONE E13 M0 run=%s\n' "$run_dir"
