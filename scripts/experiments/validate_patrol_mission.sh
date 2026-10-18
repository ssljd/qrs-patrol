#!/usr/bin/env bash
set -euo pipefail

script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
project_root="${PROJECT_ROOT:-$(cd "$script_dir/../.." && pwd)}"
workspace_root="${WORKSPACE_ROOT:-$(cd "$project_root/../.." && pwd)}"
workspace_tmp="${WORKSPACE_TMP:-$workspace_root/tmp}"
batch_id="${BATCH_ID:-$(date +%Y%m%d)}"
e11_batch_id="${NAVIGATION_BATCH_ID:-$batch_id}"
ros_python="${ROS_PYTHON:-/usr/bin/python3}"
mode="formal"

usage() {
  printf '%s\n' \
    'Usage: validate_patrol_mission.sh [--dry-run|--debug]' \
    '' \
    'Run the E12 fixed-route patrol, pause/resume it, restart ROS, resume from' \
    'the persisted checkpoint, and audit the final waypoint records.' \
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

formal_run="$project_root/runs/P01/e12_patrol/$batch_id"
source_map_root="$project_root/runs/P01/e11_navigation/$e11_batch_id/evidence/maps/e11_m0"
route="$project_root/configs/experiments/warehouse_route.yaml"
printf 'project_root=%s\nworkspace_tmp=%s\nbatch_id=%s\ne11_batch_id=%s\nmode=%s\n' \
  "$project_root" "$workspace_tmp" "$batch_id" "$e11_batch_id" "$mode"
if [[ "$mode" == "dry-run" ]]; then
  printf 'run_dir=%s\nsource_map=%s.yaml\nroute=%s\n' "$formal_run" "$source_map_root" "$route"
  printf 'Dry run: no build, Gazebo, patrol process, checkpoint, or files created.\n'
  exit 0
fi

[[ -f /opt/ros/noetic/setup.bash ]] || { printf 'ERROR: ROS Noetic setup is missing\n' >&2; exit 64; }
[[ -f "$source_map_root.yaml" && -f "$source_map_root.pgm" ]] || {
  printf 'ERROR: E11 map is missing: %s.{yaml,pgm}\n' "$source_map_root" >&2
  exit 64
}
[[ -f "$route" ]] || { printf 'ERROR: E12 route is missing: %s\n' "$route" >&2; exit 64; }
source /opt/ros/noetic/setup.bash
export PATH="/opt/ros/noetic/bin:/usr/bin:/bin:/usr/sbin:/sbin"
export ROS_PACKAGE_PATH="$project_root/ros_ws/src:${ROS_PACKAGE_PATH:-}"
for command in catkin_make roslaunch rosdep check_urdf xacro; do
  command -v "$command" >/dev/null || { printf 'ERROR: %s is required\n' "$command" >&2; exit 64; }
done
for package in map_server amcl; do
  rospack find "$package" >/dev/null 2>&1 || { printf 'ERROR: ROS package is missing: %s\n' "$package" >&2; exit 64; }
done
[[ -x "$ros_python" ]] || { printf 'ERROR: ROS Python not found: %s\n' "$ros_python" >&2; exit 64; }

if [[ "$mode" == "formal" ]]; then
  [[ -z "$(git -C "$project_root" status --porcelain)" ]] || { printf 'ERROR: project worktree must be clean\n' >&2; exit 64; }
  [[ ! -e "$formal_run" ]] || { printf 'ERROR: refusing to overwrite E12 run: %s\n' "$formal_run" >&2; exit 64; }
  run_dir="$formal_run"
  runtime_tmp="$workspace_tmp/e12-formal-$batch_id"
  [[ ! -e "$runtime_tmp" ]] || { printf 'ERROR: refusing to overwrite E12 temporary runtime: %s\n' "$runtime_tmp" >&2; exit 64; }
else
  mkdir -p "$workspace_tmp"
  run_dir="$(mktemp -d "$workspace_tmp/e12-debug.XXXXXX")"
  runtime_tmp="$run_dir/runtime"
fi

evidence="$run_dir/evidence"
map_dir="$evidence/maps"
catkin_base="$runtime_tmp/catkin"
catkin_build="$runtime_tmp/catkin-build"
catkin_devel="$runtime_tmp/catkin-devel"
ros_home="$runtime_tmp/ros-home"
ros_log_dir="$runtime_tmp/ros-log"
gazebo_log_path="$runtime_tmp/gazebo-log"
model_audit="$runtime_tmp/model-audit"
mkdir -p "$evidence" "$map_dir" "$catkin_base" "$ros_home" "$ros_log_dir" "$gazebo_log_path" "$model_audit"
cp "$route" "$evidence/warehouse_route.yaml"
cp "$source_map_root.yaml" "$map_dir/e11_m0.yaml"
cp "$source_map_root.pgm" "$map_dir/e11_m0.pgm"
sed -i 's#^image:.*#image: e11_m0.pgm#' "$map_dir/e11_m0.yaml"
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
export ROS_MASTER_URI="http://127.0.0.1:11323"
export GAZEBO_MASTER_URI="http://127.0.0.1:11353"
export ROS_IP="127.0.0.1"
export PYTHONPYCACHEPREFIX="$runtime_tmp/pycache"
export PYTHONPATH="$project_root/src:${PYTHONPATH:-}"

{
  printf 'experiment_id=P01-E12-M0\nmode=%s\nproject_commit=%s\n' "$mode" "$(git -C "$project_root" rev-parse HEAD)"
  printf 'ros_distribution=%s\n' "$(rosversion -d)"
  printf 'gazebo_version=%s\n' "$(gzserver --version 2>&1 | sed -n '1p')"
  printf 'ros_python=%s\n' "$($ros_python --version 2>&1)"
  printf 'e11_map_sha256=%s\n' "$(sha256sum "$source_map_root.yaml" | cut -d' ' -f1)"
  printf 'route_sha256=%s\n' "$(sha256sum "$route" | cut -d' ' -f1)"
  printf 'robot_model=ANYmal C from legged_gym revision 8fa29acc6fd1910c3d9659eef6310bdd301cde0a\n'
  printf 'robot_asset_license=BSD-3-Clause, Copyright 2020 ANYbotics AG\n'
  printf 'capability_boundary=E12 M0 uses AMCL plus the E11 kinematic motion adapter; E15 PPO-Gazebo control is not claimed.\n'
} >"$evidence/experiment-metadata.txt"

xacro "$project_root/ros_ws/src/qrs_patrol_description/urdf/qrs_anymal_c.urdf.xacro" \
  -o "$model_audit/qrs_anymal_c.urdf" >"$evidence/model-xacro.log" 2>&1
check_urdf "$model_audit/qrs_anymal_c.urdf" >"$evidence/model-check-urdf.log" 2>&1
printf '0\n' >"$evidence/model-audit.status"
printf 'mesh_count=%s\ntransmission_count=%s\n' \
  "$(grep -c '<mesh ' "$model_audit/qrs_anymal_c.urdf")" \
  "$(grep -c '<transmission ' "$model_audit/qrs_anymal_c.urdf")" \
  >"$evidence/model-counts.txt"

rosdep check --from-paths "$project_root/ros_ws/src" --ignore-src >"$evidence/rosdep-check.log" 2>&1
printf '0\n' >"$evidence/rosdep-check.status"
catkin_make -C "$catkin_base" --source "$project_root/ros_ws/src" --build "$catkin_build" \
  --no-color -DPYTHON_EXECUTABLE="$ros_python" -DCATKIN_DEVEL_PREFIX="$catkin_devel" \
  >"$evidence/catkin-build.log" 2>&1
printf '0\n' >"$evidence/catkin-build.status"
source "$catkin_devel/setup.bash"

progress="$evidence/mission-progress.json"
events="$evidence/mission-events.jsonl"
summary="$evidence/mission-summary.json"
launch_pid=""
cleanup() {
  if [[ -n "$launch_pid" ]] && kill -0 "$launch_pid" 2>/dev/null; then
    kill -INT "$launch_pid" 2>/dev/null || true
    wait "$launch_pid" 2>/dev/null || true
  fi
}
trap cleanup EXIT INT TERM

launch_patrol() {
  local start_mode="$1"
  local log_path="$2"
  roslaunch qrs_patrol_navigation kinematic_patrol.launch \
    map_file:="$map_dir/e11_m0.yaml" route:="$route" \
    progress_file:="$progress" event_log:="$events" summary_file:="$summary" \
    start_mode:="$start_mode" gui:=false rviz:=false >"$log_path" 2>&1 &
  launch_pid=$!
}

wait_for_patrol() {
  local ready=0
  for _ in $(seq 1 90); do
    kill -0 "$launch_pid" 2>/dev/null || break
    if rosservice list 2>/dev/null | grep -qx '/p01/patrol/pause' && \
       rostopic list 2>/dev/null | grep -qx '/p01/patrol/state' && \
       rostopic list 2>/dev/null | grep -qx '/amcl_pose'; then
      ready=1
      break
    fi
    sleep 1
  done
  ((ready == 1))
}

checkpoint_index_at_least_one() {
  [[ -f "$progress" ]] || return 1
  "$ros_python" -c 'import json,sys; raise SystemExit(0 if int(json.load(open(sys.argv[1]))["current_index"]) >= 1 else 1)' "$progress"
}

launch_patrol start "$evidence/patrol-first-roslaunch.log"
if ! wait_for_patrol; then
  tail -n 180 "$evidence/patrol-first-roslaunch.log" >&2
  printf '1\n' >"$evidence/patrol-first-roslaunch.status"
  exit 1
fi
sleep 2
rosservice call /p01/patrol/pause >"$evidence/pause-service.txt"
sleep 2
rostopic echo -n 1 /p01/patrol/state >"$evidence/state-while-paused.txt"
grep -q 'PAUSED' "$evidence/state-while-paused.txt"
rosservice call /p01/patrol/resume >"$evidence/resume-service.txt"

checkpoint_ready=0
for _ in $(seq 1 90); do
  kill -0 "$launch_pid" 2>/dev/null || break
  if checkpoint_index_at_least_one; then checkpoint_ready=1; break; fi
  sleep 1
done
if ((checkpoint_ready != 1)); then
  tail -n 180 "$evidence/patrol-first-roslaunch.log" >&2
  printf '1\n' >"$evidence/patrol-first-roslaunch.status"
  exit 1
fi
cp "$progress" "$evidence/checkpoint-before-restart.json"
kill -INT "$launch_pid" 2>/dev/null || true
wait "$launch_pid" 2>/dev/null || true
launch_pid=""
printf '0\n' >"$evidence/patrol-first-roslaunch.status"

launch_patrol resume "$evidence/patrol-resumed-roslaunch.log"
if ! wait_for_patrol; then
  tail -n 180 "$evidence/patrol-resumed-roslaunch.log" >&2
  printf '1\n' >"$evidence/patrol-resumed-roslaunch.status"
  exit 1
fi
mission_done=0
for _ in $(seq 1 240); do
  kill -0 "$launch_pid" 2>/dev/null || break
  if [[ -f "$summary" ]]; then mission_done=1; break; fi
  sleep 1
done
if ((mission_done != 1)); then
  tail -n 220 "$evidence/patrol-resumed-roslaunch.log" >&2
  printf '1\n' >"$evidence/patrol-resumed-roslaunch.status"
  exit 1
fi
rosnode list >"$evidence/rosnode-list.txt"
rostopic list >"$evidence/rostopic-list.txt"
rostopic echo -n 1 /p01/patrol/state >"$evidence/final-state-topic.txt"
grep -q 'FINISHED' "$evidence/final-state-topic.txt"

"$ros_python" -m qrs_patrol.navigation.validation.mission \
  --route "$route" --summary "$summary" --output "$evidence/mission-audit.json" \
  >"$evidence/mission-audit.log" 2>&1
printf '0\n' >"$evidence/mission-audit.status"

kill -INT "$launch_pid" 2>/dev/null || true
wait "$launch_pid" 2>/dev/null || true
launch_pid=""
printf '0\n' >"$evidence/patrol-resumed-roslaunch.status"
trap - EXIT INT TERM
printf 'DONE E12 M0 run=%s\n' "$run_dir"
