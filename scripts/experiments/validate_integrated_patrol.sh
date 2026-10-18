#!/usr/bin/env bash
set -euo pipefail

script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
project_root="${PROJECT_ROOT:-$(cd "$script_dir/../.." && pwd)}"
workspace_root="${WORKSPACE_ROOT:-$(cd "$project_root/../.." && pwd)}"
workspace_tmp="${WORKSPACE_TMP:-$workspace_root/tmp}"
batch_id="${BATCH_ID:-$(date +%Y%m%d)}"
m0_batch_id="${M0_BATCH_ID:-20261015-r5}"
terrain_batch_id="${TERRAIN_BATCH_ID:-20261015-r5}"
ros_python="${ROS_PYTHON:-/usr/bin/python3}"
policy_root="${POLICY_ROOT:-$project_root/runs/P01/e15_policy/20261015-r2/artifact}"
actuator_model="${ACTUATOR_MODEL:-$workspace_root/legged_gym/resources/actuator_nets/anydrive_v3_lstm.pt}"
mode="formal"

case "${1:-}" in
  -h|--help)
    printf '%s\n' \
      'Usage: validate_integrated_patrol.sh [--dry-run|--debug]' \
      '' \
      'Run and audit the four-checkpoint move_base -> PPO patrol.' \
      'Environment: BATCH_ID, M0_BATCH_ID, TERRAIN_BATCH_ID, WORKSPACE_TMP, POLICY_ROOT, ACTUATOR_MODEL, ROUTE'
    exit 0
    ;;
  --dry-run) mode="dry-run" ;;
  --debug) mode="debug" ;;
  "") ;;
  *) printf 'ERROR: unknown argument: %s\n' "$1" >&2; exit 64 ;;
esac
[[ "$batch_id" =~ ^[0-9]{8}(-r[0-9]+)?$ ]] || { printf 'ERROR: invalid BATCH_ID\n' >&2; exit 64; }

route="${ROUTE:-$project_root/ros_ws/src/qrs_patrol_bringup/scenes/industrial/warehouse_park/patrol_route.yaml}"
map_file="$project_root/ros_ws/src/qrs_patrol_bringup/scenes/industrial/warehouse_park/map.yaml"
policy_config="$project_root/configs/runtime/locomotion.yaml"
policy="$policy_root/policy.pt"
manifest="$policy_root/manifest.json"
m0_audit="$project_root/runs/P01/e15_policy_integration/$m0_batch_id/evidence/locomotion-audit.json"
terrain_audit="$project_root/runs/P01/e15_terrain/$terrain_batch_id/evidence/terrain-audit.json"
formal_run="$project_root/runs/P01/e15_patrol/$batch_id"
printf 'project_root=%s\nworkspace_tmp=%s\nbatch_id=%s\nmode=%s\n' \
  "$project_root" "$workspace_tmp" "$batch_id" "$mode"
if [[ "$mode" == "dry-run" ]]; then
  printf 'run_dir=%s\nroute=%s\nmap=%s\n' "$formal_run" "$route" "$map_file"
  printf 'Dry run: no build, ROS, Gazebo, move_base, or files created.\n'
  exit 0
fi

for path in "$route" "$map_file" "$policy_config" "$policy" "$manifest" "$actuator_model" "$m0_audit" "$terrain_audit"; do
  [[ -f "$path" ]] || { printf 'ERROR: required E15 patrol input is missing: %s\n' "$path" >&2; exit 64; }
done
for audit in "$m0_audit" "$terrain_audit"; do
  "$ros_python" -c 'import json,sys; d=json.load(open(sys.argv[1])); assert d["status"] == "passed" and not d["failed_checks"]' "$audit" || {
    printf 'ERROR: prerequisite audit did not pass: %s\n' "$audit" >&2; exit 64;
  }
done
source /opt/ros/noetic/setup.bash
export PATH="/opt/ros/noetic/bin:/usr/bin:/bin:/usr/sbin:/sbin"
export ROS_PACKAGE_PATH="$project_root/ros_ws/src:${ROS_PACKAGE_PATH:-}"
for package in amcl map_server move_base move_base_msgs dwa_local_planner; do
  rospack find "$package" >/dev/null 2>&1 || { printf 'ERROR: ROS package missing: %s\n' "$package" >&2; exit 64; }
done

if [[ "$mode" == "formal" ]]; then
  [[ -z "$(git -C "$project_root" status --porcelain)" ]] || { printf 'ERROR: project worktree must be clean\n' >&2; exit 64; }
  [[ ! -e "$formal_run" ]] || { printf 'ERROR: refusing to overwrite E15 patrol run: %s\n' "$formal_run" >&2; exit 64; }
  run_dir="$formal_run"
  runtime_tmp="$workspace_tmp/e15-patrol-formal-$batch_id"
  [[ ! -e "$runtime_tmp" ]] || { printf 'ERROR: refusing to overwrite patrol runtime: %s\n' "$runtime_tmp" >&2; exit 64; }
else
  mkdir -p "$workspace_tmp"
  run_dir="$(mktemp -d "$workspace_tmp/e15-patrol-debug.XXXXXX")"
  runtime_tmp="$run_dir/runtime"
fi

evidence="$run_dir/evidence"
catkin_base="$runtime_tmp/catkin"
catkin_build="$runtime_tmp/catkin-build"
catkin_devel="$runtime_tmp/catkin-devel"
ros_home="$runtime_tmp/ros-home"
ros_log_dir="$runtime_tmp/ros-log"
gazebo_log_path="$runtime_tmp/gazebo-log"
mkdir -p "$evidence/maps" "$catkin_base" "$ros_home" "$ros_log_dir" "$gazebo_log_path"
cp "$route" "$evidence/e15_patrol_route.yaml"
cp "$map_file" "$evidence/e15_warehouse_map.yaml"
map_image="$(dirname "$map_file")/$("$ros_python" -c 'import sys,yaml; print(yaml.safe_load(open(sys.argv[1]))["image"])' "$map_file")"
map_image="$(realpath "$map_image")"
cp "$map_image" "$evidence/maps/e15_warehouse.pgm"

account_home="$(getent passwd "$(id -u)" | cut -d: -f6)"
mkdir -p "$ros_home/rosdep"
cp -a "$account_home/.ros/rosdep/." "$ros_home/rosdep/"
export ROS_HOME="$ros_home"
export ROS_LOG_DIR="$ros_log_dir"
export GAZEBO_LOG_PATH="$gazebo_log_path"
export GAZEBO_MODEL_DATABASE_URI=""
export ROS_IP="127.0.0.1"
export PYTHONPYCACHEPREFIX="$runtime_tmp/pycache"
export PYTHONPATH="$project_root/src:${PYTHONPATH:-}"
ros_port="$($ros_python -c 'import socket; s=socket.socket(); s.bind(("127.0.0.1",0)); print(s.getsockname()[1]); s.close()')"
gazebo_port="$($ros_python -c 'import socket; s=socket.socket(); s.bind(("127.0.0.1",0)); print(s.getsockname()[1]); s.close()')"
export ROS_MASTER_URI="http://127.0.0.1:$ros_port"
export GAZEBO_MASTER_URI="http://127.0.0.1:$gazebo_port"

rosdep check --from-paths "$project_root/ros_ws/src" --ignore-src >"$evidence/rosdep-check.log" 2>&1
printf '0\n' >"$evidence/rosdep-check.status"
catkin_make -C "$catkin_base" --source "$project_root/ros_ws/src" --build "$catkin_build" \
  --no-color -DPYTHON_EXECUTABLE="$ros_python" -DCATKIN_DEVEL_PREFIX="$catkin_devel" \
  >"$evidence/catkin-build.log" 2>&1
printf '0\n' >"$evidence/catkin-build.status"
source "$catkin_devel/setup.bash"

policy_sha="$(sha256sum "$policy" | cut -d' ' -f1)"
{
  printf 'experiment_id=P01-E15-M2-PATROL\nmode=%s\nproject_commit=%s\n' "$mode" "$(git -C "$project_root" rev-parse HEAD)"
  printf 'm0_batch_id=%s\nterrain_batch_id=%s\npolicy_sha256=%s\n' "$m0_batch_id" "$terrain_batch_id" "$policy_sha"
  printf 'navigation_chain=move_base/DWA -> /p01/cmd_vel_nav -> limiter/deadzone -> PPO -> joint position controllers\n'
  printf 'state_estimation=contact-foot leg odometry + IMU absolute heading; AMCL scan correction\n'
  printf 'capability_boundary=Gazebo model states are consumed only by patrol_probe.py.\n'
} >"$evidence/experiment-metadata.txt"

progress="$evidence/mission-progress.json"
events="$evidence/mission-events.jsonl"
summary="$evidence/mission-summary.json"
probe="$evidence/patrol-probe.json"
launch_pid=""
cleanup() {
  if [[ -n "$launch_pid" ]] && kill -0 "$launch_pid" 2>/dev/null; then
    kill -INT "$launch_pid" 2>/dev/null || true
    for _ in $(seq 1 50); do kill -0 "$launch_pid" 2>/dev/null || break; sleep 0.2; done
    kill -TERM "$launch_pid" 2>/dev/null || true
    wait "$launch_pid" 2>/dev/null || true
  fi
}
trap cleanup EXIT INT TERM

roslaunch qrs_patrol_navigation integrated_patrol.launch \
  policy:="$policy" manifest:="$manifest" actuator_model:="$actuator_model" \
  locomotion_config:="$policy_config" map_file:="$map_file" route:="$route" \
  progress_file:="$progress" event_log:="$events" summary_file:="$summary" \
  gui:=false rviz:=false >"$evidence/integrated-roslaunch.log" 2>&1 &
launch_pid=$!
ready=0
for _ in $(seq 1 120); do
  kill -0 "$launch_pid" 2>/dev/null || break
  if rosservice list 2>/dev/null | grep -qx '/move_base/clear_costmaps' && \
     rostopic list 2>/dev/null | grep -qx '/p01/locomotion/status' && \
     rostopic list 2>/dev/null | grep -qx '/amcl_pose'; then ready=1; break; fi
  sleep 1
done
if ((ready != 1)); then
  tail -n 200 "$evidence/integrated-roslaunch.log" >&2
  printf '1\n' >"$evidence/integrated-roslaunch.status"
  exit 1
fi
rostopic list >"$evidence/rostopic-list.txt"
rosnode list >"$evidence/rosnode-list.txt"
rosnode info /locomotion_policy >"$evidence/locomotion-policy-node.txt"
if sed -n '/Subscriptions:/,/Services:/p' "$evidence/locomotion-policy-node.txt" | grep -q '/gazebo/model_states'; then
  printf 'ERROR: locomotion policy subscribes to Gazebo ground truth\n' >&2
  exit 1
fi

if rosrun qrs_patrol_navigation patrol_probe.py \
    --summary "$summary" --output "$probe" --wall-timeout 900 \
    >"$evidence/patrol-probe.log" 2>&1; then
  printf '0\n' >"$evidence/patrol-probe.status"
else
  tail -n 200 "$evidence/patrol-probe.log" >&2
  printf '1\n' >"$evidence/patrol-probe.status"
  exit 1
fi

if "$ros_python" -m qrs_patrol.navigation.validation.integrated_patrol \
    --route "$route" --summary "$summary" --probe "$probe" \
    --expected-policy-sha256 "$policy_sha" --output "$evidence/patrol-audit.json" \
    >"$evidence/patrol-audit.log" 2>&1; then
  printf '0\n' >"$evidence/patrol-audit.status"
else
  cat "$evidence/patrol-audit.log" >&2
  printf '1\n' >"$evidence/patrol-audit.status"
  exit 1
fi
printf '0\n' >"$evidence/integrated-roslaunch.status"
trap - EXIT INT TERM
cleanup
printf 'DONE E15 patrol run=%s\n' "$run_dir"
