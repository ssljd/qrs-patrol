#!/usr/bin/env bash
set -euo pipefail

script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
project_root="${PROJECT_ROOT:-$(cd "$script_dir/../.." && pwd)}"
workspace_root="${WORKSPACE_ROOT:-$(cd "$project_root/../.." && pwd)}"
workspace_tmp="${WORKSPACE_TMP:-$workspace_root/tmp}"
batch_id="${BATCH_ID:-$(date +%Y%m%d)}"
m0_batch_id="${M0_BATCH_ID:-20261015-r2}"
ros_python="${ROS_PYTHON:-/usr/bin/python3}"
policy_root="${POLICY_ROOT:-$project_root/runs/P01/e15_policy/20261015-r2/artifact}"
actuator_model="${ACTUATOR_MODEL:-$workspace_root/legged_gym/resources/actuator_nets/anydrive_v3_lstm.pt}"
mode="formal"
debug_scenario=""

usage() {
  printf '%s\n' \
    'Usage: p01_e15_validate_terrain.sh [--dry-run|--debug|--debug-scenario NAME]' \
    '' \
    'Run independent slope, stairs, and low-friction Gazebo trials for E15 M1.' \
    'All build/runtime intermediates stay beneath WORKSPACE_TMP.' \
    '' \
    'Environment: BATCH_ID, M0_BATCH_ID, WORKSPACE_TMP, ROS_PYTHON, POLICY_ROOT, ACTUATOR_MODEL'
}

case "${1:-}" in
  -h|--help) usage; exit 0 ;;
  --dry-run) mode="dry-run" ;;
  --debug) mode="debug" ;;
  --debug-scenario)
    mode="debug"
    debug_scenario="${2:-}"
    case "$debug_scenario" in
      slope|stairs|low_friction) ;;
      *) printf 'ERROR: invalid terrain scenario: %s\n' "$debug_scenario" >&2; exit 64 ;;
    esac
    ;;
  "") ;;
  *) printf 'ERROR: unknown argument: %s\n' "$1" >&2; exit 64 ;;
esac
[[ "$batch_id" =~ ^[0-9]{8}(-r[0-9]+)?$ ]] || { printf 'ERROR: BATCH_ID must use YYYYMMDD or YYYYMMDD-rN\n' >&2; exit 64; }
[[ "$m0_batch_id" =~ ^[0-9]{8}(-r[0-9]+)?$ ]] || { printf 'ERROR: M0_BATCH_ID must use YYYYMMDD or YYYYMMDD-rN\n' >&2; exit 64; }

protocol="$project_root/configs/e15_terrain.yaml"
policy_config="$project_root/configs/e15_locomotion.yaml"
policy="$policy_root/policy.pt"
manifest="$policy_root/manifest.json"
m0_audit="$project_root/runs/P01/e15_policy_integration/$m0_batch_id/evidence/locomotion-audit.json"
formal_run="$project_root/runs/P01/e15_terrain/$batch_id"
printf 'project_root=%s\nworkspace_tmp=%s\nbatch_id=%s\nm0_batch_id=%s\nmode=%s\n' \
  "$project_root" "$workspace_tmp" "$batch_id" "$m0_batch_id" "$mode"
if [[ "$mode" == "dry-run" ]]; then
  printf 'run_dir=%s\nprotocol=%s\nscenarios=slope stairs low_friction\n' "$formal_run" "$protocol"
  printf 'Dry run: no build, Gazebo process, or files created.\n'
  exit 0
fi

for path in "$protocol" "$policy_config" "$policy" "$manifest" "$actuator_model" "$m0_audit"; do
  [[ -f "$path" ]] || { printf 'ERROR: required terrain input is missing: %s\n' "$path" >&2; exit 64; }
done
"$ros_python" -c 'import json,sys; d=json.load(open(sys.argv[1])); assert d["status"] == "passed" and not d["failed_checks"]' "$m0_audit" || {
  printf 'ERROR: E15 M0 prerequisite did not pass: %s\n' "$m0_audit" >&2; exit 64;
}
[[ -f /opt/ros/noetic/setup.bash ]] || { printf 'ERROR: ROS Noetic setup is missing\n' >&2; exit 64; }
source /opt/ros/noetic/setup.bash
export PATH="/opt/ros/noetic/bin:/usr/bin:/bin:/usr/sbin:/sbin"
export ROS_PACKAGE_PATH="$project_root/ros_ws/src:${ROS_PACKAGE_PATH:-}"
for command in catkin_make roslaunch rosdep rospack rosrun rostopic; do
  command -v "$command" >/dev/null || { printf 'ERROR: %s is required\n' "$command" >&2; exit 64; }
done

if [[ "$mode" == "formal" ]]; then
  [[ -z "$(git -C "$project_root" status --porcelain)" ]] || { printf 'ERROR: project worktree must be clean\n' >&2; exit 64; }
  [[ ! -e "$formal_run" ]] || { printf 'ERROR: refusing to overwrite E15 terrain run: %s\n' "$formal_run" >&2; exit 64; }
  run_dir="$formal_run"
  runtime_tmp="$workspace_tmp/e15-terrain-formal-$batch_id"
  [[ ! -e "$runtime_tmp" ]] || { printf 'ERROR: refusing to overwrite terrain runtime: %s\n' "$runtime_tmp" >&2; exit 64; }
else
  mkdir -p "$workspace_tmp"
  run_dir="$(mktemp -d "$workspace_tmp/e15-terrain-debug.XXXXXX")"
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
cp "$protocol" "$evidence/e15_terrain.yaml"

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
export ROS_IP="127.0.0.1"
export PYTHONPYCACHEPREFIX="$runtime_tmp/pycache"
export PYTHONPATH="$project_root/src:${PYTHONPATH:-}"

{
  printf 'experiment_id=P01-E15-M1-TERRAIN\nmode=%s\nproject_commit=%s\n' "$mode" "$(git -C "$project_root" rev-parse HEAD)"
  printf 'm0_batch_id=%s\nros_distribution=%s\n' "$m0_batch_id" "$(rosversion -d)"
  printf 'gazebo_version=%s\n' "$(gzserver --version 2>&1 | sed -n '1p')"
  printf 'policy_sha256=%s\n' "$(sha256sum "$policy" | cut -d' ' -f1)"
  printf 'protocol_sha256=%s\n' "$(sha256sum "$protocol" | cut -d' ' -f1)"
  printf 'capability_boundary=Gazebo truth is consumed only by the independent terrain probe.\n'
} >"$evidence/experiment-metadata.txt"

rosdep check --from-paths "$project_root/ros_ws/src" --ignore-src >"$evidence/rosdep-check.log" 2>&1
printf '0\n' >"$evidence/rosdep-check.status"
catkin_make -C "$catkin_base" --source "$project_root/ros_ws/src" --build "$catkin_build" \
  --no-color -DPYTHON_EXECUTABLE="$ros_python" -DCATKIN_DEVEL_PREFIX="$catkin_devel" \
  >"$evidence/catkin-build.log" 2>&1
printf '0\n' >"$evidence/catkin-build.status"
source "$catkin_devel/setup.bash"

lower_level_controller="$("$ros_python" -c 'import sys,yaml; print(yaml.safe_load(open(sys.argv[1]))["lower_level_controller"])' "$protocol")"
if [[ "$lower_level_controller" == "position" ]]; then
  controller_config="$project_root/ros_ws/src/qrs_patrol_control/config/e15_position_controllers.yaml"
  controller_names="joint_state_controller LF_HAA_position_controller LF_HFE_position_controller LF_KFE_position_controller LH_HAA_position_controller LH_HFE_position_controller LH_KFE_position_controller RF_HAA_position_controller RF_HFE_position_controller RF_KFE_position_controller RH_HAA_position_controller RH_HFE_position_controller RH_KFE_position_controller"
else
  controller_config="$project_root/ros_ws/src/qrs_patrol_control/config/e15_effort_controllers.yaml"
  controller_names="joint_state_controller LF_HAA_effort_controller LF_HFE_effort_controller LF_KFE_effort_controller LH_HAA_effort_controller LH_HFE_effort_controller LH_KFE_effort_controller RF_HAA_effort_controller RF_HFE_effort_controller RF_KFE_effort_controller RH_HAA_effort_controller RH_HFE_effort_controller RH_KFE_effort_controller"
fi

launch_pid=""
stop_launch() {
  if [[ -z "$launch_pid" ]] || ! kill -0 "$launch_pid" 2>/dev/null; then launch_pid=""; return; fi
  kill -INT "$launch_pid" 2>/dev/null || true
  for _ in $(seq 1 50); do kill -0 "$launch_pid" 2>/dev/null || break; sleep 0.2; done
  if kill -0 "$launch_pid" 2>/dev/null; then kill -TERM "$launch_pid" 2>/dev/null || true; fi
  wait "$launch_pid" 2>/dev/null || true
  launch_pid=""
}
trap stop_launch EXIT INT TERM

scenarios=(slope stairs low_friction)
if [[ -n "$debug_scenario" ]]; then scenarios=("$debug_scenario"); fi
for scenario in "${scenarios[@]}"; do
  read -r world_rel spawn_x spawn_y spawn_z spawn_roll spawn_pitch spawn_yaw < <(
    "$ros_python" -c 'import sys,yaml; d=yaml.safe_load(open(sys.argv[1]))["scenarios"][sys.argv[2]]; print(d["world"], *d["spawn"])' "$protocol" "$scenario"
  )
  world="$project_root/$world_rel"
  [[ -f "$world" ]] || { printf 'ERROR: terrain world missing: %s\n' "$world" >&2; exit 64; }
  ros_port="$($ros_python -c 'import socket; s=socket.socket(); s.bind(("127.0.0.1",0)); print(s.getsockname()[1]); s.close()')"
  gazebo_port="$($ros_python -c 'import socket; s=socket.socket(); s.bind(("127.0.0.1",0)); print(s.getsockname()[1]); s.close()')"
  export ROS_MASTER_URI="http://127.0.0.1:$ros_port"
  export GAZEBO_MASTER_URI="http://127.0.0.1:$gazebo_port"
  roslaunch qrs_patrol_control e15_locomotion_policy.launch \
    policy:="$policy" manifest:="$manifest" actuator_model:="$actuator_model" \
    config:="$policy_config" world_name:="$world" gui:=false \
    lower_level_controller:="$lower_level_controller" \
    controller_config:="$controller_config" controller_names:="$controller_names" \
    spawn_x:="$spawn_x" spawn_y:="$spawn_y" spawn_z:="$spawn_z" \
    spawn_roll:="$spawn_roll" spawn_pitch:="$spawn_pitch" spawn_yaw:="$spawn_yaw" \
    >"$evidence/$scenario-roslaunch.log" 2>&1 &
  launch_pid=$!
  ready=0
  for _ in $(seq 1 90); do
    kill -0 "$launch_pid" 2>/dev/null || break
    if rostopic list 2>/dev/null | grep -qx '/p01/locomotion/status' && rostopic list 2>/dev/null | grep -qx '/gazebo/model_states'; then ready=1; break; fi
    sleep 1
  done
  if ((ready != 1)); then
    tail -n 200 "$evidence/$scenario-roslaunch.log" >&2
    printf '1\n' >"$evidence/$scenario.status"
    exit 1
  fi
  rostopic list >"$evidence/$scenario-topics.txt"
  if rosrun qrs_patrol_control e15_terrain_probe.py --scenario "$scenario" \
      --protocol "$protocol" --output "$evidence/$scenario.json" \
      >"$evidence/$scenario-probe.log" 2>&1; then
    printf '0\n' >"$evidence/$scenario.status"
  else
    tail -n 200 "$evidence/$scenario-probe.log" >&2
    printf '1\n' >"$evidence/$scenario.status"
    exit 1
  fi
  stop_launch
done

if [[ -z "$debug_scenario" ]]; then
  if "$ros_python" -m qrs_patrol.terrain_validation --project-root "$project_root" \
      --protocol "$protocol" --results "$evidence/slope.json" "$evidence/stairs.json" \
      "$evidence/low_friction.json" --output "$evidence/terrain-audit.json" \
      >"$evidence/terrain-audit.log" 2>&1; then
    printf '0\n' >"$evidence/terrain-audit.status"
  else
    printf '1\n' >"$evidence/terrain-audit.status"
    cat "$evidence/terrain-audit.log" >&2
    exit 1
  fi
fi
trap - EXIT INT TERM
printf 'DONE E15 terrain run=%s\n' "$run_dir"
