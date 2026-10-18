#!/usr/bin/env bash
set -euo pipefail

script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
project_root="${PROJECT_ROOT:-$(cd "$script_dir/../.." && pwd)}"
workspace_root="${WORKSPACE_ROOT:-$(cd "$project_root/../.." && pwd)}"
workspace_tmp="${WORKSPACE_TMP:-$workspace_root/tmp}"
batch_id="${BATCH_ID:-$(date +%Y%m%d)}"
ros_python="${ROS_PYTHON:-/usr/bin/python3}"
policy_root="${POLICY_ROOT:-$project_root/runs/P01/e15_policy/20261015-r2/artifact}"
actuator_model="${ACTUATOR_MODEL:-$workspace_root/legged_gym/resources/actuator_nets/anydrive_v3_lstm.pt}"
mode="formal"
debug_scenario=""

usage() {
  printf '%s\n' \
    'Usage: p01_e15_validate_policy_integration.sh [--dry-run|--debug|--debug-scenario NAME]' \
    '' \
    'Verify the frozen E08 policy and run six independent E15 Gazebo probes.' \
    'All catkin, ROS, Gazebo, and Python intermediate files stay under WORKSPACE_TMP.' \
    '' \
    'Environment: BATCH_ID, WORKSPACE_TMP, ROS_PYTHON, POLICY_ROOT, ACTUATOR_MODEL'
}

case "${1:-}" in
  -h|--help) usage; exit 0 ;;
  --dry-run) mode="dry-run" ;;
  --debug) mode="debug" ;;
  --debug-scenario)
    mode="debug"
    debug_scenario="${2:-}"
    case "$debug_scenario" in
      suspended|stand|forward|reverse|lateral|yaw) ;;
      *) printf 'ERROR: invalid E15 debug scenario: %s\n' "$debug_scenario" >&2; exit 64 ;;
    esac
    ;;
  "") ;;
  *) printf 'ERROR: unknown argument: %s\n' "$1" >&2; exit 64 ;;
esac
[[ "$batch_id" =~ ^[0-9]{8}(-r[0-9]+)?$ ]] || { printf 'ERROR: BATCH_ID must use YYYYMMDD or YYYYMMDD-rN\n' >&2; exit 64; }

config="$project_root/configs/runtime/locomotion.yaml"
policy="$policy_root/policy.pt"
manifest="$policy_root/manifest.json"
samples="$policy_root/fixed_samples.json"
formal_run="$project_root/runs/P01/e15_policy_integration/$batch_id"
printf 'project_root=%s\nworkspace_tmp=%s\nbatch_id=%s\nmode=%s\n' \
  "$project_root" "$workspace_tmp" "$batch_id" "$mode"
if [[ "$mode" == "dry-run" ]]; then
  printf 'run_dir=%s\npolicy=%s\nactuator_model=%s\n' "$formal_run" "$policy" "$actuator_model"
  printf 'scenarios=suspended stand forward reverse lateral yaw\n'
  printf 'Dry run: no build, policy inference, Gazebo process, or files created.\n'
  exit 0
fi

[[ -f /opt/ros/noetic/setup.bash ]] || { printf 'ERROR: ROS Noetic setup is missing\n' >&2; exit 64; }
for path in "$config" "$policy" "$manifest" "$samples" "$actuator_model"; do
  [[ -f "$path" ]] || { printf 'ERROR: required E15 input is missing: %s\n' "$path" >&2; exit 64; }
done
source /opt/ros/noetic/setup.bash
export PATH="/opt/ros/noetic/bin:/usr/bin:/bin:/usr/sbin:/sbin"
export ROS_PACKAGE_PATH="$project_root/ros_ws/src:${ROS_PACKAGE_PATH:-}"
for command in catkin_make roslaunch rosdep rospack rosrun rostopic; do
  command -v "$command" >/dev/null || { printf 'ERROR: %s is required\n' "$command" >&2; exit 64; }
done
for package in gazebo_ros gazebo_msgs controller_manager position_controllers; do
  rospack find "$package" >/dev/null 2>&1 || { printf 'ERROR: ROS package is missing: %s\n' "$package" >&2; exit 64; }
done
[[ -x "$ros_python" ]] || { printf 'ERROR: ROS Python not found: %s\n' "$ros_python" >&2; exit 64; }

if [[ "$mode" == "formal" ]]; then
  [[ -z "$(git -C "$project_root" status --porcelain)" ]] || { printf 'ERROR: project worktree must be clean\n' >&2; exit 64; }
  [[ ! -e "$formal_run" ]] || { printf 'ERROR: refusing to overwrite E15 run: %s\n' "$formal_run" >&2; exit 64; }
  run_dir="$formal_run"
  runtime_tmp="$workspace_tmp/e15-formal-$batch_id"
  [[ ! -e "$runtime_tmp" ]] || { printf 'ERROR: refusing to overwrite E15 temporary runtime: %s\n' "$runtime_tmp" >&2; exit 64; }
else
  mkdir -p "$workspace_tmp"
  run_dir="$(mktemp -d "$workspace_tmp/e15-debug.XXXXXX")"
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
cp "$config" "$evidence/e15_locomotion.yaml"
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
export ROS_IP="127.0.0.1"
export PYTHONPYCACHEPREFIX="$runtime_tmp/pycache"
export PYTHONPATH="$project_root/src:${PYTHONPATH:-}"

{
  printf 'experiment_id=P01-E15-M0\nmode=%s\nproject_commit=%s\n' "$mode" "$(git -C "$project_root" rev-parse HEAD)"
  printf 'ros_distribution=%s\n' "$(rosversion -d)"
  printf 'gazebo_version=%s\n' "$(gzserver --version 2>&1 | sed -n '1p')"
  printf 'python_version=%s\n' "$($ros_python --version 2>&1)"
  printf 'torch_version=%s\n' "$($ros_python -c 'import torch; print(torch.__version__)')"
  printf 'policy_sha256=%s\n' "$(sha256sum "$policy" | cut -d' ' -f1)"
  printf 'actuator_sha256=%s\n' "$(sha256sum "$actuator_model" | cut -d' ' -f1)"
  printf 'robot_model=ANYmal C from legged_gym revision 8fa29acc6fd1910c3d9659eef6310bdd301cde0a\n'
  printf 'capability_boundary=Gazebo truth is consumed only by the independent probe, never by the locomotion policy node.\n'
} >"$evidence/experiment-metadata.txt"

rosdep check --from-paths "$project_root/ros_ws/src" --ignore-src >"$evidence/rosdep-check.log" 2>&1
printf '0\n' >"$evidence/rosdep-check.status"
catkin_make -C "$catkin_base" --source "$project_root/ros_ws/src" --build "$catkin_build" \
  --no-color -DPYTHON_EXECUTABLE="$ros_python" -DCATKIN_DEVEL_PREFIX="$catkin_devel" \
  >"$evidence/catkin-build.log" 2>&1
printf '0\n' >"$evidence/catkin-build.status"
source "$catkin_devel/setup.bash"

CUDA_VISIBLE_DEVICES= "$ros_python" -m qrs_patrol.locomotion.inference \
  --model "$policy" --manifest "$manifest" --samples "$samples" \
  --output "$evidence/offline-policy-inference.json" --warmup 100 --iterations 1000 --threads 1 \
  >"$evidence/offline-policy-inference.log" 2>&1
printf '0\n' >"$evidence/offline-policy-inference.status"

launch_pid=""
stop_launch() {
  if [[ -z "$launch_pid" ]] || ! kill -0 "$launch_pid" 2>/dev/null; then
    launch_pid=""
    return
  fi
  kill -INT "$launch_pid" 2>/dev/null || true
  for _ in $(seq 1 50); do
    kill -0 "$launch_pid" 2>/dev/null || break
    sleep 0.2
  done
  if kill -0 "$launch_pid" 2>/dev/null; then
    kill -TERM "$launch_pid" 2>/dev/null || true
  fi
  wait "$launch_pid" 2>/dev/null || true
  launch_pid=""
}
trap stop_launch EXIT INT TERM

scenarios=(suspended stand forward reverse lateral yaw)
if [[ -n "$debug_scenario" ]]; then
  scenarios=("$debug_scenario")
fi
for scenario in "${scenarios[@]}"; do
  ros_port="$($ros_python -c 'import socket; s=socket.socket(); s.bind(("127.0.0.1", 0)); print(s.getsockname()[1]); s.close()')"
  gazebo_port="$($ros_python -c 'import socket; s=socket.socket(); s.bind(("127.0.0.1", 0)); print(s.getsockname()[1]); s.close()')"
  while [[ "$gazebo_port" == "$ros_port" ]]; do
    gazebo_port="$($ros_python -c 'import socket; s=socket.socket(); s.bind(("127.0.0.1", 0)); print(s.getsockname()[1]); s.close()')"
  done
  export ROS_MASTER_URI="http://127.0.0.1:$ros_port"
  export GAZEBO_MASTER_URI="http://127.0.0.1:$gazebo_port"
  world="$project_root/ros_ws/src/qrs_patrol_bringup/worlds/flat.world"
  if [[ "$scenario" == "suspended" ]]; then
    world="$project_root/ros_ws/src/qrs_patrol_bringup/worlds/experiments/e15_suspended.world"
  fi
  roslaunch qrs_patrol_control locomotion.launch \
    policy:="$policy" manifest:="$manifest" actuator_model:="$actuator_model" \
    config:="$config" world_name:="$world" gui:=false \
    >"$evidence/$scenario-roslaunch.log" 2>&1 &
  launch_pid=$!
  ready=0
  for _ in $(seq 1 90); do
    kill -0 "$launch_pid" 2>/dev/null || break
    if rostopic list 2>/dev/null | grep -qx '/p01/locomotion/status' && \
       rostopic list 2>/dev/null | grep -qx '/gazebo/model_states'; then
      ready=1
      break
    fi
    sleep 1
  done
  if ((ready != 1)); then
    tail -n 200 "$evidence/$scenario-roslaunch.log" >&2
    printf '1\n' >"$evidence/$scenario.status"
    exit 1
  fi
  rostopic list >"$evidence/$scenario-topics.txt"
  if rosrun qrs_patrol_control e15_locomotion_probe.py \
      --scenario "$scenario" --config "$config" --output "$evidence/$scenario.json" \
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
  "$ros_python" -m qrs_patrol.locomotion.validation \
    --config "$config" --offline "$evidence/offline-policy-inference.json" \
    --results "$evidence/suspended.json" "$evidence/stand.json" \
      "$evidence/forward.json" "$evidence/reverse.json" "$evidence/lateral.json" "$evidence/yaw.json" \
    --output "$evidence/locomotion-audit.json" >"$evidence/locomotion-audit.log" 2>&1
  printf '0\n' >"$evidence/locomotion-audit.status"
fi
trap - EXIT INT TERM
printf 'DONE E15 M0 run=%s\n' "$run_dir"
