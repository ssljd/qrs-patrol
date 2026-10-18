#!/usr/bin/env bash
set -euo pipefail

script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
project_root="${PROJECT_ROOT:-$(cd "$script_dir/../.." && pwd)}"
workspace_root="${WORKSPACE_ROOT:-$(cd "$project_root/../.." && pwd)}"
workspace_tmp="${WORKSPACE_TMP:-$workspace_root/tmp}"
batch_id="${BATCH_ID:-$(date +%Y%m%d)}"
m0_batch_id="${M0_BATCH_ID:-20261016-r5}"
terrain_batch_id="${TERRAIN_BATCH_ID:-20261016-r5}"
patrol_batch_id="${PATROL_BATCH_ID:-20261016-r6}"
ros_python="${ROS_PYTHON:-/usr/bin/python3}"
mode="formal"
debug_fault=""

case "${1:-}" in
  -h|--help)
    printf '%s\n' \
      'Usage: validate_fault_recovery.sh [--dry-run|--debug|--debug-fault FAULT]' \
      '' \
      'Run eight isolated P01 E16 monitoring, safe-stop, and recovery scenarios.' \
      'Environment: BATCH_ID, M0_BATCH_ID, TERRAIN_BATCH_ID, PATROL_BATCH_ID, WORKSPACE_TMP, ROS_PYTHON'
    exit 0
    ;;
  --dry-run) mode="dry-run" ;;
  --debug) mode="debug" ;;
  --debug-fault)
    mode="debug"
    debug_fault="${2:-}"
    ;;
  "") ;;
  *) printf 'ERROR: unknown argument: %s\n' "$1" >&2; exit 64 ;;
esac

faults=(
  sensor_interruption
  message_delay
  data_freeze
  localization_jump
  road_blockage
  action_delay
  external_push
  inference_stop
)
if [[ -n "$debug_fault" ]]; then
  valid=0
  for fault in "${faults[@]}"; do [[ "$fault" == "$debug_fault" ]] && valid=1; done
  ((valid == 1)) || { printf 'ERROR: invalid E16 debug fault: %s\n' "$debug_fault" >&2; exit 64; }
  faults=("$debug_fault")
fi
[[ "$batch_id" =~ ^[0-9]{8}(-r[0-9]+)?$ ]] || { printf 'ERROR: invalid BATCH_ID\n' >&2; exit 64; }

system_config="$project_root/configs/runtime/system.yaml"
locomotion_config="$project_root/configs/runtime/locomotion.yaml"
map_file="$project_root/ros_ws/src/qrs_patrol_bringup/scenes/industrial/warehouse_park/map.yaml"
route="$project_root/configs/experiments/fault_route.yaml"
world_name="$project_root/ros_ws/src/qrs_patrol_bringup/scenes/industrial/warehouse_park/world.world"
anomaly_config="$project_root/configs/runtime/perception.yaml"
benchmark_config="$project_root/configs/runtime/benchmark.yaml"
policy="$project_root/runs/P01/e15_policy/20261015-r2/artifact/policy.pt"
manifest="$project_root/runs/P01/e15_policy/20261015-r2/artifact/manifest.json"
actuator_model="$workspace_root/legged_gym/resources/actuator_nets/anydrive_v3_lstm.pt"
m0_audit="$project_root/runs/P01/e15_policy_integration/$m0_batch_id/evidence/locomotion-audit.json"
terrain_audit="$project_root/runs/P01/e15_terrain/$terrain_batch_id/evidence/terrain-audit.json"
patrol_audit="$project_root/runs/P01/e15_patrol/$patrol_batch_id/evidence/patrol-audit.json"
formal_run="$project_root/runs/P01/e16_fault_recovery/$batch_id"

printf 'project_root=%s\nworkspace_tmp=%s\nbatch_id=%s\nmode=%s\n' \
  "$project_root" "$workspace_tmp" "$batch_id" "$mode"
if [[ "$mode" == "dry-run" ]]; then
  printf 'run_dir=%s\nsystem_config=%s\nfaults=%s\n' \
    "$formal_run" "$system_config" "${faults[*]}"
  printf 'Dry run: no build, ROS, Gazebo, fault injection, or files created.\n'
  exit 0
fi

for path in "$system_config" "$locomotion_config" "$map_file" "$route" "$world_name" "$anomaly_config" "$benchmark_config" \
  "$policy" "$manifest" "$actuator_model" "$m0_audit" "$terrain_audit" "$patrol_audit"; do
  [[ -f "$path" ]] || { printf 'ERROR: required E16 input is missing: %s\n' "$path" >&2; exit 64; }
done
for audit in "$m0_audit" "$terrain_audit" "$patrol_audit"; do
  "$ros_python" -c 'import json,sys; d=json.load(open(sys.argv[1])); assert d["status"] == "passed" and not d["failed_checks"]' "$audit" || {
    printf 'ERROR: prerequisite audit did not pass: %s\n' "$audit" >&2; exit 64;
  }
done
PYTHONPATH="$project_root/src" "$ros_python" -m qrs_patrol.system.safety \
  --config "$system_config" --project-root "$project_root" >/dev/null

source /opt/ros/noetic/setup.bash
export PATH="/opt/ros/noetic/bin:/usr/bin:/bin:/usr/sbin:/sbin"
export ROS_PACKAGE_PATH="$project_root/ros_ws/src:${ROS_PACKAGE_PATH:-}"
for package in amcl map_server move_base move_base_msgs dwa_local_planner gazebo_msgs; do
  rospack find "$package" >/dev/null 2>&1 || { printf 'ERROR: ROS package missing: %s\n' "$package" >&2; exit 64; }
done

if [[ "$mode" == "formal" ]]; then
  [[ -z "$(git -C "$project_root" status --porcelain)" ]] || { printf 'ERROR: project worktree must be clean\n' >&2; exit 64; }
  [[ ! -e "$formal_run" ]] || { printf 'ERROR: refusing to overwrite E16 run: %s\n' "$formal_run" >&2; exit 64; }
  run_dir="$formal_run"
  runtime_tmp="$workspace_tmp/e16-formal-$batch_id"
  [[ ! -e "$runtime_tmp" ]] || { printf 'ERROR: refusing to overwrite E16 runtime: %s\n' "$runtime_tmp" >&2; exit 64; }
else
  mkdir -p "$workspace_tmp"
  run_dir="$(mktemp -d "$workspace_tmp/e16-debug.XXXXXX")"
  runtime_tmp="$run_dir/runtime"
fi

evidence="$run_dir/evidence"
catkin_base="$runtime_tmp/catkin"
catkin_build="$runtime_tmp/catkin-build"
catkin_devel="$runtime_tmp/catkin-devel"
mkdir -p "$evidence/scenarios" "$catkin_base"
cp "$system_config" "$evidence/p01_system.yaml"
cp "$route" "$evidence/e16_fault_route.yaml"

account_home="$(getent passwd "$(id -u)" | cut -d: -f6)"
rosdep_home="$runtime_tmp/rosdep-home"
mkdir -p "$rosdep_home/rosdep"
cp -a "$account_home/.ros/rosdep/." "$rosdep_home/rosdep/"
export ROS_HOME="$rosdep_home"
export PYTHONPYCACHEPREFIX="$runtime_tmp/pycache"
export PYTHONPATH="$project_root/src:${PYTHONPATH:-}"

rosdep check --from-paths "$project_root/ros_ws/src" --ignore-src >"$evidence/rosdep-check.log" 2>&1
printf '0\n' >"$evidence/rosdep-check.status"
catkin_make -C "$catkin_base" --source "$project_root/ros_ws/src" --build "$catkin_build" \
  --no-color -DPYTHON_EXECUTABLE="$ros_python" -DCATKIN_DEVEL_PREFIX="$catkin_devel" \
  >"$evidence/catkin-build.log" 2>&1
printf '0\n' >"$evidence/catkin-build.status"
source "$catkin_devel/setup.bash"

config_sha="$($ros_python -m qrs_patrol.system.safety --config "$system_config" --project-root "$project_root" | \
  "$ros_python" -c 'import json,sys; print(json.load(sys.stdin)["config_sha256"])')"
{
  printf 'experiment_id=P01-E16\nmode=%s\nproject_commit=%s\n' "$mode" "$(git -C "$project_root" rev-parse HEAD)"
  printf 'config_sha256=%s\nm0_batch_id=%s\nterrain_batch_id=%s\npatrol_batch_id=%s\n' \
    "$config_sha" "$m0_batch_id" "$terrain_batch_id" "$patrol_batch_id"
  printf 'fault_isolation=one fresh ROS master and Gazebo instance per scenario\n'
  printf 'truth_boundary=health supervisor consumes guarded operational topics and TF; Gazebo truth is not a health input\n'
} >"$evidence/experiment-metadata.txt"

launch_pid=""
cleanup_launch() {
  if [[ -n "$launch_pid" ]] && kill -0 "$launch_pid" 2>/dev/null; then
    kill -INT "$launch_pid" 2>/dev/null || true
    for _ in $(seq 1 60); do kill -0 "$launch_pid" 2>/dev/null || break; sleep 0.2; done
    kill -TERM "$launch_pid" 2>/dev/null || true
    wait "$launch_pid" 2>/dev/null || true
  fi
  launch_pid=""
}
trap cleanup_launch EXIT INT TERM

for fault in "${faults[@]}"; do
  scenario_evidence="$evidence/scenarios/$fault"
  scenario_runtime="$runtime_tmp/scenarios/$fault"
  mkdir -p "$scenario_evidence" "$scenario_runtime/ros-home" "$scenario_runtime/ros-log" "$scenario_runtime/gazebo-log"
  export ROS_HOME="$scenario_runtime/ros-home"
  export ROS_LOG_DIR="$scenario_runtime/ros-log"
  export GAZEBO_LOG_PATH="$scenario_runtime/gazebo-log"
  export GAZEBO_MODEL_DATABASE_URI=""
  export ROS_IP="127.0.0.1"
  export PYTHONPYCACHEPREFIX="$scenario_runtime/pycache"
  ros_port="$($ros_python -c 'import socket; s=socket.socket(); s.bind(("127.0.0.1",0)); print(s.getsockname()[1]); s.close()')"
  gazebo_port="$($ros_python -c 'import socket; s=socket.socket(); s.bind(("127.0.0.1",0)); print(s.getsockname()[1]); s.close()')"
  export ROS_MASTER_URI="http://127.0.0.1:$ros_port"
  export GAZEBO_MASTER_URI="http://127.0.0.1:$gazebo_port"
  mission_enabled=false
  if [[ "$fault" == "road_blockage" || "$fault" == "action_delay" ]]; then mission_enabled=true; fi

  roslaunch qrs_patrol_system system.launch \
    system_config:="$system_config" policy:="$policy" manifest:="$manifest" \
    actuator_model:="$actuator_model" locomotion_config:="$locomotion_config" \
    map_file:="$map_file" route:="$route" world_name:="$world_name" anomaly_config:="$anomaly_config" \
    benchmark_config:="$benchmark_config" benchmark_enabled:=false \
    output_dir:="$scenario_evidence" gui:=false rviz:=false \
    mission_enabled:="$mission_enabled" perception_enabled:=true allow_fault_injection:=true \
    >"$scenario_evidence/roslaunch.log" 2>&1 &
  launch_pid=$!
  ready=0
  for _ in $(seq 1 120); do
    kill -0 "$launch_pid" 2>/dev/null || break
    if rosservice list 2>/dev/null | grep -qx '/p01/system/recover' && \
       rostopic list 2>/dev/null | grep -qx '/p01/system/health' && \
       rostopic list 2>/dev/null | grep -qx '/p01/fault/status'; then
      ready=1
      break
    fi
    sleep 1
  done
  if ((ready != 1)); then
    tail -n 200 "$scenario_evidence/roslaunch.log" >&2
    printf '1\n' >"$scenario_evidence/roslaunch.status"
    exit 1
  fi
  rostopic list >"$scenario_evidence/rostopic-list.txt"
  rosnode list >"$scenario_evidence/rosnode-list.txt"
  rosnode info /system_health >"$scenario_evidence/system-health-node.txt"
  if sed -n '/Subscriptions:/,/Services:/p' "$scenario_evidence/system-health-node.txt" | grep -q '/gazebo/model_states'; then
    printf 'ERROR: E16 health supervisor subscribes to Gazebo ground truth\n' >&2
    exit 1
  fi
  if rosrun qrs_patrol_system fault_probe.py \
      --config "$system_config" --fault "$fault" \
      --output "$scenario_evidence/result.json" --wall-timeout 120 \
      >"$scenario_evidence/probe.log" 2>&1; then
    printf '0\n' >"$scenario_evidence/probe.status"
  else
    tail -n 200 "$scenario_evidence/probe.log" >&2
    printf '1\n' >"$scenario_evidence/probe.status"
    exit 1
  fi
  printf '0\n' >"$scenario_evidence/roslaunch.status"
  cleanup_launch
done

if [[ ${#faults[@]} -eq 8 ]]; then
  "$ros_python" -c 'import json,pathlib,sys; root=pathlib.Path(sys.argv[1]); ids=sys.argv[2:-1]; results=[json.loads((root/i/"result.json").read_text()) for i in ids]; resources=sorted({name for result in results for name,value in result.get("resources",{}).items() if value.get("available")}); payload={"schema_version":1,"experiment_id":"P01-E16","results":results,"resource_metrics":resources}; pathlib.Path(sys.argv[-1]).write_text(json.dumps(payload,indent=2,sort_keys=True)+"\n")' \
    "$evidence/scenarios" "${faults[@]}" "$evidence/campaign-results.json"
  if "$ros_python" -m qrs_patrol.system.safety --config "$system_config" \
      --project-root "$project_root" --results "$evidence/campaign-results.json" \
      --output "$evidence/e16-audit.json" >"$evidence/e16-audit.log" 2>&1; then
    printf '0\n' >"$evidence/e16-audit.status"
  else
    cat "$evidence/e16-audit.log" >&2
    printf '1\n' >"$evidence/e16-audit.status"
    exit 1
  fi
fi

trap - EXIT INT TERM
cleanup_launch
printf 'DONE E16 run=%s\n' "$run_dir"
