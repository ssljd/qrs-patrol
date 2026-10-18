#!/usr/bin/env bash
set -euo pipefail

script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
project_root="${PROJECT_ROOT:-$(cd "$script_dir/../.." && pwd)}"
workspace_root="${WORKSPACE_ROOT:-$(cd "$project_root/../.." && pwd)}"
workspace_tmp="${WORKSPACE_TMP:-$workspace_root/tmp}"
batch_id="${BATCH_ID:-$(date +%Y%m%d)}"
ros_python="${ROS_PYTHON:-/usr/bin/python3}"
gpu_python="${GPU_PYTHON:-/home/sljd/anaconda3/envs/robotics_rl/bin/python}"
continuous_seconds="${CONTINUOUS_SECONDS:-1200}"
mode="formal"
resume=0
debug_scene="warehouse_park"
debug_profile="nominal_a"

usage() {
  printf '%s\n' \
    'Usage: p01_e17_validate_four_scenes.sh [--run|--resume|--dry-run]' \
    '       p01_e17_validate_four_scenes.sh --debug-episode [SCENE PROFILE]' \
    '       p01_e17_validate_four_scenes.sh --debug-continuous [SECONDS]' \
    '       p01_e17_validate_four_scenes.sh --audit RESULTS_JSON' \
    '' \
    'Run, assemble, and independently audit the P01 E17 M0 campaign.' \
    'Formal mode runs 40 isolated episodes plus a 1200-second continuous run.' \
    'Environment: BATCH_ID, WORKSPACE_TMP, ROS_PYTHON, GPU_PYTHON, CONTINUOUS_SECONDS'
}

case "${1:-}" in
  -h|--help) usage; exit 0 ;;
  --dry-run) mode="dry-run" ;;
  --run|"") mode="formal" ;;
  --resume) mode="formal"; resume=1 ;;
  --debug-episode)
    mode="debug"
    debug_scene="${2:-warehouse_park}"
    debug_profile="${3:-nominal_a}"
    ;;
  --debug-continuous)
    mode="debug-continuous"
    continuous_seconds="${2:-10}"
    ;;
  --audit) mode="audit" ;;
  *) printf 'ERROR: unknown argument: %s\n' "$1" >&2; usage >&2; exit 64 ;;
esac

[[ "$batch_id" =~ ^[0-9]{8}(-r[0-9]+)?$ ]] || {
  printf 'ERROR: invalid BATCH_ID\n' >&2
  exit 64
}

if [[ "$mode" == "dry-run" ]]; then
  PYTHONPATH="$project_root/src" "$ros_python" -m qrs_patrol.benchmarking.campaign plan --tier M0
  printf 'Dry run: no build, ROS, Gazebo, episode, continuous-run, or evidence files created.\n'
  exit 0
fi

if [[ "$mode" == "audit" ]]; then
  results="${2:-}"
  [[ -n "$results" && -f "$results" ]] || {
    printf 'ERROR: --audit requires an existing results JSON file\n' >&2
    exit 64
  }
  [[ -z "$(git -C "$project_root" status --porcelain)" ]] || {
    printf 'ERROR: project worktree must be clean for formal E17 audit\n' >&2
    exit 64
  }
  run_dir="$project_root/runs/P01/e17_four_scene/$batch_id"
  [[ ! -e "$run_dir" ]] || {
    printf 'ERROR: refusing to overwrite E17 run: %s\n' "$run_dir" >&2
    exit 64
  }
  evidence="$run_dir/evidence"
  mkdir -p "$evidence" "$workspace_tmp"
  cp "$results" "$evidence/campaign-results.json"
  cp "$project_root/configs/runtime/scenes.yaml" "$evidence/scenes.yaml"
  cp "$project_root/configs/runtime/benchmark.yaml" "$evidence/benchmark.yaml"
  PYTHONPATH="$project_root/src" "$ros_python" -m qrs_patrol.benchmarking.campaign audit \
    --results "$evidence/campaign-results.json" --output "$evidence/e17-audit.json" \
    >"$evidence/e17-audit.log" 2>&1
  printf '0\n' >"$evidence/e17-audit.status"
  printf 'DONE E17 audit=%s\n' "$run_dir"
  exit 0
fi

system_config="$project_root/configs/runtime/system.yaml"
benchmark_config="$project_root/configs/runtime/benchmark.yaml"
scenes_config="$project_root/configs/runtime/scenes.yaml"
locomotion_config="$project_root/configs/runtime/locomotion.yaml"
anomaly_config="$project_root/configs/runtime/perception.yaml"
policy="$project_root/runs/P01/e15_policy/20261015-r2/artifact/policy.pt"
manifest="$project_root/runs/P01/e15_policy/20261015-r2/artifact/manifest.json"
actuator_model="$workspace_root/legged_gym/resources/actuator_nets/anydrive_v3_lstm.pt"
load_script="$project_root/scripts/experiments/p01_e17_compute_load.py"
formal_run="$project_root/runs/P01/e17_four_scene/$batch_id"

for path in "$system_config" "$benchmark_config" "$scenes_config" "$locomotion_config" \
  "$anomaly_config" "$policy" "$manifest" "$actuator_model" "$load_script" "$gpu_python"; do
  [[ -f "$path" ]] || { printf 'ERROR: required E17 input is missing: %s\n' "$path" >&2; exit 64; }
done

source /opt/ros/noetic/setup.bash
export PATH="/opt/ros/noetic/bin:/usr/bin:/bin:/usr/sbin:/sbin"
export ROS_PACKAGE_PATH="$project_root/ros_ws/src:${ROS_PACKAGE_PATH:-}"
for package in amcl map_server move_base move_base_msgs dwa_local_planner gazebo_msgs; do
  rospack find "$package" >/dev/null 2>&1 || {
    printf 'ERROR: ROS package missing: %s\n' "$package" >&2
    exit 64
  }
done

if [[ "$mode" == "formal" ]]; then
  [[ -z "$(git -C "$project_root" status --porcelain)" ]] || {
    printf 'ERROR: project worktree must be clean for formal E17 run\n' >&2
    exit 64
  }
  run_dir="$formal_run"
  runtime_tmp="$workspace_tmp/e17-formal-$batch_id"
  if ((resume == 1)); then
    [[ -d "$formal_run/evidence" && -d "$runtime_tmp/catkin-devel" ]] || {
      printf 'ERROR: E17 resume requires an existing formal run and runtime\n' >&2
      exit 64
    }
  else
    [[ ! -e "$formal_run" ]] || {
      printf 'ERROR: refusing to overwrite E17 run: %s\n' "$formal_run" >&2
      exit 64
    }
    [[ ! -e "$runtime_tmp" ]] || {
      printf 'ERROR: refusing to overwrite E17 runtime: %s\n' "$runtime_tmp" >&2
      exit 64
    }
  fi
else
  mkdir -p "$workspace_tmp"
  run_dir="$(mktemp -d "$workspace_tmp/e17-debug.XXXXXX")"
  runtime_tmp="$run_dir/runtime"
fi

evidence="$run_dir/evidence"
catkin_base="$runtime_tmp/catkin"
catkin_build="$runtime_tmp/catkin-build"
catkin_devel="$runtime_tmp/catkin-devel"
if ((resume == 1)); then
  for pair in \
    "$system_config:$evidence/system.yaml" \
    "$benchmark_config:$evidence/benchmark.yaml" \
    "$scenes_config:$evidence/scenes.yaml"; do
    current="${pair%%:*}"
    frozen="${pair#*:}"
    cmp -s "$current" "$frozen" || {
      printf 'ERROR: E17 resume input differs from frozen evidence: %s\n' "$current" >&2
      exit 64
    }
  done
else
  mkdir -p "$evidence/episodes" "$catkin_base"
  cp "$system_config" "$evidence/system.yaml"
  cp "$benchmark_config" "$evidence/benchmark.yaml"
  cp "$scenes_config" "$evidence/scenes.yaml"
fi

account_home="$(getent passwd "$(id -u)" | cut -d: -f6)"
rosdep_home="$runtime_tmp/rosdep-home"
mkdir -p "$rosdep_home/rosdep"
cp -a "$account_home/.ros/rosdep/." "$rosdep_home/rosdep/"
export ROS_HOME="$rosdep_home"
export PYTHONPYCACHEPREFIX="$runtime_tmp/pycache"
export PYTHONPATH="$project_root/src:${PYTHONPATH:-}"

if ((resume == 0)); then
  rosdep check --from-paths "$project_root/ros_ws/src" --ignore-src \
    >"$evidence/rosdep-check.log" 2>&1
  printf '0\n' >"$evidence/rosdep-check.status"
  catkin_make -C "$catkin_base" --source "$project_root/ros_ws/src" --build "$catkin_build" \
    --no-color -DPYTHON_EXECUTABLE="$ros_python" -DCATKIN_DEVEL_PREFIX="$catkin_devel" \
    >"$evidence/catkin-build.log" 2>&1
  printf '0\n' >"$evidence/catkin-build.status"
else
  resume_build_id="$(date +%Y%m%dT%H%M%S)-$$"
  catkin_make -C "$catkin_base" --source "$project_root/ros_ws/src" --build "$catkin_build" \
    --no-color -DPYTHON_EXECUTABLE="$ros_python" -DCATKIN_DEVEL_PREFIX="$catkin_devel" \
    >"$evidence/catkin-resume-build-$resume_build_id.log" 2>&1
  printf '0\n' >"$evidence/catkin-resume-build-$resume_build_id.status"
fi
source "$catkin_devel/setup.bash"

if ((resume == 1)); then
  resume_plan="$runtime_tmp/resume-plan-$(date +%s)-$$.json"
  PYTHONPATH="$project_root/src" "$ros_python" -m qrs_patrol.benchmarking.campaign plan \
    --tier M0 --output "$resume_plan"
  "$ros_python" - "$evidence/episode-plan.json" "$resume_plan" <<'PY'
import json, pathlib, sys
frozen = json.loads(pathlib.Path(sys.argv[1]).read_text())
current = json.loads(pathlib.Path(sys.argv[2]).read_text())
if frozen != current:
    raise SystemExit("E17 resume plan differs from frozen evidence")
PY
  printf 'resume_commit=%s resume_time=%s\n' \
    "$(git -C "$project_root" rev-parse HEAD)" "$(date --iso-8601=seconds)" \
    >>"$evidence/resume-history.txt"
else
  PYTHONPATH="$project_root/src" "$ros_python" -m qrs_patrol.benchmarking.campaign plan \
    --tier M0 --output "$evidence/episode-plan.json"
  "$ros_python" - "$evidence/episode-plan.json" "$scenes_config" "$evidence/episode-plan.tsv" <<'PY'
import json, pathlib, sys, yaml
plan = json.loads(pathlib.Path(sys.argv[1]).read_text())
scenes = yaml.safe_load(pathlib.Path(sys.argv[2]).read_text())["scenes"]
lines = []
for item in plan["episodes"]:
    scene = scenes[item["scene"]]
    lines.append("\t".join(str(value) for value in (
        item["scene"], item["condition"], item["profile"], item["seed"], item["episode"],
        scene["world"], scene["map"], scene["route"],
    )))
pathlib.Path(sys.argv[3]).write_text("\n".join(lines) + "\n")
PY
fi

if ((resume == 0)); then
  config_sha="$("$ros_python" -m qrs_patrol.system.safety --config "$system_config" \
    --project-root "$project_root" | "$ros_python" -c 'import json,sys; print(json.load(sys.stdin)["config_sha256"])')"
  {
    printf 'experiment_id=P01-E17\nmode=%s\nproject_commit=%s\n' "$mode" "$(git -C "$project_root" rev-parse HEAD)"
    printf 'config_sha256=%s\ntier=M0\ncontinuous_seconds=%s\n' "$config_sha" "$continuous_seconds"
    printf 'episode_isolation=one fresh ROS master and Gazebo instance per episode\n'
    printf 'truth_boundary=Gazebo truth is consumed only by the independent benchmark probe\n'
    printf 'intermediate_root=%s\n' "$runtime_tmp"
  } >"$evidence/experiment-metadata.txt"
fi

launch_pid=""
patrol_pid=""
probe_pid=""
cleanup_processes() {
  for pid_name in probe_pid patrol_pid launch_pid; do
    pid="${!pid_name}"
    if [[ -n "$pid" ]] && kill -0 "$pid" 2>/dev/null; then
      kill -INT "$pid" 2>/dev/null || true
      for _ in $(seq 1 50); do kill -0 "$pid" 2>/dev/null || break; sleep 0.1; done
      kill -TERM "$pid" 2>/dev/null || true
      wait "$pid" 2>/dev/null || true
    fi
    printf -v "$pid_name" '%s' ""
  done
}
trap cleanup_processes EXIT INT TERM

prepare_isolated_runtime() {
  local scenario_runtime="$1"
  mkdir -p "$scenario_runtime/ros-home" "$scenario_runtime/ros-log" "$scenario_runtime/gazebo-log"
  export ROS_HOME="$scenario_runtime/ros-home"
  export ROS_LOG_DIR="$scenario_runtime/ros-log"
  export GAZEBO_LOG_PATH="$scenario_runtime/gazebo-log"
  export GAZEBO_MODEL_DATABASE_URI=""
  export ROS_IP="127.0.0.1"
  export PYTHONPYCACHEPREFIX="$scenario_runtime/pycache"
  local ros_port gazebo_port
  ros_port="$("$ros_python" -c 'import socket; s=socket.socket(); s.bind(("127.0.0.1",0)); print(s.getsockname()[1]); s.close()')"
  gazebo_port="$("$ros_python" -c 'import socket; s=socket.socket(); s.bind(("127.0.0.1",0)); print(s.getsockname()[1]); s.close()')"
  export ROS_MASTER_URI="http://127.0.0.1:$ros_port"
  export GAZEBO_MASTER_URI="http://127.0.0.1:$gazebo_port"
}

launch_system() {
  local scenario_evidence="$1" world="$2" map="$3" route="$4" mission="$5"
  roslaunch qrs_patrol_system system.launch \
    system_config:="$system_config" policy:="$policy" manifest:="$manifest" \
    actuator_model:="$actuator_model" locomotion_config:="$locomotion_config" \
    map_file:="$map" route:="$route" world_name:="$world" anomaly_config:="$anomaly_config" \
    benchmark_config:="$benchmark_config" output_dir:="$scenario_evidence/system" \
    gui:=false rviz:=false mission_enabled:="$mission" perception_enabled:=true \
    allow_fault_injection:=true benchmark_enabled:=true \
    >"$scenario_evidence/roslaunch.log" 2>&1 &
  launch_pid=$!
  local ready=0
  for _ in $(seq 1 150); do
    kill -0 "$launch_pid" 2>/dev/null || break
    if rosservice list 2>/dev/null | grep -qx '/gazebo/spawn_sdf_model' && \
       rostopic list 2>/dev/null | grep -qx '/p01/system/health' && \
       rostopic list 2>/dev/null | grep -qx '/p01/locomotion/status'; then
      ready=1
      break
    fi
    sleep 1
  done
  if ((ready != 1)); then
    tail -n 200 "$scenario_evidence/roslaunch.log" >&2
    return 1
  fi
}

run_episode() {
  local scene="$1" condition="$2" profile="$3" seed="$4" episode="$5"
  local world="$6" map="$7" route="$8"
  local episode_key
  episode_key="$(printf '%02d-%s-%s-s%s' "$episode" "$condition" "$profile" "$seed")"
  local scenario_evidence="$evidence/episodes/$scene/$episode_key"
  local scenario_runtime="$runtime_tmp/episodes/$scene/$episode_key"
  mkdir -p "$scenario_evidence"
  prepare_isolated_runtime "$scenario_runtime"
  launch_system "$scenario_evidence" "$project_root/$world" "$project_root/$map" "$project_root/$route" false

  rosrun qrs_patrol_system benchmark_episode_probe.py \
    --protocol "$benchmark_config" --perception "$anomaly_config" \
    --scene "$scene" --condition "$condition" --profile "$profile" \
    --seed "$seed" --episode "$episode" \
    --summary "$scenario_evidence/patrol-summary.json" \
    --progress "$scenario_evidence/patrol-progress.json" --route "$project_root/$route" \
    --ready-file "$scenario_runtime/probe-ready.json" \
    --output "$scenario_evidence/result.json" \
    --load-script "$load_script" --gpu-python "$gpu_python" --wall-timeout 360 \
    >"$scenario_evidence/probe.log" 2>&1 &
  probe_pid=$!
  local probe_ready=0
  for _ in $(seq 1 180); do
    kill -0 "$probe_pid" 2>/dev/null || break
    if [[ -f "$scenario_runtime/probe-ready.json" ]]; then probe_ready=1; break; fi
    sleep 1
  done
  if ((probe_ready != 1)); then
    tail -n 200 "$scenario_evidence/probe.log" >&2
    return 1
  fi

  rosrun qrs_patrol_navigation patrol_node.py \
    _route:="$project_root/$route" \
    _progress_file:="$scenario_evidence/patrol-progress.json" \
    _event_log:="$scenario_evidence/patrol-events.jsonl" \
    _summary_file:="$scenario_evidence/patrol-summary.json" \
    _start_mode:=start _navigation_backend:=move_base \
    _command_topic:=/p01/raw/cmd_vel_nav _pose_topic:=/p01/io/amcl_pose \
    _experiment_id:=P01-E17 >"$scenario_evidence/patrol.log" 2>&1 &
  patrol_pid=$!
  if wait "$probe_pid"; then
    printf '0\n' >"$scenario_evidence/probe.status"
  else
    tail -n 200 "$scenario_evidence/probe.log" >&2
    printf '1\n' >"$scenario_evidence/probe.status"
    return 1
  fi
  probe_pid=""
  kill -0 "$launch_pid" 2>/dev/null || {
    tail -n 200 "$scenario_evidence/roslaunch.log" >&2
    return 1
  }
  printf '0\n' >"$scenario_evidence/roslaunch.status"
  cleanup_processes
}

episode_is_complete() {
  local scene="$1" condition="$2" profile="$3" seed="$4" episode="$5"
  local episode_key scenario_evidence
  episode_key="$(printf '%02d-%s-%s-s%s' "$episode" "$condition" "$profile" "$seed")"
  scenario_evidence="$evidence/episodes/$scene/$episode_key"
  [[ -f "$scenario_evidence/result.json" ]] || return 1
  [[ -f "$scenario_evidence/probe.status" && -f "$scenario_evidence/roslaunch.status" ]] || return 1
  [[ "$(tr -d '\n' <"$scenario_evidence/probe.status")" == "0" ]] || return 1
  [[ "$(tr -d '\n' <"$scenario_evidence/roslaunch.status")" == "0" ]] || return 1
  "$ros_python" - "$scenario_evidence/result.json" "$scene" "$condition" "$profile" "$seed" "$episode" <<'PY'
import json, pathlib, sys
result = json.loads(pathlib.Path(sys.argv[1]).read_text())
expected = {
    "scene": sys.argv[2], "condition": sys.argv[3], "profile": sys.argv[4],
    "seed": int(sys.argv[5]), "episode": int(sys.argv[6]),
}
if any(result.get(key) != value for key, value in expected.items()):
    raise SystemExit(1)
PY
}

continuous_is_complete() {
  local continuous_evidence="$1"
  [[ -f "$continuous_evidence/result.json" ]] || return 1
  [[ -f "$continuous_evidence/probe.status" && -f "$continuous_evidence/roslaunch.status" ]] || return 1
  [[ "$(tr -d '\n' <"$continuous_evidence/probe.status")" == "0" ]] || return 1
  [[ "$(tr -d '\n' <"$continuous_evidence/roslaunch.status")" == "0" ]] || return 1
  "$ros_python" - "$continuous_evidence/result.json" "$continuous_seconds" <<'PY'
import json, pathlib, sys
result = json.loads(pathlib.Path(sys.argv[1]).read_text())
if float(result.get("continuous_run_seconds", 0.0)) < float(sys.argv[2]):
    raise SystemExit(1)
if int(result.get("unhandled_exceptions", 1)) != 0:
    raise SystemExit(1)
PY
}

quarantine_incomplete_episode() {
  local scene="$1" condition="$2" profile="$3" seed="$4" episode="$5"
  local episode_key scenario_evidence scenario_runtime quarantine
  episode_key="$(printf '%02d-%s-%s-s%s' "$episode" "$condition" "$profile" "$seed")"
  scenario_evidence="$evidence/episodes/$scene/$episode_key"
  scenario_runtime="$runtime_tmp/episodes/$scene/$episode_key"
  quarantine="$runtime_tmp/resume-quarantine/$(date +%Y%m%dT%H%M%S)/$scene/$episode_key"
  if [[ -e "$scenario_evidence" || -e "$scenario_runtime" ]]; then
    mkdir -p "$quarantine"
    [[ ! -e "$scenario_evidence" ]] || mv "$scenario_evidence" "$quarantine/evidence"
    [[ ! -e "$scenario_runtime" ]] || mv "$scenario_runtime" "$quarantine/runtime"
  fi
}

if [[ "$mode" != "debug-continuous" ]]; then
  selected_count=0
  while IFS=$'\t' read -r scene condition profile seed episode world map route; do
    [[ -n "$scene" ]] || continue
    if [[ "$mode" == "debug" && ( "$scene" != "$debug_scene" || "$profile" != "$debug_profile" ) ]]; then
      continue
    fi
    printf 'E17 episode scene=%s condition=%s profile=%s seed=%s episode=%s\n' \
      "$scene" "$condition" "$profile" "$seed" "$episode"
    if ((resume == 1)) && episode_is_complete "$scene" "$condition" "$profile" "$seed" "$episode"; then
      printf 'E17 resume skip completed scene=%s episode=%s\n' "$scene" "$episode"
    else
      ((resume == 0)) || quarantine_incomplete_episode \
        "$scene" "$condition" "$profile" "$seed" "$episode"
      run_episode "$scene" "$condition" "$profile" "$seed" "$episode" "$world" "$map" "$route"
    fi
    selected_count=$((selected_count + 1))
    [[ "$mode" == "formal" ]] || break
  done <"$evidence/episode-plan.tsv"

  if ((selected_count == 0)); then
    printf 'ERROR: debug scene/profile did not match the M0 plan\n' >&2
    exit 64
  fi
  if [[ "$mode" == "debug" ]]; then
    trap - EXIT INT TERM
    cleanup_processes
    printf 'DONE E17 debug=%s\n' "$run_dir"
    exit 0
  fi
fi

continuous_evidence="$evidence/continuous"
continuous_runtime="$runtime_tmp/continuous"
if ((resume == 1)) && continuous_is_complete "$continuous_evidence"; then
  printf 'E17 resume skip completed continuous run\n'
else
  if ((resume == 1)) && [[ -e "$continuous_evidence" || -e "$continuous_runtime" ]]; then
    continuous_quarantine="$runtime_tmp/resume-quarantine/$(date +%Y%m%dT%H%M%S)/continuous"
    mkdir -p "$continuous_quarantine"
    [[ ! -e "$continuous_evidence" ]] || mv "$continuous_evidence" "$continuous_quarantine/evidence"
    [[ ! -e "$continuous_runtime" ]] || mv "$continuous_runtime" "$continuous_quarantine/runtime"
  fi
  mkdir -p "$continuous_evidence"
  prepare_isolated_runtime "$continuous_runtime"
  default_world="$("$ros_python" -c 'import yaml,sys; d=yaml.safe_load(open(sys.argv[1])); print(d["scenes"][d["default_scene"]]["world"])' "$scenes_config")"
  default_map="$("$ros_python" -c 'import yaml,sys; d=yaml.safe_load(open(sys.argv[1])); print(d["scenes"][d["default_scene"]]["map"])' "$scenes_config")"
  default_route="$("$ros_python" -c 'import yaml,sys; d=yaml.safe_load(open(sys.argv[1])); print(d["scenes"][d["default_scene"]]["route"])' "$scenes_config")"
  launch_system "$continuous_evidence" "$project_root/$default_world" "$project_root/$default_map" \
    "$project_root/$default_route" true
  if rosrun qrs_patrol_system benchmark_continuous_probe.py \
      --duration "$continuous_seconds" --output "$continuous_evidence/result.json" \
      >"$continuous_evidence/probe.log" 2>&1; then
    printf '0\n' >"$continuous_evidence/probe.status"
  else
    tail -n 200 "$continuous_evidence/probe.log" >&2
    printf '1\n' >"$continuous_evidence/probe.status"
    exit 1
  fi
  printf '0\n' >"$continuous_evidence/roslaunch.status"
  cleanup_processes
fi

if [[ "$mode" == "debug-continuous" ]]; then
  trap - EXIT INT TERM
  printf 'DONE E17 continuous debug=%s\n' "$run_dir"
  exit 0
fi

PYTHONPATH="$project_root/src" "$ros_python" -m qrs_patrol.benchmarking.campaign assemble \
  --plan "$evidence/episode-plan.json" --episodes-root "$evidence/episodes" \
  --continuous "$continuous_evidence/result.json" --output "$evidence/campaign-results.json" \
  >"$evidence/assemble.log" 2>&1
if PYTHONPATH="$project_root/src" "$ros_python" -m qrs_patrol.benchmarking.campaign audit \
    --results "$evidence/campaign-results.json" --output "$evidence/e17-audit.json" \
    >"$evidence/e17-audit.log" 2>&1; then
  printf '0\n' >"$evidence/e17-audit.status"
else
  cat "$evidence/e17-audit.log" >&2
  printf '1\n' >"$evidence/e17-audit.status"
  exit 1
fi

trap - EXIT INT TERM
cleanup_processes
printf 'DONE E17 run=%s\n' "$run_dir"
