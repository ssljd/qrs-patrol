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
    'Usage: p01_e14_validate_anomaly_detection.sh [--dry-run|--debug]' \
    '' \
    'Capture the frozen five-class Gazebo anomaly dataset, run the' \
    'replaceable color-rule baseline, and audit split isolation plus Macro-F1.' \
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

formal_run="$project_root/runs/P01/e14_anomaly_detection/$batch_id"
protocol="$project_root/configs/anomaly_detection.yaml"
printf 'project_root=%s\nworkspace_tmp=%s\nbatch_id=%s\nmode=%s\n' \
  "$project_root" "$workspace_tmp" "$batch_id" "$mode"
if [[ "$mode" == "dry-run" ]]; then
  printf 'run_dir=%s\nprotocol=%s\n' "$formal_run" "$protocol"
  printf 'Dry run: no build, Gazebo, image capture, evaluation, or files created.\n'
  exit 0
fi

[[ -f /opt/ros/noetic/setup.bash ]] || { printf 'ERROR: ROS Noetic setup is missing\n' >&2; exit 64; }
[[ -f "$protocol" ]] || { printf 'ERROR: E14 protocol is missing: %s\n' "$protocol" >&2; exit 64; }
source /opt/ros/noetic/setup.bash
export PATH="/opt/ros/noetic/bin:/usr/bin:/bin:/usr/sbin:/sbin"
export ROS_PACKAGE_PATH="$project_root/ros_ws/src:${ROS_PACKAGE_PATH:-}"
for command in catkin_make roslaunch rosdep rospack; do
  command -v "$command" >/dev/null || { printf 'ERROR: %s is required\n' "$command" >&2; exit 64; }
done
for package in gazebo_ros cv_bridge sensor_msgs gazebo_msgs; do
  rospack find "$package" >/dev/null 2>&1 || { printf 'ERROR: ROS package is missing: %s\n' "$package" >&2; exit 64; }
done
[[ -x "$ros_python" ]] || { printf 'ERROR: ROS Python not found: %s\n' "$ros_python" >&2; exit 64; }

if [[ "$mode" == "formal" ]]; then
  [[ -z "$(git -C "$project_root" status --porcelain)" ]] || { printf 'ERROR: project worktree must be clean\n' >&2; exit 64; }
  [[ ! -e "$formal_run" ]] || { printf 'ERROR: refusing to overwrite E14 run: %s\n' "$formal_run" >&2; exit 64; }
  run_dir="$formal_run"
  runtime_tmp="$workspace_tmp/e14-formal-$batch_id"
  [[ ! -e "$runtime_tmp" ]] || { printf 'ERROR: refusing to overwrite E14 temporary runtime: %s\n' "$runtime_tmp" >&2; exit 64; }
else
  mkdir -p "$workspace_tmp"
  run_dir="$(mktemp -d "$workspace_tmp/e14-debug.XXXXXX")"
  runtime_tmp="$run_dir/runtime"
fi

evidence="$run_dir/evidence"
dataset="$evidence/dataset"
catkin_base="$runtime_tmp/catkin"
catkin_build="$runtime_tmp/catkin-build"
catkin_devel="$runtime_tmp/catkin-devel"
ros_home="$runtime_tmp/ros-home"
ros_log_dir="$runtime_tmp/ros-log"
gazebo_log_path="$runtime_tmp/gazebo-log"
mkdir -p "$evidence" "$catkin_base" "$ros_home" "$ros_log_dir" "$gazebo_log_path"
cp "$protocol" "$evidence/anomaly_detection.yaml"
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
export ROS_MASTER_URI="http://127.0.0.1:11328"
export GAZEBO_MASTER_URI="http://127.0.0.1:11358"
export ROS_IP="127.0.0.1"
export PYTHONPYCACHEPREFIX="$runtime_tmp/pycache"
export PYTHONPATH="$project_root/src:${PYTHONPATH:-}"

{
  printf 'experiment_id=P01-E14-M0\nmode=%s\nproject_commit=%s\n' "$mode" "$(git -C "$project_root" rev-parse HEAD)"
  printf 'ros_distribution=%s\n' "$(rosversion -d)"
  printf 'gazebo_version=%s\n' "$(gzserver --version 2>&1 | sed -n '1p')"
  printf 'opencv_version=%s\n' "$($ros_python -c 'import cv2; print(cv2.__version__)')"
  printf 'protocol_sha256=%s\n' "$(sha256sum "$protocol" | cut -d' ' -f1)"
  printf 'robot_model=ANYmal C from legged_gym revision 8fa29acc6fd1910c3d9659eef6310bdd301cde0a\n'
  printf 'capability_boundary=E14 uses controlled Gazebo visual proxies; it does not claim real smoke, fire, gauge, or industrial anomaly generalization.\n'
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

roslaunch qrs_patrol_perception anomaly_capture.launch \
  protocol:="$protocol" output_dir:="$dataset" gui:=false \
  >"$evidence/e14-roslaunch.log" 2>&1 &
launch_pid=$!
ready=0
for _ in $(seq 1 90); do
  kill -0 "$launch_pid" 2>/dev/null || break
  if rostopic list 2>/dev/null | grep -qx '/p01/anomaly_scene' && \
     rostopic list 2>/dev/null | grep -qx '/qrs_anymal/front_camera/rgb/image_raw'; then
    ready=1
    break
  fi
  sleep 1
done
if ((ready != 1)); then
  tail -n 200 "$evidence/e14-roslaunch.log" >&2
  printf '1\n' >"$evidence/e14-roslaunch.status"
  exit 1
fi

finished=0
for _ in $(seq 1 240); do
  kill -0 "$launch_pid" 2>/dev/null || break
  if [[ -f "$dataset/COMPLETE.json" ]]; then finished=1; break; fi
  sleep 1
done
if ((finished != 1)); then
  tail -n 240 "$evidence/e14-roslaunch.log" >&2
  printf '1\n' >"$evidence/e14-roslaunch.status"
  exit 1
fi
rosnode list >"$evidence/rosnode-list.txt"
rostopic list >"$evidence/rostopic-list.txt"
timeout 5s rostopic echo -n 1 /p01/anomaly_scene >"$evidence/final-scene-state.txt" 2>/dev/null || true
"$ros_python" -c 'import json,sys; p=json.load(open(sys.argv[1])); assert p["status"] == "complete" and p["samples"] == 105; print("FINISHED")' \
  "$dataset/COMPLETE.json" >"$evidence/final-state.txt"

"$ros_python" -m qrs_patrol.anomaly_validation \
  --protocol "$protocol" --dataset "$dataset" \
  --output "$evidence/anomaly-audit.json" \
  --predictions "$evidence/anomaly-predictions.jsonl" \
  --events "$evidence/anomaly-events.jsonl" \
  --errors "$evidence/anomaly-errors.jsonl" \
  >"$evidence/anomaly-audit.log" 2>&1
printf '0\n' >"$evidence/anomaly-audit.status"

kill -INT "$launch_pid" 2>/dev/null || true
wait "$launch_pid" 2>/dev/null || true
launch_pid=""
printf '0\n' >"$evidence/e14-roslaunch.status"
trap - EXIT INT TERM
printf 'DONE E14 M0 run=%s\n' "$run_dir"
