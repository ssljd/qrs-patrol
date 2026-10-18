#!/usr/bin/env bash
set -euo pipefail

script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=_p01_experiment_common.sh
source "$script_dir/_p01_experiment_common.sh"
project_root="${PROJECT_ROOT:-$(cd "$script_dir/../.." && pwd)}"
workspace_root="${WORKSPACE_ROOT:-$(cd "$project_root/../.." && pwd)}"
python="${PYTHON:-python3}"
batch_id="${BATCH_ID:-$(date +%Y%m%d)}"
runs_root="${RUNS_ROOT:-$project_root/runs/P01/e06_ablations}"
workspace_tmp="${WORKSPACE_TMP:-$workspace_root/tmp}"
cooldown_c="${GPU_COOLDOWN_C:-65}"
pause_at_c="${GPU_PAUSE_C:-82}"
resume_at_c="${GPU_RESUME_C:-70}"
legged_commit="${LEGGED_GYM_COMMIT:-8fa29acc6fd1910c3d9659eef6310bdd301cde0a}"
rsl_rl_tag="${RSL_RL_TAG:-v1.0.2}"
read -r -a variants <<<"${VARIANTS:-orientation_x2 tracking_lin_vel_x2 action_rate_x2}"
read -r -a seeds <<<"${SEEDS:-0 1 2}"
dry_run=0

usage() {
  printf '%s\n' \
    'Usage: train_reward_ablations.sh [--dry-run]' \
    '' \
    'Run the P01 E06 3-variant x 3-seed reward-ablation training matrix.' \
    'Completed runs are skipped; failed attempts are retained and never overwritten.' \
    '' \
    'Key environment variables:' \
    '  PYTHON, BATCH_ID, RUNS_ROOT, WORKSPACE_TMP, VARIANTS, SEEDS' \
    '  GPU_COOLDOWN_C=65, GPU_PAUSE_C=82, GPU_RESUME_C=70'
}

case "${1:-}" in
  -h|--help) usage; exit 0 ;;
  --dry-run) dry_run=1 ;;
  "") ;;
  *) qrs_die "unknown argument: $1" ;;
esac
[[ "$batch_id" =~ ^[0-9]{8}$ ]] || qrs_die 'BATCH_ID must use YYYYMMDD'
for variant in "${variants[@]}"; do
  [[ "$variant" =~ ^(orientation_x2|tracking_lin_vel_x2|action_rate_x2)$ ]] || qrs_die "invalid variant: $variant"
done
for seed in "${seeds[@]}"; do
  [[ "$seed" =~ ^(0|1|2)$ ]] || qrs_die "invalid seed: $seed"
done
for temperature in "$cooldown_c" "$pause_at_c" "$resume_at_c"; do
  [[ "$temperature" =~ ^[0-9]+$ ]] || qrs_die 'GPU temperature thresholds must be integers'
done
((resume_at_c < pause_at_c)) || qrs_die 'GPU_RESUME_C must be lower than GPU_PAUSE_C'

printf 'project_root=%s\nruns_root=%s\nbatch_id=%s\npython=%s\nvariants=%s\nseeds=%s\n' \
  "$project_root" "$runs_root" "$batch_id" "$python" "${variants[*]}" "${seeds[*]}"
((dry_run == 0)) || { printf 'Dry run: no training started and no files written.\n'; exit 0; }

command -v nvidia-smi >/dev/null || qrs_die 'nvidia-smi is required'
[[ -x "$python" ]] || command -v "$python" >/dev/null || qrs_die "Python not found: $python"
[[ -d "$workspace_root/legged_gym/.git" ]] || qrs_die "legged_gym not found: $workspace_root/legged_gym"
[[ "$(git -C "$workspace_root/legged_gym" rev-parse HEAD)" == "$legged_commit" ]] || qrs_die 'legged_gym HEAD does not match the pinned commit'
[[ -d "$workspace_root/rsl_rl/.git" ]] || qrs_die "rsl_rl not found: $workspace_root/rsl_rl"
rsl_rl_expected="$(git -C "$workspace_root/rsl_rl" rev-parse "${rsl_rl_tag}^{commit}")" || qrs_die "cannot resolve rsl_rl tag: $rsl_rl_tag"
[[ "$(git -C "$workspace_root/rsl_rl" rev-parse HEAD)" == "$rsl_rl_expected" ]] || qrs_die "rsl_rl HEAD does not match $rsl_rl_tag"
mkdir -p "$workspace_tmp/cache/torch_extensions" "$workspace_tmp/cache/matplotlib" "$workspace_tmp/pycache"

for variant in "${variants[@]}"; do
  for seed in "${seeds[@]}"; do
    base_run_dir="$runs_root/$variant/${batch_id}_s$seed"
    if successful_run="$(qrs_find_valid_training_run "$base_run_dir")"; then
      printf 'SKIP completed variant=%s seed=%s run=%s\n' "$variant" "$seed" "$successful_run"
      continue
    fi
    run_dir="$base_run_dir"
    attempt=1
    while [[ -e "$run_dir" ]]; do
      attempt=$((attempt + 1))
      run_dir="${base_run_dir}_attempt${attempt}"
    done
    evidence="$run_dir/evidence"
    training_root="$evidence/training"
    training_log="$evidence/training.log"
    mkdir -p "$evidence"
    cp "$project_root/configs/experiments/reward_ablations.json" "$evidence/reward_ablations.json"
    : >"$training_log"
    qrs_cool_gpu "$cooldown_c" 10
    printf 'START variant=%s seed=%s run=%s\n' "$variant" "$seed" "$run_dir"
    (
      cd "$project_root"
      make ablation PYTHON="$python" WORKSPACE_TMP="$workspace_tmp" \
        LOG_ROOT="$training_root" VARIANT="$variant" SEED="$seed" \
        RUN_NAME="ablation_${variant}_s${seed}"
    ) >>"$training_log" 2>&1 &
    training_pid=$!
    qrs_monitor_process "$training_pid" 5 "$evidence/training-monitor.csv" "$training_log" >"$evidence/training-monitor.log" 2>&1 &
    monitor_pid=$!
    process_pattern="qrs_patrol[.]legacy train.*--log-root ${training_root}"
    qrs_temperature_watchdog "$training_pid" "$process_pattern" "$evidence/thermal-pauses.csv" "$pause_at_c" "$resume_at_c" 5 &
    watchdog_pid=$!
    set +e
    wait "$training_pid"
    training_status=$?
    set -e
    kill "$monitor_pid" "$watchdog_pid" 2>/dev/null || true
    wait "$monitor_pid" 2>/dev/null || true
    wait "$watchdog_pid" 2>/dev/null || true
    printf '%s\n' "$training_status" >"$evidence/training.status"
    if ((training_status != 0)); then
      printf 'FAILED variant=%s seed=%s status=%s\n' "$variant" "$seed" "$training_status" >&2
      tail -n 80 "$training_log" >&2
      exit "$training_status"
    fi
    PYTHONPATH="$project_root/src" "$python" -m qrs_patrol.training.metrics --log "$training_log" --output "$evidence/training-metrics.json"
    mapfile -t checkpoints < <(find "$training_root" -type f -name model_300.pt -print)
    [[ "${#checkpoints[@]}" -eq 1 ]] || qrs_die "expected one model_300.pt, found ${#checkpoints[@]}"
    load_run="$(basename "$(dirname "${checkpoints[0]}")")"
    printf '%s\n' "$load_run" >"$evidence/load-run.txt"
    {
      printf 'experiment_id=P01-E06\nvariant=%s\nseed=%s\nnum_envs=2048\nisaac_gym_preview=4\n' "$variant" "$seed"
      printf 'project_commit=%s\nlegged_gym_commit=%s\nrsl_rl_commit=%s\n' \
        "$(git -C "$project_root" rev-parse HEAD)" "$legged_commit" "$rsl_rl_expected"
      printf 'command=make ablation LOG_ROOT=%s VARIANT=%s SEED=%s RUN_NAME=ablation_%s_s%s\n' "$training_root" "$variant" "$seed" "$variant" "$seed"
    } >"$evidence/experiment-metadata.txt"
    printf 'DONE variant=%s seed=%s load_run=%s\n' "$variant" "$seed" "$load_run"
  done
done
