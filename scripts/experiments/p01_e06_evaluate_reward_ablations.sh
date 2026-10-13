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
read -r -a variants <<<"${VARIANTS:-orientation_x2 tracking_lin_vel_x2 action_rate_x2}"
read -r -a seeds <<<"${SEEDS:-0 1 2}"
read -r -a scenarios <<<"${SCENARIOS:-flat_tracking slope stairs random_terrain push low_friction}"
dry_run=0

usage() {
  printf '%s\n' \
    'Usage: p01_e06_evaluate_reward_ablations.sh [--dry-run]' \
    '' \
    'Evaluate every valid P01 E06 checkpoint with the frozen E05 six-scenario suite.' \
    'Passed scenarios are skipped; incomplete output directories are never overwritten.' \
    '' \
    'Key environment variables:' \
    '  PYTHON, BATCH_ID, RUNS_ROOT, WORKSPACE_TMP, VARIANTS, SEEDS, SCENARIOS' \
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
for scenario in "${scenarios[@]}"; do
  [[ "$scenario" =~ ^(flat_tracking|slope|stairs|random_terrain|push|low_friction)$ ]] || qrs_die "invalid scenario: $scenario"
done
for temperature in "$cooldown_c" "$pause_at_c" "$resume_at_c"; do
  [[ "$temperature" =~ ^[0-9]+$ ]] || qrs_die 'GPU temperature thresholds must be integers'
done
((resume_at_c < pause_at_c)) || qrs_die 'GPU_RESUME_C must be lower than GPU_PAUSE_C'
printf 'project_root=%s\nruns_root=%s\nbatch_id=%s\npython=%s\nvariants=%s\nseeds=%s\nscenarios=%s\n' \
  "$project_root" "$runs_root" "$batch_id" "$python" "${variants[*]}" "${seeds[*]}" "${scenarios[*]}"
((dry_run == 0)) || { printf 'Dry run: no evaluation started and no files written.\n'; exit 0; }
command -v nvidia-smi >/dev/null || qrs_die 'nvidia-smi is required'
[[ -x "$python" ]] || command -v "$python" >/dev/null || qrs_die "Python not found: $python"

for variant in "${variants[@]}"; do
  for seed in "${seeds[@]}"; do
    base="$runs_root/$variant/${batch_id}_s$seed"
    run_dir="$(qrs_find_valid_training_run "$base")" || qrs_die "no valid training run for $variant seed $seed batch $batch_id"
    evidence="$run_dir/evidence"
    training_root="$evidence/training"
    [[ -f "$evidence/load-run.txt" ]] || qrs_die "missing load-run.txt: $run_dir"
    load_run="$(tr -d '[:space:]' <"$evidence/load-run.txt")"
    mkdir -p "$evidence/evaluation-monitor" "$evidence/evaluation-status"
    touch "$evidence/evaluation.log"
    qrs_cool_gpu "$cooldown_c" 10
    for scenario in "${scenarios[@]}"; do
      output="$evidence/evaluation/$scenario"
      if [[ -f "$output/summary.json" ]] && grep -q '"status": "passed"' "$output/summary.json"; then
        printf 'SKIP evaluated variant=%s seed=%s scenario=%s\n' "$variant" "$seed" "$scenario"
        continue
      fi
      [[ ! -e "$output" ]] || qrs_die "refusing to overwrite incomplete evaluation: $output"
      printf 'EVAL variant=%s seed=%s scenario=%s\n' "$variant" "$seed" "$scenario"
      (
        cd "$project_root"
        make eval PYTHON="$python" WORKSPACE_TMP="$workspace_tmp" TRAINING_ROOT="$training_root" \
          LOAD_RUN="$load_run" OUTPUT="$output" SCENARIO="$scenario"
      ) >>"$evidence/evaluation.log" 2>&1 &
      eval_pid=$!
      qrs_monitor_process "$eval_pid" 2 "$evidence/evaluation-monitor/$scenario.csv" "$evidence/evaluation.log" >"$evidence/evaluation-monitor/$scenario.log" 2>&1 &
      monitor_pid=$!
      process_pattern="qrs_patrol[.]legacy_eval.*--output ${output}"
      qrs_temperature_watchdog "$eval_pid" "$process_pattern" "$evidence/evaluation-monitor/$scenario-thermal-pauses.csv" "$pause_at_c" "$resume_at_c" 2 &
      watchdog_pid=$!
      set +e
      wait "$eval_pid"
      eval_status=$?
      set -e
      kill "$monitor_pid" "$watchdog_pid" 2>/dev/null || true
      wait "$monitor_pid" 2>/dev/null || true
      wait "$watchdog_pid" 2>/dev/null || true
      printf '%s\n' "$eval_status" >"$evidence/evaluation-status/$scenario.status"
      if ((eval_status != 0)); then
        printf 'Evaluation failed: variant=%s seed=%s scenario=%s status=%s\n' "$variant" "$seed" "$scenario" "$eval_status" >&2
        tail -n 80 "$evidence/evaluation.log" >&2
        exit "$eval_status"
      fi
    done
    printf 'DONE-EVAL variant=%s seed=%s\n' "$variant" "$seed"
  done
done
