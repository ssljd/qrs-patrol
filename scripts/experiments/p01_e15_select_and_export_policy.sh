#!/usr/bin/env bash
set -euo pipefail

script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=_p01_experiment_common.sh
source "$script_dir/_p01_experiment_common.sh"
project_root="${PROJECT_ROOT:-$(cd "$script_dir/../.." && pwd)}"
workspace_root="${WORKSPACE_ROOT:-$(cd "$project_root/../.." && pwd)}"
workspace_tmp="${WORKSPACE_TMP:-$workspace_root/tmp}"
python="${PYTHON:-/home/sljd/anaconda3/envs/robotics_rl/bin/python}"
batch_id="${BATCH_ID:-20261015-r2}"
source_batch_id="${SOURCE_BATCH_ID:-20261013}"
source_root="${SOURCE_ROOT:-$project_root/runs/P01/e07_robustness}"
output_root="${OUTPUT_ROOT:-$project_root/runs/P01/e15_policy}"
selection="$project_root/configs/experiments/e15_policy_selection.json"
mode="formal"

usage() {
  printf '%s\n' \
    'Usage: p01_e15_select_and_export_policy.sh [--dry-run|--debug]' \
    '' \
    'Export the E15-selected DR2 seed-0 policy and verify it in an independent CPU process.' \
    'All caches and debug output stay beneath WORKSPACE_TMP.' \
    '' \
    'Environment: PYTHON, BATCH_ID, SOURCE_BATCH_ID, SOURCE_ROOT, OUTPUT_ROOT, WORKSPACE_TMP'
}

case "${1:-}" in
  -h|--help) usage; exit 0 ;;
  --dry-run) mode="dry-run" ;;
  --debug) mode="debug" ;;
  "") ;;
  *) qrs_die "unknown argument: $1" ;;
esac
[[ "$batch_id" =~ ^[0-9]{8}(-r[0-9]+)?$ ]] || qrs_die 'BATCH_ID must use YYYYMMDD or YYYYMMDD-rN'
[[ "$source_batch_id" =~ ^[0-9]{8}$ ]] || qrs_die 'SOURCE_BATCH_ID must use YYYYMMDD'

source_base="$source_root/dr2/${source_batch_id}_s0"
source_run="$(qrs_find_valid_training_run "$source_base")" || qrs_die 'no valid E07 DR2 seed-0 training run'
training_root="$source_run/evidence/training"
load_run="$(tr -d '[:space:]' <"$source_run/evidence/load-run.txt")"
checkpoint="$training_root/$load_run/model_300.pt"
formal_run="$output_root/$batch_id"
if [[ "$mode" == "debug" ]]; then
  mkdir -p "$workspace_tmp"
  run_dir="$(mktemp -d "$workspace_tmp/e15-policy-selection-debug.XXXXXX")"
else
  run_dir="$formal_run"
fi
artifact="$run_dir/artifact"
evidence="$run_dir/evidence"
fixed_samples="$evidence/fixed_samples.json"

printf 'project_root=%s\nmode=%s\nrun_dir=%s\nsource_run=%s\npython=%s\n' \
  "$project_root" "$mode" "$run_dir" "$source_run" "$python"
if [[ "$mode" == "dry-run" ]]; then
  printf 'Dry run: no GPU process or files created.\n'
  exit 0
fi

[[ -f "$selection" ]] || qrs_die "selection config is missing: $selection"
[[ -f "$checkpoint" ]] || qrs_die "selected checkpoint is missing: $checkpoint"
[[ -x "$python" ]] || qrs_die "Python is not executable: $python"
command -v nvidia-smi >/dev/null || qrs_die 'nvidia-smi is required'
if [[ "$mode" == "formal" ]]; then
  [[ -z "$(git -C "$project_root" status --porcelain)" ]] || qrs_die 'project worktree must be clean'
  [[ ! -e "$run_dir" ]] || qrs_die "refusing to overwrite E15 policy run: $run_dir"
fi

mkdir -p "$evidence" "$workspace_tmp/cache/torch_extensions" "$workspace_tmp/cache/matplotlib" "$workspace_tmp/pycache"
expected_checkpoint_hash="$(python3 -c 'import json,sys; print(json.load(open(sys.argv[1]))["export"]["expected_checkpoint_sha256"])' "$selection")"
actual_checkpoint_hash="$(sha256sum "$checkpoint" | cut -d' ' -f1)"
[[ "$actual_checkpoint_hash" == "$expected_checkpoint_hash" ]] || qrs_die "selected checkpoint hash drifted: $actual_checkpoint_hash"
cp "$selection" "$evidence/e15_policy_selection.json"
{
  printf 'experiment_id=P01-E15-POLICY-SELECTION\nmode=%s\nsource_phase=dr2\nsource_seed=0\n' "$mode"
  printf 'isaac_gym_preview=4\nproject_commit=%s\n' "$(git -C "$project_root" rev-parse HEAD)"
} >"$evidence/experiment-metadata.txt"

qrs_cool_gpu 65 10
set +e
PATH="$(dirname "$python"):/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin" \
TORCH_EXTENSIONS_DIR="$workspace_tmp/cache/torch_extensions" \
MPLCONFIGDIR="$workspace_tmp/cache/matplotlib" \
PYTHONPYCACHEPREFIX="$workspace_tmp/pycache" \
PYTHONPATH="$project_root/src" \
"$python" -m qrs_patrol.training.export \
  --training-log-root "$training_root" \
  --output "$artifact" \
  --fixed-samples "$fixed_samples" \
  --source-phase dr2 --source-seed 0 --sample-count 64 --e15-candidate \
  --task anymal_c_flat --num_envs 4 --seed 42 --load_run "$load_run" \
  --checkpoint 300 --headless >"$evidence/export.log" 2>&1
export_status=$?
set -e
printf '%s\n' "$export_status" >"$evidence/export.status"
if ((export_status != 0)); then tail -n 120 "$evidence/export.log" >&2; exit "$export_status"; fi

CUDA_VISIBLE_DEVICES= PYTHONPYCACHEPREFIX="$workspace_tmp/pycache" PYTHONPATH="$project_root/src" \
"$python" -m qrs_patrol.locomotion.inference \
  --model "$artifact/policy.pt" --manifest "$artifact/manifest.json" \
  --samples "$artifact/fixed_samples.json" --output "$evidence/independent-inference.json" \
  --warmup 1000 --iterations 10000 --threads 1 >"$evidence/inference.log" 2>&1
printf '0\n' >"$evidence/inference.status"
printf 'DONE E15 policy selection run=%s\n' "$run_dir"
