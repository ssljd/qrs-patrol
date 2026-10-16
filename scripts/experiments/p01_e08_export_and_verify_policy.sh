#!/usr/bin/env bash
set -euo pipefail

script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=_p01_experiment_common.sh
source "$script_dir/_p01_experiment_common.sh"
project_root="${PROJECT_ROOT:-$(cd "$script_dir/../.." && pwd)}"
workspace_root="${WORKSPACE_ROOT:-$(cd "$project_root/../.." && pwd)}"
python="${PYTHON:-python3}"
batch_id="${BATCH_ID:-$(date +%Y%m%d)}"
source_root="${SOURCE_ROOT:-$project_root/runs/P01/e07_robustness}"
output_root="${OUTPUT_ROOT:-$project_root/runs/P01/e08_policy}"
workspace_tmp="${WORKSPACE_TMP:-$workspace_root/tmp}"
fixed_samples="${FIXED_SAMPLES:-$project_root/experiments/fixed_samples/e08_dr2_s2_fp32.json}"
legged_commit="${LEGGED_GYM_COMMIT:-8fa29acc6fd1910c3d9659eef6310bdd301cde0a}"
rsl_rl_tag="${RSL_RL_TAG:-v1.0.2}"
dry_run=0

usage() {
  printf '%s\n' \
    'Usage: p01_e08_export_and_verify_policy.sh [--dry-run]' \
    '' \
    'Export the representative E07 DR2/seed-2 checkpoint and run independent CPU verification.' \
    '' \
    'Environment: PYTHON, BATCH_ID, SOURCE_ROOT, OUTPUT_ROOT, WORKSPACE_TMP, FIXED_SAMPLES'
}

case "${1:-}" in
  -h|--help) usage; exit 0 ;;
  --dry-run) dry_run=1 ;;
  "") ;;
  *) qrs_die "unknown argument: $1" ;;
esac
[[ "$batch_id" =~ ^[0-9]{8}$ ]] || qrs_die 'BATCH_ID must use YYYYMMDD'
source_base="$source_root/dr2/${batch_id}_s2"
run_dir="$output_root/$batch_id"
artifact_dir="$run_dir/artifact"
evidence="$run_dir/evidence"

printf 'project_root=%s\nsource_root=%s\nrun_dir=%s\nfixed_samples=%s\npython=%s\n' \
  "$project_root" "$source_root" "$run_dir" "$fixed_samples" "$python"
((dry_run == 0)) || { printf 'Dry run: no export started and no files written.\n'; exit 0; }

command -v nvidia-smi >/dev/null || qrs_die 'nvidia-smi is required for observation capture'
[[ -x "$python" ]] || command -v "$python" >/dev/null || qrs_die "Python not found: $python"
[[ -z "$(git -C "$project_root" status --porcelain)" ]] || qrs_die 'project worktree must be clean before formal E08 export'
[[ "$(git -C "$workspace_root/legged_gym" rev-parse HEAD)" == "$legged_commit" ]] || qrs_die 'legged_gym HEAD does not match the pinned commit'
rsl_rl_expected="$(git -C "$workspace_root/rsl_rl" rev-parse "${rsl_rl_tag}^{commit}")" || qrs_die "cannot resolve rsl_rl tag: $rsl_rl_tag"
[[ "$(git -C "$workspace_root/rsl_rl" rev-parse HEAD)" == "$rsl_rl_expected" ]] || qrs_die "rsl_rl HEAD does not match $rsl_rl_tag"
source_run="$(qrs_find_valid_training_run "$source_base")" || qrs_die 'no valid E07 DR2 seed-2 training run'
training_root="$source_run/evidence/training"
load_run="$(tr -d '[:space:]' <"$source_run/evidence/load-run.txt")"
[[ ! -e "$run_dir" ]] || qrs_die "refusing to overwrite E08 run: $run_dir"
[[ ! -e "$fixed_samples" ]] || qrs_die "refusing to overwrite fixed samples: $fixed_samples"

mkdir -p "$evidence"
cp "$project_root/configs/experiments/e08_policy_export.json" "$evidence/e08_policy_export.json"
{
  printf 'experiment_id=P01-E08\nsource_phase=dr2\nsource_seed=2\nisaac_gym_preview=4\n'
  printf 'project_commit=%s\nlegged_gym_commit=%s\nrsl_rl_commit=%s\n' \
    "$(git -C "$project_root" rev-parse HEAD)" "$legged_commit" "$rsl_rl_expected"
} >"$evidence/experiment-metadata.txt"

qrs_cool_gpu 65 10
set +e
(
  cd "$project_root"
  make export-policy PYTHON="$python" WORKSPACE_TMP="$workspace_tmp" \
    TRAINING_ROOT="$training_root" LOAD_RUN="$load_run" \
    OUTPUT="$artifact_dir" FIXED_SAMPLES="$fixed_samples"
) >"$evidence/export.log" 2>&1
export_status=$?
set -e
printf '%s\n' "$export_status" >"$evidence/export.status"
if ((export_status != 0)); then tail -n 120 "$evidence/export.log" >&2; exit "$export_status"; fi

(
  cd "$project_root"
  make verify-policy PYTHON="$python" WORKSPACE_TMP="$workspace_tmp" \
    MODEL="$artifact_dir/policy.pt" MANIFEST="$artifact_dir/manifest.json" \
    SAMPLES="$artifact_dir/fixed_samples.json" \
    OUTPUT="$evidence/independent-inference.json"
) >"$evidence/inference.log" 2>&1
printf '0\n' >"$evidence/inference.status"
printf 'DONE E08 run=%s\n' "$run_dir"
