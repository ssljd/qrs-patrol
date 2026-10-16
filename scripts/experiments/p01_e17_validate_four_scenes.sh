#!/usr/bin/env bash
set -euo pipefail

script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
project_root="${PROJECT_ROOT:-$(cd "$script_dir/../.." && pwd)}"
workspace_root="${WORKSPACE_ROOT:-$(cd "$project_root/../.." && pwd)}"
workspace_tmp="${WORKSPACE_TMP:-$workspace_root/tmp}"
batch_id="${BATCH_ID:-$(date +%Y%m%d)}"
python_bin="${PYTHON:-python3}"
mode="${1:---help}"

usage() {
  printf '%s\n' \
    'Usage: p01_e17_validate_four_scenes.sh --dry-run' \
    '       p01_e17_validate_four_scenes.sh --audit RESULTS_JSON' \
    '' \
    'Plan or independently audit the P01 E17 four-scene M0 campaign.' \
    'The collector must write the frozen episode schema described in docs/ACCEPTANCE.md.' \
    'Environment: BATCH_ID, WORKSPACE_TMP, PYTHON'
}

case "$mode" in
  -h|--help)
    usage
    exit 0
    ;;
  --dry-run)
    PYTHONPATH="$project_root/src" "$python_bin" -m qrs_patrol.benchmark plan --tier M0
    exit 0
    ;;
  --audit)
    results="${2:-}"
    [[ -n "$results" && -f "$results" ]] || {
      printf 'ERROR: --audit requires an existing results JSON file\n' >&2
      exit 64
    }
    ;;
  *)
    printf 'ERROR: unknown argument: %s\n' "$mode" >&2
    usage >&2
    exit 64
    ;;
esac

[[ "$batch_id" =~ ^[0-9]{8}(-r[0-9]+)?$ ]] || {
  printf 'ERROR: invalid BATCH_ID\n' >&2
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

{
  printf 'experiment_id=P01-E17\n'
  printf 'tier=M0\n'
  printf 'project_commit=%s\n' "$(git -C "$project_root" rev-parse HEAD)"
  printf 'results_source=%s\n' "$(realpath "$results")"
  printf 'intermediate_root=%s\n' "$workspace_tmp"
} >"$evidence/experiment-metadata.txt"

if PYTHONPATH="$project_root/src" "$python_bin" -m qrs_patrol.benchmark audit \
    --results "$evidence/campaign-results.json" --output "$evidence/e17-audit.json" \
    >"$evidence/e17-audit.log" 2>&1; then
  printf '0\n' >"$evidence/e17-audit.status"
else
  printf '1\n' >"$evidence/e17-audit.status"
  cat "$evidence/e17-audit.log" >&2
  exit 1
fi
printf 'DONE E17 audit=%s\n' "$run_dir"
