#!/usr/bin/env bash
set -euo pipefail

script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=_p01_experiment_common.sh
source "$script_dir/_p01_experiment_common.sh"

usage() {
  printf '%s\n' \
    'Usage: p01_e04_monitor_training_temperature.sh WRAPPER_PID SEED RUN_NAME OUTPUT' \
    '' \
    'Monitor an E04 training child and pause it when the GPU reaches the thermal limit.' \
    'Environment: PAUSE_AT_C=82 RESUME_AT_C=70 SAMPLE_INTERVAL_S=2'
}

if [[ "${1:-}" == "-h" || "${1:-}" == "--help" ]]; then
  usage
  exit 0
fi
if (($# != 4)); then
  usage >&2
  exit 64
fi

wrapper_pid="$1"
seed="$2"
run_name="$3"
output="$4"
pause_at_c="${PAUSE_AT_C:-82}"
resume_at_c="${RESUME_AT_C:-70}"
interval_s="${SAMPLE_INTERVAL_S:-2}"

[[ "$wrapper_pid" =~ ^[1-9][0-9]*$ ]] || qrs_die 'WRAPPER_PID must be positive'
[[ "$seed" =~ ^[0-9]+$ ]] || qrs_die 'SEED must be a non-negative integer'
((resume_at_c < pause_at_c)) || qrs_die 'RESUME_AT_C must be lower than PAUSE_AT_C'

pattern="qrs_patrol[.]legacy train.*--seed ${seed} .*--run_name ${run_name}"
qrs_temperature_watchdog "$wrapper_pid" "$pattern" "$output" "$pause_at_c" "$resume_at_c" "$interval_s"
