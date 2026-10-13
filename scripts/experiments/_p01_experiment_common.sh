#!/usr/bin/env bash

# Shared process, GPU monitoring, and run-selection helpers for P01 scripts.

qrs_die() {
  printf 'ERROR: %s\n' "$*" >&2
  exit 64
}

qrs_gpu_temperature() {
  nvidia-smi --query-gpu=temperature.gpu --format=csv,noheader,nounits 2>/dev/null |
    head -n 1 | tr -d '[:space:]'
}

qrs_cool_gpu() {
  local target_c="$1"
  local interval_s="$2"
  local temperature
  while true; do
    temperature="$(qrs_gpu_temperature)"
    if [[ "$temperature" =~ ^[0-9]+$ ]] && ((temperature <= target_c)); then
      printf 'GPU cooled to %s C\n' "$temperature"
      return
    fi
    printf 'COOLDOWN temperature=%s C target<=%s C\n' "${temperature:-unknown}" "$target_c"
    sleep "$interval_s"
  done
}

qrs_find_valid_training_run() {
  local base="$1"
  local candidate status checkpoints
  local -a candidates=("$base")
  shopt -s nullglob
  candidates+=("${base}"_attempt*)
  shopt -u nullglob
  for candidate in "${candidates[@]}"; do
    status="$candidate/evidence/training.status"
    [[ -f "$status" ]] || continue
    [[ "$(tr -d '[:space:]' <"$status")" == "0" ]] || continue
    checkpoints="$(find "$candidate/evidence/training" -type f -name model_300.pt -print 2>/dev/null)"
    if [[ "$(printf '%s\n' "$checkpoints" | sed '/^$/d' | wc -l)" -eq 1 ]]; then
      printf '%s\n' "$candidate"
      return 0
    fi
  done
  return 1
}

qrs_monitor_process() {
  local pid="$1"
  local interval_s="$2"
  local output="$3"
  local log_file="${4:-}"
  local timestamp process_row state cpu rss gpu_rows index util used total temp
  mkdir -p "$(dirname "$output")"
  if [[ ! -f "$output" ]]; then
    printf 'timestamp_utc,pid,process_state,cpu_percent,rss_mib,gpu_index,gpu_util_percent,gpu_memory_used_mib,gpu_memory_total_mib,temperature_c\n' >"$output"
  fi
  while kill -0 "$pid" 2>/dev/null; do
    timestamp="$(date -u +%Y-%m-%dT%H:%M:%SZ)"
    process_row="$(ps -p "$pid" -o stat=,%cpu=,rss= 2>/dev/null || true)"
    if [[ -n "$process_row" ]]; then
      read -r state cpu rss <<<"$process_row"
      rss="$(awk -v kb="$rss" 'BEGIN {printf "%.1f", kb / 1024}')"
      gpu_rows="$(nvidia-smi --query-gpu=index,utilization.gpu,memory.used,memory.total,temperature.gpu --format=csv,noheader,nounits 2>/dev/null || true)"
      if [[ -z "$gpu_rows" ]]; then
        printf '%s,%s,%s,%s,%s,n/a,n/a,n/a,n/a,n/a\n' "$timestamp" "$pid" "$state" "$cpu" "$rss" >>"$output"
      else
        while IFS=, read -r index util used total temp; do
          printf '%s,%s,%s,%s,%s,%s,%s,%s,%s,%s\n' \
            "$timestamp" "$pid" "$state" "$cpu" "$rss" \
            "${index// /}" "${util// /}" "${used// /}" "${total// /}" "${temp// /}" >>"$output"
        done <<<"$gpu_rows"
      fi
      if [[ -n "$log_file" ]]; then
        grep -Ei 'reward|loss|iteration|fps|episode|success' "$log_file" | tail -n 1 || true
      fi
    fi
    sleep "$interval_s"
  done
}

qrs_temperature_watchdog() {
  local wrapper_pid="$1"
  local process_pattern="$2"
  local output="$3"
  local pause_at_c="$4"
  local resume_at_c="$5"
  local interval_s="$6"
  local child_pid=""
  local temperature

  mkdir -p "$(dirname "$output")"
  printf 'timestamp_utc,temperature_c,action,pid\n' >"$output"
  for _ in $(seq 1 30); do
    child_pid="$(pgrep -f -- "$process_pattern" | head -n 1 || true)"
    [[ -n "$child_pid" ]] && break
    kill -0 "$wrapper_pid" 2>/dev/null || return 0
    sleep 1
  done
  if [[ -z "$child_pid" ]]; then
    printf '%s,unknown,process-not-found,none\n' "$(date -u +%Y-%m-%dT%H:%M:%SZ)" >>"$output"
    return 4
  fi

  trap 'kill -CONT "$child_pid" 2>/dev/null || true' EXIT
  trap 'exit 0' INT TERM
  while kill -0 "$wrapper_pid" 2>/dev/null; do
    temperature="$(qrs_gpu_temperature)"
    if [[ "$temperature" =~ ^[0-9]+$ ]] && ((temperature >= pause_at_c)); then
      kill -STOP "$child_pid"
      printf '%s,%s,pause,%s\n' "$(date -u +%Y-%m-%dT%H:%M:%SZ)" "$temperature" "$child_pid" >>"$output"
      while kill -0 "$wrapper_pid" 2>/dev/null; do
        sleep "$interval_s"
        temperature="$(qrs_gpu_temperature)"
        [[ "$temperature" =~ ^[0-9]+$ ]] || continue
        printf '%s,%s,cooling,%s\n' "$(date -u +%Y-%m-%dT%H:%M:%SZ)" "$temperature" "$child_pid" >>"$output"
        ((temperature <= resume_at_c)) && break
      done
      kill -CONT "$child_pid" 2>/dev/null || true
      printf '%s,%s,resume,%s\n' "$(date -u +%Y-%m-%dT%H:%M:%SZ)" "${temperature:-unknown}" "$child_pid" >>"$output"
    fi
    sleep "$interval_s"
  done
  trap - INT TERM
}
