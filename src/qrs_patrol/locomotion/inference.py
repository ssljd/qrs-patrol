"""Independent CPU-only TorchScript verification and latency benchmark."""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import sys
import time
from typing import Any, Dict, Optional, Sequence

from qrs_patrol.locomotion.contract import percentile, sha256_file


def run(
    model_path: Path,
    manifest_path: Path,
    samples_path: Path,
    output_path: Path,
    warmup_iterations: int,
    timed_iterations: int,
    cpu_threads: int,
) -> Dict[str, Any]:
    if output_path.exists():
        raise FileExistsError("E08 inference output already exists: " + str(output_path))
    if warmup_iterations < 1 or timed_iterations < 1 or cpu_threads < 1:
        raise ValueError("E08 benchmark counts and CPU thread count must be positive")
    import torch

    torch.set_num_threads(cpu_threads)
    manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
    sample_record = json.loads(samples_path.read_text(encoding="utf-8"))
    if sha256_file(model_path) != manifest["policy_sha256"]:
        raise ValueError("E08 policy checksum does not match manifest")
    if sha256_file(samples_path) != manifest["fixed_samples_sha256"]:
        raise ValueError("E08 fixed-sample checksum does not match manifest")
    if sample_record["policy_sha256"] != manifest["policy_sha256"]:
        raise ValueError("E08 fixed samples refer to a different policy")

    training_modules = ("isaacgym", "legged_gym", "rsl_rl")
    training_stack_loaded_before = any(
        name == prefix or name.startswith(prefix + ".")
        for name in sys.modules
        for prefix in training_modules
    )
    policy = torch.jit.load(str(model_path), map_location="cpu").eval()
    observations = torch.tensor(
        [item["raw_observation"] for item in sample_record["samples"]],
        dtype=torch.float32,
    )
    reference_actions = torch.tensor(
        [item["reference_action"] for item in sample_record["samples"]],
        dtype=torch.float32,
    )
    reference_targets = torch.tensor(
        [item["reference_joint_target_rad"] for item in sample_record["samples"]],
        dtype=torch.float32,
    )
    with torch.inference_mode():
        actions = policy(observations)
        targets = policy.joint_targets(observations)
        action_errors = torch.abs(actions - reference_actions)
        target_errors = torch.abs(targets - reference_targets)
        sample = observations[:1]
        for _ in range(warmup_iterations):
            policy(sample)
        latencies_ns = []
        started = time.perf_counter_ns()
        for _ in range(timed_iterations):
            call_started = time.perf_counter_ns()
            policy(sample)
            latencies_ns.append(time.perf_counter_ns() - call_started)
        total_ns = time.perf_counter_ns() - started

    training_stack_loaded_after = any(
        name == prefix or name.startswith(prefix + ".")
        for name in sys.modules
        for prefix in training_modules
    )
    acceptance_cfg = manifest["acceptance"]
    maximum_action_error = float(torch.max(action_errors).item())
    mean_action_error = float(torch.mean(action_errors).item())
    maximum_target_error = float(torch.max(target_errors).item())
    p50_ms = percentile(latencies_ns, 0.50) / 1e6
    p95_ms = percentile(latencies_ns, 0.95) / 1e6
    p99_ms = percentile(latencies_ns, 0.99) / 1e6
    mean_ms = (total_ns / timed_iterations) / 1e6
    frequency_hz = timed_iterations / (total_ns / 1e9)
    independent = not training_stack_loaded_before and not training_stack_loaded_after
    checks = {
        "action_error_within_tolerance": maximum_action_error
        <= float(acceptance_cfg["maximum_action_error"]),
        "joint_target_error_within_tolerance": maximum_target_error
        <= float(acceptance_cfg["maximum_action_error"]),
        "batch1_frequency_m0": frequency_hz
        >= float(acceptance_cfg["minimum_batch1_frequency_hz"]),
        "batch1_frequency_m1": frequency_hz
        >= float(acceptance_cfg["target_batch1_frequency_hz"]),
        "batch1_p95_latency_m0": p95_ms
        <= float(acceptance_cfg["maximum_batch1_p95_latency_ms"]),
        "independent_of_training_stack": independent,
    }
    report: Dict[str, Any] = {
        "experiment_id": "P01-E08",
        "execution_status": "succeeded",
        "evaluator_status": "passed" if all(checks.values()) else "failed",
        "paper_metrics_status": "not-evaluated",
        "device": "cpu",
        "cpu_threads": cpu_threads,
        "samples": int(observations.shape[0]),
        "maximum_action_error": maximum_action_error,
        "mean_action_error": mean_action_error,
        "maximum_joint_target_error": maximum_target_error,
        "latency": {
            "warmup_iterations": warmup_iterations,
            "timed_iterations": timed_iterations,
            "batch_size": 1,
            "mean_ms": mean_ms,
            "p50_ms": p50_ms,
            "p95_ms": p95_ms,
            "p99_ms": p99_ms,
            "maximum_ms": max(latencies_ns) / 1e6,
            "frequency_hz": frequency_hz,
        },
        "training_stack_modules_loaded": training_stack_loaded_after,
        "acceptance": checks,
    }
    output_path.parent.mkdir(parents=True, exist_ok=True)
    output_path.write_text(
        json.dumps(report, indent=2, sort_keys=True) + "\n", encoding="utf-8"
    )
    return report


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--model", required=True, type=Path)
    parser.add_argument("--manifest", required=True, type=Path)
    parser.add_argument("--samples", required=True, type=Path)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--warmup", required=True, type=int)
    parser.add_argument("--iterations", required=True, type=int)
    parser.add_argument("--threads", required=True, type=int)
    args = parser.parse_args(argv)
    try:
        report = run(
            args.model,
            args.manifest,
            args.samples,
            args.output,
            args.warmup,
            args.iterations,
            args.threads,
        )
    except (FileExistsError, FileNotFoundError, OSError, RuntimeError, ValueError) as exc:
        print(json.dumps({"status": "error", "error": str(exc)}), file=sys.stderr)
        return 1
    print(json.dumps(report, sort_keys=True))
    return 0 if report["evaluator_status"] == "passed" else 1


if __name__ == "__main__":
    raise SystemExit(main())
