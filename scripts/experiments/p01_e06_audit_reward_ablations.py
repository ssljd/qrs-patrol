#!/usr/bin/env python3
"""Audit a complete P01 E06 report and its underlying evidence."""

from __future__ import annotations

import argparse
import json
from pathlib import Path
from typing import Any, Dict, List


SCENARIOS = (
    "flat_tracking",
    "slope",
    "stairs",
    "random_terrain",
    "push",
    "low_friction",
)


class AuditError(RuntimeError):
    """Raised when E06 evidence violates the frozen protocol."""


def require(condition: bool, message: str) -> None:
    if not condition:
        raise AuditError(message)


def load_json(path: Path) -> Dict[str, Any]:
    try:
        return json.loads(path.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError) as exc:
        raise AuditError(f"cannot read JSON {path}: {exc}") from exc


def load_jsonl(path: Path) -> List[Dict[str, Any]]:
    try:
        return [json.loads(line) for line in path.read_text(encoding="utf-8").splitlines()]
    except (OSError, json.JSONDecodeError) as exc:
        raise AuditError(f"cannot read JSONL {path}: {exc}") from exc


def audit_report(
    report_path: Path,
    batch_id: str,
    max_temperature_c: int,
    max_vram_mib: int,
) -> Dict[str, int]:
    report = load_json(report_path)
    require(report.get("execution_status") == "succeeded", "execution did not succeed")
    require(report.get("evaluator_status") == "passed", "evaluator did not pass")
    require(report.get("paper_metrics_status") == "not-evaluated", "paper status drift")
    protocol = report.get("protocol", {})
    require(protocol.get("batch_id", batch_id) == batch_id, "report batch ID mismatch")
    require(protocol.get("total_evaluation_runs") == 54, "expected 54 evaluation runs")
    require(protocol.get("total_episodes") == 1080, "expected 1080 episodes")
    require(len(report.get("variants", [])) == 3, "expected three ablation variants")

    episode_count = 0
    failure_count = 0
    selected_runs: List[Path] = []
    for variant in report["variants"]:
        run_paths = [Path(path) for path in variant.get("selected_runs", [])]
        require(len(run_paths) == 3, f"{variant.get('variant')}: expected three selected runs")
        selected_runs.extend(run_paths)
        for run_dir in run_paths:
            require(
                run_dir.name.startswith(f"{batch_id}_s"),
                f"run is outside batch {batch_id}: {run_dir}",
            )
            status_path = run_dir / "evidence/training.status"
            require(status_path.read_text(encoding="utf-8").strip() == "0", f"failed training: {run_dir}")
            checkpoints = list((run_dir / "evidence/training").glob("*/model_300.pt"))
            require(len(checkpoints) == 1, f"expected one final checkpoint: {run_dir}")
            checkpoint_hash = None
            for scenario in SCENARIOS:
                scenario_dir = run_dir / "evidence/evaluation" / scenario
                protocol_record = load_json(scenario_dir / "protocol.json")
                summary = load_json(scenario_dir / "summary.json")
                episodes = load_jsonl(scenario_dir / "episodes.jsonl")
                failures = load_jsonl(scenario_dir / "failures.jsonl")
                require(protocol_record.get("training_updates") is False, f"training enabled: {scenario_dir}")
                require(protocol_record.get("optimizer_state_loaded") is False, f"optimizer loaded: {scenario_dir}")
                require(summary.get("status") == "passed", f"scenario did not pass: {scenario_dir}")
                require(summary.get("episodes") == len(episodes) == 20, f"episode count mismatch: {scenario_dir}")
                require(summary.get("falls") == len(failures), f"failure count mismatch: {scenario_dir}")
                require(sum(bool(item["success"]) for item in episodes) == summary["successes"], f"success count mismatch: {scenario_dir}")
                require(sum(bool(item["fall"]) for item in episodes) == summary["falls"], f"fall count mismatch: {scenario_dir}")
                checkpoint_hash = checkpoint_hash or summary["checkpoint_sha256"]
                require(checkpoint_hash == summary["checkpoint_sha256"], f"checkpoint changed: {run_dir}")
                for failure in failures:
                    trace = failure["terminal_trace"]
                    require(1 <= len(trace) <= 50, f"invalid failure trace length: {scenario_dir}")
                    terminal = trace[-1]
                    require(terminal["base_height_m"] < 0.30, f"failure height drift: {scenario_dir}")
                    require(terminal["body_tilt_deg"] > 45.0, f"failure tilt drift: {scenario_dir}")
                    require(terminal["fall_condition_consecutive_steps"] >= 10, f"failure duration drift: {scenario_dir}")
                episode_count += len(episodes)
                failure_count += len(failures)

    require(episode_count == 1080, f"audited {episode_count} episodes, expected 1080")
    require(report["acceptance"]["failure_trace_records"] == failure_count, "report failure count mismatch")
    require(report["resources"]["peak_observed_temperature_c"] <= max_temperature_c, "temperature limit exceeded")
    require(report["resources"]["peak_sampled_vram_mib"] < max_vram_mib, "VRAM limit exceeded")

    for run_dir in selected_runs:
        for log_name in ("training.log", "evaluation.log"):
            text = (run_dir / "evidence" / log_name).read_text(encoding="utf-8", errors="replace")
            for marker in ("Traceback", "CUDA out of memory", "RuntimeError"):
                require(marker not in text, f"{marker} found in {run_dir / 'evidence' / log_name}")
    return {
        "evaluation_runs": 54,
        "episode_records": episode_count,
        "failure_traces": failure_count,
        "peak_vram_mib": int(report["resources"]["peak_sampled_vram_mib"]),
        "peak_temperature_c": int(report["resources"]["peak_observed_temperature_c"]),
    }


def build_parser() -> argparse.ArgumentParser:
    project_root = Path(__file__).resolve().parents[2]
    default_root = project_root / "runs/P01/e06_ablations"
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--report", type=Path, default=default_root / "e06-summary.json")
    parser.add_argument("--batch-id", default="20261012", help="Training batch in YYYYMMDD form")
    parser.add_argument("--max-temperature-c", type=int, default=85)
    parser.add_argument("--max-vram-mib", type=int, default=8192)
    return parser


def main() -> int:
    args = build_parser().parse_args()
    try:
        result = audit_report(args.report, args.batch_id, args.max_temperature_c, args.max_vram_mib)
    except (AuditError, OSError, KeyError, TypeError, ValueError) as exc:
        print(f"E06_FINAL_AUDIT=FAIL: {exc}")
        return 1
    print("E06_FINAL_AUDIT=PASS")
    print(" ".join(f"{key}={value}" for key, value in result.items()))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
