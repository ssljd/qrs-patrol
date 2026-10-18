"""Aggregate and audit P01 E07 staged robustness experiments."""

from __future__ import annotations

import argparse
import csv
import hashlib
import json
from pathlib import Path
import statistics
import sys
from typing import Any, Dict, Iterable, List, Mapping, Optional, Sequence

from qrs_patrol.training.reports.ablation import SCENARIOS, SUMMARY_METRICS, weighted_mean
from qrs_patrol.training.evaluation import write_json
from qrs_patrol.training.robustness import ROBUST_STAGES


SEEDS = (0, 1, 2)
STRESS_SCENARIOS = ("slope", "stairs", "random_terrain", "push", "low_friction")


def load_json(path: Path) -> Dict[str, Any]:
    with path.open("r", encoding="utf-8") as stream:
        return json.load(stream)


def sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def line_count(path: Path) -> int:
    with path.open("r", encoding="utf-8") as stream:
        return sum(1 for _ in stream)


def candidate_runs(root: Path, phase: str, seed: int, batch_id: str) -> List[Path]:
    base = root / phase / f"{batch_id}_s{seed}"
    return [base, *sorted(base.parent.glob(f"{batch_id}_s{seed}_attempt*"))]


def select_valid_run(root: Path, phase: str, seed: int, batch_id: str) -> Path:
    valid = []
    for candidate in candidate_runs(root, phase, seed, batch_id):
        status = candidate / "evidence/training.status"
        if not status.is_file() or status.read_text(encoding="utf-8").strip() != "0":
            continue
        checkpoints = list((candidate / "evidence/training").glob("*/model_300.pt"))
        if len(checkpoints) == 1:
            valid.append(candidate)
    if len(valid) != 1:
        raise ValueError(
            f"expected one valid E07 run for {phase} seed {seed}, found {len(valid)}"
        )
    return valid[0]


def aggregate_scenario(records: Sequence[Mapping[str, Any]], scenario: str) -> Dict[str, Any]:
    episodes = sum(int(record["episodes"]) for record in records)
    successes = sum(int(record["successes"]) for record in records)
    falls = sum(int(record["falls"]) for record in records)
    result: Dict[str, Any] = {
        "scenario": scenario,
        "episodes": episodes,
        "successes": successes,
        "falls": falls,
        "success_rate": round(successes / episodes, 8),
        "fall_rate": round(falls / episodes, 8),
        "success_rate_seed_population_std": round(
            statistics.pstdev(float(record["success_rate"]) for record in records), 8
        ),
    }
    for key in SUMMARY_METRICS:
        output_key = (
            "energy_proxy_j_per_episode"
            if key == "energy_proxy_j"
            else "foot_slip_distance_m_per_episode"
            if key == "foot_slip_distance_m"
            else key
        )
        result[output_key] = weighted_mean(records, key)
    return result


def aggregate_overall(records: Sequence[Mapping[str, Any]]) -> Dict[str, Any]:
    episodes = sum(int(record["episodes"]) for record in records)
    successes = sum(int(record["successes"]) for record in records)
    falls = sum(int(record["falls"]) for record in records)
    result: Dict[str, Any] = {
        "episodes": episodes,
        "successes": successes,
        "falls": falls,
        "success_rate": round(successes / episodes, 8),
        "fall_rate": round(falls / episodes, 8),
    }
    for key in (
        "linear_velocity_tracking_rmse_mps",
        "yaw_velocity_tracking_rmse_rad_s",
        "mean_posture_error_deg",
        "energy_proxy_j_per_episode",
        "foot_slip_distance_m_per_episode",
        "mean_contact_foot_slip_speed_mps",
        "mean_episode_duration_s",
    ):
        result[key] = weighted_mean(records, key)
    return result


def monitor_peaks(run_dirs: Iterable[Path]) -> Dict[str, int]:
    peak_vram = 0
    peak_temperature = 0
    for run_dir in run_dirs:
        for pattern in ("evidence/training-monitor.csv", "evidence/evaluation-monitor/*.csv"):
            for path in run_dir.glob(pattern):
                if "thermal-pauses" in path.name:
                    continue
                with path.open("r", encoding="utf-8", newline="") as stream:
                    for row in csv.DictReader(stream):
                        try:
                            peak_vram = max(peak_vram, int(row["gpu_memory_used_mib"]))
                            peak_temperature = max(peak_temperature, int(row["temperature_c"]))
                        except (KeyError, TypeError, ValueError):
                            continue
    return {"peak_sampled_vram_mib": peak_vram, "peak_observed_temperature_c": peak_temperature}


def experiment_commit(run_dir: Path) -> str:
    metadata = run_dir / "evidence/experiment-metadata.txt"
    for line in metadata.read_text(encoding="utf-8").splitlines():
        if line.startswith("project_commit="):
            return line.split("=", 1)[1]
    raise ValueError(f"project commit missing: {metadata}")


def build_report(
    runs_root: Path, baseline_path: Path, config_path: Path, batch_id: str
) -> Dict[str, Any]:
    config = load_json(config_path)
    if config.get("stages") != list(ROBUST_STAGES):
        raise ValueError("E07 config stages do not match the implementation")
    if config.get("training") != {
        "environments": 2048,
        "learning_iterations": 300,
        "seeds": list(SEEDS),
        "checkpoint": 300,
        "headless": True,
    }:
        raise ValueError("E07 training config has drifted from the formal protocol")
    baseline = load_json(baseline_path)
    baseline_scenarios = {item["scenario"]: item for item in baseline["scenarios"]}
    baseline_stress = aggregate_overall(
        [baseline_scenarios[scenario] for scenario in STRESS_SCENARIOS]
    )
    selected: List[Path] = []
    phase_reports: List[Dict[str, Any]] = []
    total_failures = 0

    for phase_name, definition in ROBUST_STAGES.items():
        run_dirs = [select_valid_run(runs_root, phase_name, seed, batch_id) for seed in SEEDS]
        selected.extend(run_dirs)
        seed_summaries: Dict[int, Dict[str, Dict[str, Any]]] = {}
        training_metrics = []
        for seed, run_dir in zip(SEEDS, run_dirs):
            evidence = run_dir / "evidence"
            protocol = load_json(evidence / "training/e07-protocol.json")
            if protocol["method"] != phase_name or protocol["seed"] != seed:
                raise ValueError(f"training protocol mismatch: {run_dir}")
            training_metrics.append(load_json(evidence / "training-metrics.json"))
            seed_summaries[seed] = {}
            checkpoint_hash = None
            for scenario in SCENARIOS:
                scenario_dir = evidence / "evaluation" / scenario
                summary = load_json(scenario_dir / "summary.json")
                evaluation_protocol = load_json(scenario_dir / "protocol.json")
                if summary.get("status") != "passed" or summary.get("episodes") != 20:
                    raise ValueError(f"incomplete E07 evaluation: {scenario_dir}")
                if (
                    summary.get("evaluation_seed") != 42
                    or summary.get("training_updates") is not False
                    or summary.get("optimizer_state_loaded") is not False
                ):
                    raise ValueError(f"evaluation protocol drift: {scenario_dir}")
                if (
                    evaluation_protocol.get("scenario") != scenario
                    or evaluation_protocol.get("training_updates") is not False
                    or evaluation_protocol.get("checkpoint_sha256")
                    != summary.get("checkpoint_sha256")
                ):
                    raise ValueError(f"protocol/summary mismatch: {scenario_dir}")
                if line_count(scenario_dir / "episodes.jsonl") != 20:
                    raise ValueError(f"episode count mismatch: {scenario_dir}")
                failures = line_count(scenario_dir / "failures.jsonl")
                if failures != int(summary["falls"]):
                    raise ValueError(f"failure trace count mismatch: {scenario_dir}")
                total_failures += failures
                checkpoint_hash = checkpoint_hash or summary["checkpoint_sha256"]
                if checkpoint_hash != summary["checkpoint_sha256"]:
                    raise ValueError(f"checkpoint changed across scenarios: {run_dir}")
                seed_summaries[seed][scenario] = summary

        scenarios = [
            aggregate_scenario([seed_summaries[seed][scenario] for seed in SEEDS], scenario)
            for scenario in SCENARIOS
        ]
        overall = aggregate_overall(scenarios)
        stress = aggregate_overall(
            [item for item in scenarios if item["scenario"] in STRESS_SCENARIOS]
        )
        flat = next(item for item in scenarios if item["scenario"] == "flat_tracking")
        normal_drop = float(baseline_scenarios["flat_tracking"]["success_rate"]) - float(flat["success_rate"])
        phase_reports.append(
            {
                "phase": phase_name,
                "prediction": definition.prediction,
                "selected_runs": [str(path.resolve()) for path in run_dirs],
                "scenarios": scenarios,
                "overall": overall,
                "stress_overall": stress,
                "normal_success_drop_points": round(normal_drop * 100.0, 6),
                "normal_success_preserved": normal_drop <= 0.05,
                "mean_final_training_reward": round(
                    sum(float(item["final_mean_reward"]) for item in training_metrics) / len(training_metrics), 8
                ),
                "random_terrain_m0_passed": next(
                    item for item in scenarios if item["scenario"] == "random_terrain"
                )["success_rate"] >= 0.85,
                "fall_rate_m0_passed": overall["fall_rate"] <= 0.10,
            }
        )

    for index, phase in enumerate(phase_reports):
        previous = baseline["overall"] if index == 0 else phase_reports[index - 1]["overall"]
        previous_stress = (
            baseline_stress
            if index == 0
            else phase_reports[index - 1]["stress_overall"]
        )
        phase["delta_vs_previous"] = {
            "success_rate": round(phase["overall"]["success_rate"] - previous["success_rate"], 8),
            "fall_rate": round(phase["overall"]["fall_rate"] - previous["fall_rate"], 8),
            "stress_success_rate": round(
                phase["stress_overall"]["success_rate"]
                - previous_stress["success_rate"],
                8,
            ),
        }

    commits = sorted({experiment_commit(path) for path in selected})
    if len(commits) != 1:
        raise ValueError(f"E07 runs used multiple project commits: {commits}")
    rejected = []
    selected_resolved = {path.resolve() for path in selected}
    for phase in ROBUST_STAGES:
        for seed in SEEDS:
            for candidate in candidate_runs(runs_root, phase, seed, batch_id):
                status = candidate / "evidence/training.status"
                if candidate.resolve() in selected_resolved or not status.is_file():
                    continue
                rejected.append({"phase": phase, "seed": seed, "run_dir": str(candidate.resolve()), "training_status": status.read_text(encoding="utf-8").strip()})

    return {
        "experiment_id": "P01-E07",
        "execution_status": "succeeded",
        "evaluator_status": "passed",
        "paper_metrics_status": "not-evaluated",
        "project_commit": commits[0],
        "config_sha256": sha256(config_path),
        "protocol": {
            "batch_id": batch_id,
            "phases": list(ROBUST_STAGES),
            "training_seeds": list(SEEDS),
            "evaluation_scenarios": list(SCENARIOS),
            "total_training_runs": 12,
            "total_evaluation_runs": 72,
            "total_episodes": 1440,
        },
        "baseline": baseline,
        "phases": phase_reports,
        "resources": monitor_peaks(selected),
        "rejected_training_attempts": rejected,
        "acceptance": {
            "all_training_runs_completed": len(selected) == 12,
            "all_evaluation_runs_completed": True,
            "normal_success_preserved_by_all_phases": all(item["normal_success_preserved"] for item in phase_reports),
            "all_randomized_phases_improved_stress_success": all(
                item["delta_vs_previous"]["stress_success_rate"] > 0
                for item in phase_reports[1:]
            ),
            "any_phase_reached_m0": any(item["random_terrain_m0_passed"] and item["fall_rate_m0_passed"] for item in phase_reports),
            "failure_trace_records": total_failures,
        },
    }


def render_markdown(report: Mapping[str, Any]) -> str:
    lines = [
        "# P01 E07 鲁棒训练与压力测试报告",
        "",
        "执行状态：`succeeded`；评测状态：`passed`；论文指标：`not-evaluated`。",
        "",
        "| 阶段 | 总体成功率 | 压力成功率 | 跌倒率 | 平地成功率下降 | 随机地形 M0 | 跌倒 M0 |",
        "|---|---:|---:|---:|---:|---|---|",
    ]
    for phase in report["phases"]:
        lines.append(
            "| {name} | {overall:.2%} | {stress:.2%} | {fall:.2%} | {drop:.2f}pp | {random} | {fall_m0} |".format(
                name=phase["phase"], overall=phase["overall"]["success_rate"],
                stress=phase["stress_overall"]["success_rate"], fall=phase["overall"]["fall_rate"],
                drop=phase["normal_success_drop_points"], random="PASS" if phase["random_terrain_m0_passed"] else "FAIL",
                fall_m0="PASS" if phase["fall_rate_m0_passed"] else "FAIL",
            )
        )
    lines.extend(
        [
            "",
            "## 证据",
            "",
            f"- 正式训练：{report['protocol']['total_training_runs']} 次。",
            f"- 正式评测：{report['protocol']['total_evaluation_runs']} 次、{report['protocol']['total_episodes']} 回合。",
            f"- 失败轨迹：{report['acceptance']['failure_trace_records']} 条。",
            f"- 峰值显存：{report['resources']['peak_sampled_vram_mib']} MiB；最高温度：{report['resources']['peak_observed_temperature_c']}°C。",
            f"- 是否有阶段通过运动 M0：{report['acceptance']['any_phase_reached_m0']}。",
        ]
    )
    return "\n".join(lines) + "\n"


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--runs-root", required=True, type=Path)
    parser.add_argument("--baseline", required=True, type=Path)
    parser.add_argument("--config", required=True, type=Path)
    parser.add_argument("--batch-id", required=True)
    parser.add_argument("--output-json", required=True, type=Path)
    parser.add_argument("--output-md", required=True, type=Path)
    args = parser.parse_args(argv)
    if args.output_json.exists() or args.output_md.exists():
        print(json.dumps({"status": "error", "error": "report output already exists"}), file=sys.stderr)
        return 1
    try:
        report = build_report(args.runs_root, args.baseline, args.config, args.batch_id)
        write_json(args.output_json, report)
        args.output_md.write_text(render_markdown(report), encoding="utf-8")
    except (FileNotFoundError, OSError, KeyError, TypeError, ValueError) as exc:
        print(json.dumps({"status": "error", "error": str(exc)}), file=sys.stderr)
        return 1
    print(json.dumps({"status": "complete", "episodes": 1440, "output": str(args.output_json)}))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
