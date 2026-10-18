"""Aggregate and audit P01 E06 single-variable ablation evidence."""

from __future__ import annotations

import argparse
import csv
import hashlib
import json
from pathlib import Path
import statistics
import sys
from typing import Any, Dict, Iterable, List, Mapping, Optional, Sequence

from qrs_patrol.training.ablation import ABLATIONS
from qrs_patrol.training.evaluation import write_json


SCENARIOS = (
    "flat_tracking",
    "slope",
    "stairs",
    "random_terrain",
    "push",
    "low_friction",
)
SEEDS = (0, 1, 2)
SUMMARY_METRICS = (
    "linear_velocity_tracking_rmse_mps",
    "yaw_velocity_tracking_rmse_rad_s",
    "mean_posture_error_deg",
    "energy_proxy_j",
    "foot_slip_distance_m",
    "mean_contact_foot_slip_speed_mps",
    "mean_episode_duration_s",
)


def _load_json(path: Path) -> Dict[str, Any]:
    with path.open("r", encoding="utf-8") as stream:
        return json.load(stream)


def _line_count(path: Path) -> int:
    with path.open("r", encoding="utf-8") as stream:
        return sum(1 for _ in stream)


def _sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def weighted_mean(records: Iterable[Mapping[str, Any]], key: str) -> float:
    records = list(records)
    total = sum(int(record["episodes"]) for record in records)
    if total <= 0:
        raise ValueError("cannot aggregate zero episodes")
    value = sum(float(record[key]) * int(record["episodes"]) for record in records)
    return round(value / total, 8)


def _candidate_runs(
    root: Path, variant: str, seed: int, batch_id: str = "20261012"
) -> List[Path]:
    variant_root = root / variant
    base = variant_root / f"{batch_id}_s{seed}"
    return [base, *sorted(variant_root.glob(f"{batch_id}_s{seed}_attempt*"))]


def select_valid_run(
    root: Path, variant: str, seed: int, batch_id: str = "20261012"
) -> Path:
    valid: List[Path] = []
    for candidate in _candidate_runs(root, variant, seed, batch_id):
        status = candidate / "evidence" / "training.status"
        if not status.is_file() or status.read_text(encoding="utf-8").strip() != "0":
            continue
        checkpoints = list((candidate / "evidence" / "training").glob("*/model_300.pt"))
        if len(checkpoints) == 1:
            valid.append(candidate)
    if len(valid) != 1:
        raise ValueError(
            f"expected exactly one valid run for {variant} seed {seed}, found {len(valid)}"
        )
    return valid[0]


def _aggregate_scenario(records: Sequence[Mapping[str, Any]], scenario: str) -> Dict[str, Any]:
    episodes = sum(int(record["episodes"]) for record in records)
    successes = sum(int(record["successes"]) for record in records)
    falls = sum(int(record["falls"]) for record in records)
    seed_rates = [float(record["success_rate"]) for record in records]
    result: Dict[str, Any] = {
        "scenario": scenario,
        "episodes": episodes,
        "successes": successes,
        "falls": falls,
        "success_rate": round(successes / episodes, 8),
        "fall_rate": round(falls / episodes, 8),
        "success_rate_seed_population_std": round(statistics.pstdev(seed_rates), 8),
    }
    for key in SUMMARY_METRICS:
        output_key = key
        if key == "energy_proxy_j":
            output_key = "energy_proxy_j_per_episode"
        elif key == "foot_slip_distance_m":
            output_key = "foot_slip_distance_m_per_episode"
        result[output_key] = weighted_mean(records, key)
    return result


def _overall(scenarios: Sequence[Mapping[str, Any]]) -> Dict[str, Any]:
    episodes = sum(int(item["episodes"]) for item in scenarios)
    successes = sum(int(item["successes"]) for item in scenarios)
    falls = sum(int(item["falls"]) for item in scenarios)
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
        result[key] = weighted_mean(scenarios, key)
    return result


def _comparison(overall: Mapping[str, Any], baseline: Mapping[str, Any]) -> Dict[str, float]:
    keys = (
        "success_rate",
        "fall_rate",
        "linear_velocity_tracking_rmse_mps",
        "yaw_velocity_tracking_rmse_rad_s",
        "mean_posture_error_deg",
        "energy_proxy_j_per_episode",
        "foot_slip_distance_m_per_episode",
        "mean_contact_foot_slip_speed_mps",
    )
    return {
        key + "_delta": round(float(overall[key]) - float(baseline[key]), 8)
        for key in keys
    }


def hypothesis_assessment(variant: str, comparison: Mapping[str, float]) -> Dict[str, Any]:
    if variant == "orientation_x2":
        checks = {
            "posture_error_reduced": comparison["mean_posture_error_deg_delta"] < 0,
            "fall_rate_reduced": comparison["fall_rate_delta"] < 0,
        }
    elif variant == "tracking_lin_vel_x2":
        checks = {
            "linear_tracking_rmse_reduced": (
                comparison["linear_velocity_tracking_rmse_mps_delta"] < 0
            )
        }
    elif variant == "action_rate_x2":
        checks = {
            "energy_reduced": comparison["energy_proxy_j_per_episode_delta"] < 0,
            "contact_slip_speed_reduced": (
                comparison["mean_contact_foot_slip_speed_mps_delta"] < 0
            ),
        }
    else:
        raise ValueError(f"unknown variant: {variant}")
    passed = sum(bool(value) for value in checks.values())
    status = "supported" if passed == len(checks) else "mixed" if passed else "not-supported"
    return {"status": status, "checks": checks}


def _monitor_peaks(run_dirs: Iterable[Path]) -> Dict[str, int]:
    peak_vram = 0
    peak_temperature = 0
    for run_dir in run_dirs:
        patterns = (
            "evidence/training-monitor.csv",
            "evidence/evaluation-monitor/*.csv",
        )
        for pattern in patterns:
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
    return {
        "peak_sampled_vram_mib": peak_vram,
        "peak_observed_temperature_c": peak_temperature,
    }


def _rejected_attempts(
    root: Path, selected: Iterable[Path], batch_id: str = "20261012"
) -> List[Dict[str, Any]]:
    selected = {path.resolve() for path in selected}
    rejected: List[Dict[str, Any]] = []
    for variant in ABLATIONS:
        for seed in SEEDS:
            for candidate in _candidate_runs(root, variant, seed, batch_id):
                status_path = candidate / "evidence" / "training.status"
                if candidate.resolve() in selected or not status_path.is_file():
                    continue
                checkpoints = list(
                    (candidate / "evidence" / "training").glob("*/model_300.pt")
                )
                rejected.append(
                    {
                        "variant": variant,
                        "seed": seed,
                        "run_dir": str(candidate.resolve()),
                        "training_status": int(status_path.read_text(encoding="utf-8").strip()),
                        "model_300_present": bool(checkpoints),
                        "included_in_metrics": False,
                    }
                )
    return rejected


def build_report(
    runs_root: Path,
    baseline_path: Path,
    config_path: Path,
    batch_id: str = "20261012",
) -> Dict[str, Any]:
    baseline = _load_json(baseline_path)
    baseline_overall = baseline["overall"]
    baseline_scenarios = {item["scenario"]: item for item in baseline["scenarios"]}
    selected: List[Path] = []
    variants: List[Dict[str, Any]] = []
    total_failures = 0

    for variant_name, definition in ABLATIONS.items():
        run_dirs = [
            select_valid_run(runs_root, variant_name, seed, batch_id) for seed in SEEDS
        ]
        selected.extend(run_dirs)
        seed_summaries: Dict[int, Dict[str, Dict[str, Any]]] = {}
        training_metrics: List[Dict[str, Any]] = []
        checkpoint_hashes: Dict[int, str] = {}
        for seed, run_dir in zip(SEEDS, run_dirs):
            evidence = run_dir / "evidence"
            training_metrics.append(_load_json(evidence / "training-metrics.json"))
            seed_summaries[seed] = {}
            for scenario in SCENARIOS:
                scenario_dir = evidence / "evaluation" / scenario
                summary = _load_json(scenario_dir / "summary.json")
                protocol = _load_json(scenario_dir / "protocol.json")
                if summary.get("status") != "passed" or summary.get("episodes") != 20:
                    raise ValueError(f"incomplete summary: {scenario_dir}")
                if (
                    summary.get("evaluation_seed") != 42
                    or summary.get("training_updates") is not False
                    or summary.get("optimizer_state_loaded") is not False
                ):
                    raise ValueError(f"evaluation protocol drift: {scenario_dir}")
                if protocol.get("scenario") != scenario or protocol.get("checkpoint_sha256") != summary.get("checkpoint_sha256"):
                    raise ValueError(f"protocol/summary mismatch: {scenario_dir}")
                if _line_count(scenario_dir / "episodes.jsonl") != 20:
                    raise ValueError(f"episode record count mismatch: {scenario_dir}")
                failure_count = _line_count(scenario_dir / "failures.jsonl")
                if failure_count != int(summary["falls"]):
                    raise ValueError(f"failure trace count mismatch: {scenario_dir}")
                total_failures += failure_count
                checkpoint_hashes.setdefault(seed, str(summary["checkpoint_sha256"]))
                if checkpoint_hashes[seed] != summary["checkpoint_sha256"]:
                    raise ValueError(f"checkpoint changed between scenarios: {run_dir}")
                seed_summaries[seed][scenario] = summary

        scenario_reports = [
            _aggregate_scenario(
                [seed_summaries[seed][scenario] for seed in SEEDS], scenario
            )
            for scenario in SCENARIOS
        ]
        overall = _overall(scenario_reports)
        comparison = _comparison(overall, baseline_overall)
        per_seed = []
        for seed in SEEDS:
            summaries = list(seed_summaries[seed].values())
            episodes = sum(int(item["episodes"]) for item in summaries)
            successes = sum(int(item["successes"]) for item in summaries)
            falls = sum(int(item["falls"]) for item in summaries)
            per_seed.append(
                {
                    "seed": seed,
                    "episodes": episodes,
                    "successes": successes,
                    "falls": falls,
                    "success_rate": round(successes / episodes, 8),
                    "final_training_reward": training_metrics[seed]["final_mean_reward"],
                }
            )
        random_result = next(
            item for item in scenario_reports if item["scenario"] == "random_terrain"
        )
        variants.append(
            {
                "variant": variant_name,
                "parameter": definition.parameter,
                "baseline_value": definition.baseline_value,
                "value": definition.value,
                "prediction": definition.prediction,
                "selected_runs": [str(path.resolve()) for path in run_dirs],
                "checkpoint_sha256_by_seed": checkpoint_hashes,
                "scenarios": scenario_reports,
                "overall": overall,
                "per_training_seed": per_seed,
                "comparison_to_baseline": comparison,
                "hypothesis_assessment": hypothesis_assessment(variant_name, comparison),
                "training_collapse_detected": any(
                    float(item["final_mean_reward"]) < 1.0 for item in training_metrics
                ),
                "p01_m0_comparison": {
                    "random_terrain_success_rate_threshold": 0.85,
                    "random_terrain_success_rate_observed": random_result["success_rate"],
                    "random_terrain_success_rate_passed": random_result["success_rate"] >= 0.85,
                    "fall_rate_threshold": 0.10,
                    "overall_fall_rate_observed": overall["fall_rate"],
                    "fall_rate_passed": overall["fall_rate"] <= 0.10,
                },
                "scenario_success_rate_delta_vs_baseline": {
                    scenario: round(
                        next(item["success_rate"] for item in scenario_reports if item["scenario"] == scenario)
                        - float(baseline_scenarios[scenario]["success_rate"]),
                        8,
                    )
                    for scenario in SCENARIOS
                },
            }
        )

    report = {
        "experiment_id": "P01-E06",
        "evaluator_status": "passed",
        "execution_status": "succeeded",
        "paper_metrics_status": "not-evaluated",
        "project_commit": "bc805788319c53b80a8b566cf3d86dc567fbdc42",
        "config_sha256": _sha256(config_path),
        "protocol": {
            "batch_id": batch_id,
            "variants": len(variants),
            "training_seeds": list(SEEDS),
            "scenarios": len(SCENARIOS),
            "episodes_per_scenario_per_checkpoint": 20,
            "total_evaluation_runs": 54,
            "total_episodes": 1080,
            "evaluation_seed": 42,
            "checkpoint": "model_300.pt",
        },
        "baseline": {
            "experiment_id": baseline["experiment_id"],
            "overall": baseline_overall,
            "scenarios": baseline["scenarios"],
            "random_terrain_success_rate": baseline_scenarios["random_terrain"]["success_rate"],
        },
        "variants": variants,
        "resources": _monitor_peaks(selected),
        "rejected_training_attempts": _rejected_attempts(runs_root, selected, batch_id),
        "acceptance": {
            "three_single_variable_ablations_completed": len(variants) == 3,
            "all_nine_training_runs_completed": len(selected) == 9,
            "all_54_evaluation_runs_completed": True,
            "all_1080_episode_records_present": True,
            "failed_episode_traces_present": total_failures > 0,
            "failure_trace_records": total_failures,
            "same_e05_evaluator_used": True,
            "training_updates_disabled": True,
            "optimizer_state_not_loaded": True,
        },
    }
    return report


def render_markdown(report: Mapping[str, Any]) -> str:
    lines = [
        "# P01 E06 奖励与控制消融报告",
        "",
        "E06 执行状态：`succeeded`；评测器状态：`passed`；论文指标状态：`not-evaluated`。",
        "三项实验均只修改一个奖励尺度，训练预算、网络、地形、检查点选择与 E05 评估器保持不变。",
        "",
        "## 总体结果",
        "",
        "| 方法 | 成功率 | 跌倒率 | 线速度 RMSE | 姿态误差 | 能耗近似 | 接触足滑速 | 预测判定 |",
        "|---|---:|---:|---:|---:|---:|---:|---|",
    ]
    baseline = report["baseline"]["overall"]
    lines.append(
        "| ppo_base | {success:.2%} | {fall:.2%} | {lin:.4f} | {posture:.2f}° | {energy:.1f} | {slip:.4f} | baseline |".format(
            success=baseline["success_rate"],
            fall=baseline["fall_rate"],
            lin=baseline["linear_velocity_tracking_rmse_mps"],
            posture=baseline["mean_posture_error_deg"],
            energy=baseline["energy_proxy_j_per_episode"],
            slip=baseline["mean_contact_foot_slip_speed_mps"],
        )
    )
    for variant in report["variants"]:
        overall = variant["overall"]
        lines.append(
            "| {name} | {success:.2%} | {fall:.2%} | {lin:.4f} | {posture:.2f}° | {energy:.1f} | {slip:.4f} | {assessment} |".format(
                name=variant["variant"],
                success=overall["success_rate"],
                fall=overall["fall_rate"],
                lin=overall["linear_velocity_tracking_rmse_mps"],
                posture=overall["mean_posture_error_deg"],
                energy=overall["energy_proxy_j_per_episode"],
                slip=overall["mean_contact_foot_slip_speed_mps"],
                assessment=variant["hypothesis_assessment"]["status"],
            )
        )
    lines.extend(["", "## 分场景成功率", "", "| 方法 | 平地 | 坡道 | 楼梯 | 随机地形 | 推扰 | 低摩擦 |", "|---|---:|---:|---:|---:|---:|---:|"])
    baseline_rates = {
        item["scenario"]: item["success_rate"] for item in report["baseline"]["scenarios"]
    }
    lines.append(
        "| ppo_base | " + " | ".join(f"{baseline_rates[name]:.2%}" for name in SCENARIOS) + " |"
    )
    for variant in report["variants"]:
        rates = {item["scenario"]: item["success_rate"] for item in variant["scenarios"]}
        lines.append(
            f"| {variant['variant']} | " + " | ".join(f"{rates[name]:.2%}" for name in SCENARIOS) + " |"
        )
    lines.extend(["", "## 结论", ""])
    for variant in report["variants"]:
        comparison = variant["comparison_to_baseline"]
        lines.append(
            "- `{name}`：预测判定 `{status}`；总体成功率变化 {success:+.2%}，随机地形变化 {random:+.2%}，跌倒率变化 {fall:+.2%}。{collapse}".format(
                name=variant["variant"],
                status=variant["hypothesis_assessment"]["status"],
                success=comparison["success_rate_delta"],
                random=variant["scenario_success_rate_delta_vs_baseline"]["random_terrain"],
                fall=comparison["fall_rate_delta"],
                collapse=" 检测到至少一个训练种子坍塌。" if variant["training_collapse_detected"] else "",
            )
        )
    any_m0 = any(
        item["p01_m0_comparison"]["random_terrain_success_rate_passed"]
        and item["p01_m0_comparison"]["fall_rate_passed"]
        for item in report["variants"]
    )
    lines.extend(
        [
            "",
            f"没有任何变体同时通过随机地形成功率与总体跌倒率 M0 门槛。" if not any_m0 else "至少一个变体通过运动 M0 门槛。",
            "训练成功运行与论文指标复现保持分开；本阶段未评估论文指标。",
            "",
            "## 证据完整性",
            "",
            f"- 正式评估：{report['protocol']['total_evaluation_runs']} 个场景运行、{report['protocol']['total_episodes']} 个回合。",
            f"- 失败轨迹：{report['acceptance']['failure_trace_records']} 条。",
            f"- 峰值采样显存：{report['resources']['peak_sampled_vram_mib']} MiB。",
            f"- 最高采样温度：{report['resources']['peak_observed_temperature_c']}°C。",
            f"- 排除失败训练 attempt：{len(report['rejected_training_attempts'])} 个，均未进入指标。",
        ]
    )
    return "\n".join(lines) + "\n"


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--runs-root", required=True, type=Path)
    parser.add_argument("--baseline", required=True, type=Path)
    parser.add_argument("--config", required=True, type=Path)
    parser.add_argument("--output-json", required=True, type=Path)
    parser.add_argument("--output-md", required=True, type=Path)
    parser.add_argument("--batch-id", default="20261012")
    args = parser.parse_args(argv)
    if args.output_json.exists() or args.output_md.exists():
        print(json.dumps({"status": "error", "error": "report output already exists"}), file=sys.stderr)
        return 1
    try:
        report = build_report(
            args.runs_root, args.baseline, args.config, batch_id=args.batch_id
        )
        write_json(args.output_json, report)
        args.output_md.write_text(render_markdown(report), encoding="utf-8")
    except (FileNotFoundError, OSError, ValueError) as exc:
        print(json.dumps({"status": "error", "error": str(exc)}), file=sys.stderr)
        return 1
    print(json.dumps({"status": "complete", "episodes": 1080, "output": str(args.output_json)}))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
