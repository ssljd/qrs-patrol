"""Parse stable scalar summaries from legacy rsl_rl console logs."""

import argparse
import json
from pathlib import Path
import re
from statistics import mean
from typing import Any, Dict, List, Optional, Sequence, Tuple


ITERATION = re.compile(r"Learning iteration\s+(\d+)/(\d+)")
FPS = re.compile(r"Computation:\s+(\d+) steps/s")
MEAN_REWARD = re.compile(r"Mean reward:\s+(-?\d+(?:\.\d+)?)")
MEAN_EPISODE_LENGTH = re.compile(r"Mean episode length:\s+(-?\d+(?:\.\d+)?)")
TOTAL_TIMESTEPS = re.compile(r"Total timesteps:\s+(\d+)")
TOTAL_TIME = re.compile(r"Total time:\s+(\d+(?:\.\d+)?)s")


def parse_training_log(path: Path) -> Dict[str, Any]:
    """Return bounded E04 metrics from one complete legacy training log."""

    if not path.is_file():
        raise ValueError(f"training log does not exist: {path}")
    current_iteration: Optional[int] = None
    target_iterations: Optional[int] = None
    observed_iterations: List[int] = []
    rewards: List[Tuple[int, float]] = []
    episode_lengths: List[Tuple[int, float]] = []
    fps_values: List[int] = []
    total_timesteps: Optional[int] = None
    training_seconds: Optional[float] = None

    for line in path.read_text(encoding="utf-8", errors="replace").splitlines():
        match = ITERATION.search(line)
        if match:
            current_iteration = int(match.group(1))
            target_iterations = int(match.group(2))
            observed_iterations.append(current_iteration)
            continue
        match = FPS.search(line)
        if match:
            fps_values.append(int(match.group(1)))
            continue
        match = MEAN_REWARD.search(line)
        if match and current_iteration is not None:
            rewards.append((current_iteration, float(match.group(1))))
            continue
        match = MEAN_EPISODE_LENGTH.search(line)
        if match and current_iteration is not None:
            episode_lengths.append((current_iteration, float(match.group(1))))
            continue
        match = TOTAL_TIMESTEPS.search(line)
        if match:
            total_timesteps = int(match.group(1))
            continue
        match = TOTAL_TIME.search(line)
        if match:
            training_seconds = float(match.group(1))

    if not observed_iterations or target_iterations is None:
        raise ValueError(f"training log has no learning iterations: {path}")
    if not rewards or not episode_lengths or not fps_values:
        raise ValueError(f"training log is missing reward, episode length, or FPS: {path}")
    if total_timesteps is None or training_seconds is None:
        raise ValueError(f"training log is missing final totals: {path}")

    best_iteration, best_reward = max(rewards, key=lambda item: item[1])
    report: Dict[str, Any] = {
        "status": "complete" if observed_iterations[-1] + 1 == target_iterations else "partial",
        "target_iterations": target_iterations,
        "iterations_observed": len(set(observed_iterations)),
        "last_iteration": observed_iterations[-1],
        "final_mean_reward": rewards[-1][1],
        "best_mean_reward": best_reward,
        "best_mean_reward_iteration": best_iteration,
        "final_mean_episode_length": episode_lengths[-1][1],
        "mean_fps": round(mean(fps_values), 2),
        "maximum_fps": max(fps_values),
        "final_total_timesteps": total_timesteps,
        "reported_training_seconds": training_seconds,
        "source_log": str(path.resolve()),
    }
    return report


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = argparse.ArgumentParser(description="summarize a P01 legacy training log")
    parser.add_argument("--log", required=True, type=Path)
    parser.add_argument("--output", required=True, type=Path)
    args = parser.parse_args(argv)
    try:
        report = parse_training_log(args.log)
        if args.output.exists():
            raise FileExistsError(f"metrics output already exists: {args.output}")
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(
            json.dumps(report, indent=2, sort_keys=True) + "\n", encoding="utf-8"
        )
    except (FileExistsError, OSError, ValueError) as exc:
        print(json.dumps({"status": "error", "error": str(exc)}))
        return 1
    print(json.dumps({"status": report["status"], "output": str(args.output.resolve())}))
    return 0 if report["status"] == "complete" else 1


if __name__ == "__main__":
    raise SystemExit(main())
