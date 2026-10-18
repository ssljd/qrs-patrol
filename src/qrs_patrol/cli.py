"""Stable repository entry points for P01."""

import argparse
import json
from pathlib import Path
from typing import Optional, Sequence

from qrs_patrol.environment.preflight import EXPECTED_TASK, run_preflight


COMMANDS = ("smoke", "train", "eval", "system", "fault", "report")
REQUIRED_PATHS = (
    "configs/project.yaml",
    "configs/legacy_stack.yaml",
    "configs/experiments/environment_preflight.yaml",
    "configs/experiments/smoke_test.yaml",
    "configs/experiments/capacity_scale.yaml",
    "configs/experiments/ppo_baseline.yaml",
    "configs/experiments/policy_evaluation.json",
    "configs/runtime/system.yaml",
    "interfaces/locomotion.md",
    "fixed_samples/README.md",
    "ros_ws/src/README.md",
)


def repository_root() -> Path:
    return Path(__file__).resolve().parents[2]


def missing_contract_paths(root: Path) -> Sequence[str]:
    return tuple(path for path in REQUIRED_PATHS if not (root / path).exists())


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = argparse.ArgumentParser(description="QRS P01 patrol entry points")
    subparsers = parser.add_subparsers(dest="command", required=True)
    for command in COMMANDS:
        subparsers.add_parser(command)
    preflight = subparsers.add_parser("preflight", help="run the P01 E01 environment gate")
    preflight.add_argument("--output", required=True, type=Path)
    preflight.add_argument("--isaac-gym-root", required=True, type=Path)
    preflight.add_argument("--legged-gym-root", required=True, type=Path)
    preflight.add_argument("--rsl-rl-root", required=True, type=Path)
    preflight.add_argument("--recovery-root", type=Path)
    preflight.add_argument("--task", default=EXPECTED_TASK)
    preflight.add_argument("--minimum-free-disk-gib", type=int, default=20)
    args = parser.parse_args(argv)
    missing = missing_contract_paths(repository_root())
    if missing:
        print(json.dumps({"project": "P01", "status": "invalid", "missing": missing}))
        return 1
    if args.command == "preflight":
        try:
            report = run_preflight(
                output=args.output,
                project_root=repository_root(),
                isaac_gym_root=args.isaac_gym_root,
                legged_gym_root=args.legged_gym_root,
                rsl_rl_root=args.rsl_rl_root,
                recovery_root=args.recovery_root,
                task=args.task,
                minimum_free_disk_gib=args.minimum_free_disk_gib,
            )
        except (FileExistsError, OSError, ValueError) as exc:
            print(json.dumps({"project": "P01", "command": "preflight", "status": "error", "error": str(exc)}))
            return 1
        print(
            json.dumps(
                {
                    "project": "P01",
                    "command": "preflight",
                    "status": report["status"],
                    "output": str(args.output.resolve()),
                }
            )
        )
        return 0 if report["status"] == "passed" else 1
    status = "ready" if args.command in ("smoke", "eval", "system", "fault") else "scaffold"
    print(json.dumps({"project": "P01", "command": args.command, "status": status}))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
