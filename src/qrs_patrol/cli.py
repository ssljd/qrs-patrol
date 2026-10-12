"""Stable repository entry points for P01."""

import argparse
import json
from pathlib import Path
from typing import Optional, Sequence


COMMANDS = ("smoke", "train", "eval", "system", "fault", "report")
REQUIRED_PATHS = (
    "configs/project.yaml",
    "configs/legacy_stack.yaml",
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
    parser.add_argument("command", choices=COMMANDS)
    args = parser.parse_args(argv)
    missing = missing_contract_paths(repository_root())
    if missing:
        print(json.dumps({"project": "P01", "status": "invalid", "missing": missing}))
        return 1
    status = "ready" if args.command == "smoke" else "scaffold"
    print(json.dumps({"project": "P01", "command": args.command, "status": status}))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
