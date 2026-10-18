"""Audit a completed P01 E12 patrol mission."""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import sys
from typing import Optional, Sequence

from qrs_patrol.navigation.mission import audit_mission_summary, load_json, load_route, write_json


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--route", required=True, type=Path)
    parser.add_argument("--summary", required=True, type=Path)
    parser.add_argument("--output", required=True, type=Path)
    args = parser.parse_args(argv)
    try:
        if args.output.exists():
            raise FileExistsError("E12 audit output already exists: " + str(args.output))
        report = audit_mission_summary(load_route(args.route), load_json(args.summary))
        write_json(args.output, report)
    except (FileExistsError, OSError, RuntimeError, ValueError) as exc:
        print(json.dumps({"status": "error", "error": str(exc)}), file=sys.stderr)
        return 1
    print(json.dumps(report, sort_keys=True))
    return 0 if report["evaluator_status"] == "passed" else 1


if __name__ == "__main__":
    raise SystemExit(main())
