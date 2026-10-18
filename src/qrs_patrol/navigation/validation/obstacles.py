"""Audit a completed P01 E13 obstacle-avoidance experiment."""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import sys
from typing import Optional, Sequence

from qrs_patrol.navigation.obstacles import audit_results, load_json, load_protocol, write_json


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--protocol", required=True, type=Path)
    parser.add_argument("--results", required=True, type=Path)
    parser.add_argument("--output", required=True, type=Path)
    args = parser.parse_args(argv)
    try:
        if args.output.exists():
            raise FileExistsError("E13 audit output already exists: " + str(args.output))
        report = audit_results(load_protocol(args.protocol), load_json(args.results))
        write_json(args.output, report)
    except (FileExistsError, OSError, RuntimeError, ValueError) as exc:
        print(json.dumps({"status": "error", "error": str(exc)}), file=sys.stderr)
        return 1
    print(json.dumps(report, sort_keys=True))
    return 0 if report["evaluator_status"] == "passed" else 1


if __name__ == "__main__":
    raise SystemExit(main())
