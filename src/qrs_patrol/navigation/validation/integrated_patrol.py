"""Audit integrated move_base-to-PPO patrol evidence."""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import sys
from typing import Any, Dict, Mapping, Optional, Sequence

from qrs_patrol.navigation.mission import load_json, load_route, write_json


def audit_integrated_patrol(
    route: Mapping[str, Any],
    summary: Mapping[str, Any],
    probe: Mapping[str, Any],
    expected_policy_sha256: str,
) -> Dict[str, Any]:
    records = list(summary.get("waypoint_records", []))
    succeeded = [item for item in records if item.get("outcome") == "succeeded"]
    checks = {
        "summary_experiment": summary.get("experiment_id") == "P01-E15-M2-PATROL",
        "probe_experiment": probe.get("experiment_id") == "P01-E15-M2-PATROL",
        "route_finished": summary.get("final_state") == "FINISHED",
        "all_waypoints_succeeded": len(succeeded) == len(route["waypoints"]),
        "completion_rate": float(summary.get("route_completion_rate", -1.0)) == 1.0,
        "arrival_position_errors": bool(succeeded)
        and all(
            float(item.get("arrival_error_m", 999.0))
            <= float(route.get("control", {}).get("position_tolerance_m", 0.20)) + 0.02
            for item in succeeded
        ),
        "arrival_heading_errors": bool(succeeded)
        and all(float(item.get("arrival_heading_error_deg", 999.0)) <= 12.0 for item in succeeded),
        "safe": not bool(probe.get("safe_stop_seen", True))
        and not probe.get("safety_reasons"),
        "policy_identity": probe.get("policy_sha256_values") == [expected_policy_sha256],
        "ppo_locomotion_observed": bool(probe.get("locomotion_seen")),
        "move_base_observed": bool(probe.get("move_base_active_seen")),
        "navigation_commands_observed": int(probe.get("navigation_nonzero_count", 0)) >= 20,
        "limited_commands_observed": int(probe.get("limited_nonzero_count", 0)) >= 20,
        "leg_odometry_observed": int(probe.get("odometry_count", 0)) >= 100,
        "amcl_observed": int(probe.get("amcl_count", 0)) >= 10,
        "localization_bound": float(
            probe.get("maximum_localization_position_error_m", 999.0)
        ) <= 0.35,
        "physical_route_motion": float(probe.get("maximum_truth_displacement_m", 0.0)) >= 0.30,
        "returned_near_start": probe.get("final_truth_distance_from_start_m") is not None
        and float(probe["final_truth_distance_from_start_m"]) <= 0.45,
        "height_margin": probe.get("minimum_estimated_base_height_m") is not None
        and float(probe["minimum_estimated_base_height_m"])
        >= float(route.get("control", {}).get("minimum_transient_base_height_m", 0.25)),
    }
    failed = sorted(name for name, passed in checks.items() if not passed)
    return {
        "schema_version": 1,
        "experiment_id": "P01-E15-M2-PATROL",
        "route_id": route["route_id"],
        "checks": checks,
        "failed_checks": failed,
        "status": "passed" if not failed else "failed",
        "waypoint_count": len(route["waypoints"]),
        "successful_waypoint_count": len(succeeded),
    }


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--route", required=True, type=Path)
    parser.add_argument("--summary", required=True, type=Path)
    parser.add_argument("--probe", required=True, type=Path)
    parser.add_argument("--expected-policy-sha256", required=True)
    parser.add_argument("--output", required=True, type=Path)
    arguments = parser.parse_args(argv)
    try:
        if arguments.output.exists():
            raise FileExistsError("integrated patrol audit output already exists: " + str(arguments.output))
        report = audit_integrated_patrol(
            load_route(arguments.route),
            load_json(arguments.summary),
            load_json(arguments.probe),
            arguments.expected_policy_sha256,
        )
        write_json(arguments.output, report)
    except (FileExistsError, OSError, TypeError, ValueError) as exc:
        print(json.dumps({"status": "error", "error": str(exc)}), file=sys.stderr)
        return 1
    print(json.dumps(report, sort_keys=True))
    return 0 if report["status"] == "passed" else 1


if __name__ == "__main__":
    raise SystemExit(main())
