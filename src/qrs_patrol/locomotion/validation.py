"""Independent acceptance audit for E15 Gazebo locomotion probes."""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import sys
from typing import Any, Dict, Mapping, Optional, Sequence


REQUIRED_SCENARIOS = (
    "suspended",
    "stand",
    "forward",
    "reverse",
    "lateral",
    "yaw",
)


def audit_locomotion_results(
    config: Mapping[str, Any],
    results: Mapping[str, Mapping[str, Any]],
    offline: Optional[Mapping[str, Any]] = None,
) -> Dict[str, Any]:
    """Recompute E15 M0 acceptance instead of trusting probe pass flags."""

    acceptance = config["acceptance"]
    missing = [name for name in REQUIRED_SCENARIOS if name not in results]
    if missing:
        raise ValueError("missing E15 probe results: " + ", ".join(missing))

    checks: Dict[str, bool] = {}
    if offline is not None:
        checks["offline.execution"] = (
            offline.get("experiment_id") == "P01-E08"
            and offline.get("execution_status") == "succeeded"
            and offline.get("evaluator_status") == "passed"
        )
        checks["offline.action_equality"] = (
            float(offline.get("maximum_action_error", float("inf")))
            <= float(acceptance["offline_maximum_action_error"])
        )
    minimum_frequency = float(acceptance["minimum_policy_frequency_hz"])
    # ROS Timer status is sampled in a moving window, so half a hertz is allowed
    # for timestamp quantisation while the configured rate remains exactly 50 Hz.
    measured_frequency_floor = minimum_frequency - 0.5
    maximum_latency = float(acceptance["maximum_policy_p95_latency_ms"])
    for name in REQUIRED_SCENARIOS:
        result = results[name]
        checks[name + ".schema"] = (
            result.get("experiment_id") == "P01-E15-M0"
            and result.get("scenario") == name
            and int(result.get("sample_count", 0)) > 0
        )
        checks[name + ".safe"] = (
            not bool(result.get("safe_stop_seen", True))
            and not str(result.get("safety_reason", ""))
        )
        checks[name + ".frequency"] = (
            float(result.get("steady_state_policy_frequency_hz", 0.0))
            >= measured_frequency_floor
        )
        checks[name + ".latency"] = (
            float(result.get("maximum_policy_p95_latency_ms", float("inf")))
            <= maximum_latency
        )

    suspended = results["suspended"]
    checks["suspended.joint_tracking"] = (
        float(suspended.get("mean_joint_target_error_rad", float("inf")))
        <= float(acceptance["fixed_joint_mean_error_rad"])
    )
    checks["suspended.target_limits"] = bool(
        suspended.get("joint_targets_within_limits", False)
    )

    stand = results["stand"]
    checks["stand.contact"] = int(stand.get("minimum_contact_feet", 0)) >= 1
    checks["stand.xy_drift"] = (
        float(stand.get("maximum_xy_drift_m", float("inf")))
        <= float(acceptance["standing_maximum_xy_drift_m"])
    )
    checks["stand.tilt"] = (
        float(stand.get("maximum_tilt_rad", float("inf")))
        <= float(acceptance["standing_maximum_tilt_rad"])
    )

    forward = results["forward"]
    reverse = results["reverse"]
    lateral = results["lateral"]
    yaw = results["yaw"]
    checks["forward.displacement"] = (
        float(forward.get("local_displacement_x_m", float("-inf")))
        >= float(acceptance["minimum_forward_displacement_m"])
    )
    checks["reverse.displacement"] = (
        float(reverse.get("local_displacement_x_m", float("inf")))
        <= -float(acceptance["minimum_forward_displacement_m"])
    )
    checks["lateral.displacement"] = (
        float(lateral.get("local_displacement_y_m", float("-inf")))
        >= float(acceptance["minimum_lateral_displacement_m"])
    )
    checks["yaw.change"] = (
        float(yaw.get("yaw_change_rad", float("-inf")))
        >= float(acceptance["minimum_yaw_change_rad"])
    )
    for name in ("forward", "reverse", "lateral", "yaw"):
        checks[name + ".contact"] = int(results[name].get("minimum_contact_feet", 0)) >= 1
        checks[name + ".tilt"] = (
            float(results[name].get("maximum_tilt_rad", float("inf")))
            <= float(acceptance["standing_maximum_tilt_rad"])
        )

    failed = sorted(name for name, passed in checks.items() if not passed)
    return {
        "schema_version": 1,
        "experiment_id": "P01-E15-M0",
        "status": "passed" if not failed else "failed",
        "required_scenarios": list(REQUIRED_SCENARIOS),
        "checks": checks,
        "failed_checks": failed,
        "thresholds": {
            "configured_policy_frequency_hz": minimum_frequency,
            "measured_frequency_floor_hz": measured_frequency_floor,
            "maximum_policy_p95_latency_ms": maximum_latency,
        },
    }


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = argparse.ArgumentParser(description="Audit independent E15 probe results")
    parser.add_argument("--config", type=Path, required=True)
    parser.add_argument("--results", type=Path, nargs="+", required=True)
    parser.add_argument("--offline", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    arguments = parser.parse_args(argv)
    if arguments.output.exists():
        parser.error("refusing to overwrite locomotion audit: " + str(arguments.output))
    try:
        import yaml

        config = yaml.safe_load(arguments.config.read_text(encoding="utf-8"))
        offline = json.loads(arguments.offline.read_text(encoding="utf-8"))
        results = {}
        for path in arguments.results:
            result = json.loads(path.read_text(encoding="utf-8"))
            scenario = str(result.get("scenario", ""))
            if scenario in results:
                raise ValueError("duplicate E15 result: " + scenario)
            results[scenario] = result
        audit = audit_locomotion_results(config, results, offline)
        arguments.output.write_text(
            json.dumps(audit, indent=2, sort_keys=True) + "\n", encoding="utf-8"
        )
        print(json.dumps({"status": audit["status"], "failed_checks": audit["failed_checks"]}))
        return 0 if audit["status"] == "passed" else 1
    except (FileNotFoundError, ValueError, KeyError, TypeError) as exc:
        print("ERROR: " + str(exc), file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
