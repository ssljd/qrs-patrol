"""Frozen protocol and independent audit for E15 M1 terrain trials."""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import sys
from typing import Any, Dict, Mapping, Optional, Sequence
import xml.etree.ElementTree as ET


TERRAIN_SCENARIOS = ("slope", "stairs", "low_friction")


def load_terrain_protocol(path: Path) -> Dict[str, Any]:
    import yaml

    protocol = yaml.safe_load(path.read_text(encoding="utf-8"))
    if protocol.get("experiment_id") != "P01-E15-M1-TERRAIN":
        raise ValueError("terrain protocol has the wrong experiment_id")
    if protocol.get("lower_level_controller") not in ("position", "pd", "actuator_network"):
        raise ValueError("terrain protocol has an unsupported lower-level controller")
    scenarios = protocol.get("scenarios", {})
    if tuple(scenarios) != TERRAIN_SCENARIOS:
        raise ValueError("terrain protocol must freeze slope, stairs, and low_friction")
    for name, scenario in scenarios.items():
        command = scenario.get("command", ())
        spawn = scenario.get("spawn", ())
        if len(command) != 3 or not all(math.isfinite(float(value)) for value in command):
            raise ValueError(name + " command must contain three finite values")
        if len(spawn) != 6 or not all(math.isfinite(float(value)) for value in spawn):
            raise ValueError(name + " spawn must contain six finite values")
        if float(scenario.get("duration_seconds", 0.0)) <= 0.0:
            raise ValueError(name + " duration must be positive")
    return protocol


def _model(root: ET.Element, name: str) -> ET.Element:
    model = root.find("./world/model[@name='{}']".format(name))
    if model is None:
        raise ValueError("terrain world is missing model: " + name)
    return model


def _box_size(model: ET.Element) -> Sequence[float]:
    value = model.findtext("./link/collision/geometry/box/size")
    if not value:
        raise ValueError("terrain model has no collision box")
    parts = [float(item) for item in value.split()]
    if len(parts) != 3:
        raise ValueError("terrain box size must have three values")
    return parts


def _model_pose(model: ET.Element) -> Sequence[float]:
    parts = [float(item) for item in (model.findtext("pose") or "").split()]
    if len(parts) != 6:
        raise ValueError("terrain model pose must have six values")
    return parts


def audit_terrain_worlds(project_root: Path, protocol: Mapping[str, Any]) -> Dict[str, bool]:
    checks: Dict[str, bool] = {}
    scenarios = protocol["scenarios"]

    slope_spec = scenarios["slope"]
    slope_root = ET.parse(project_root / slope_spec["world"]).getroot()
    slope = _model(slope_root, str(slope_spec["feature_model"]))
    pose = [float(item) for item in (slope.findtext("pose") or "").split()]
    expected_pitch = math.radians(float(slope_spec["slope_degrees"]))
    checks["world.slope.model"] = len(pose) == 6
    checks["world.slope.angle"] = (
        len(pose) == 6
        and slope_spec.get("uphill_axis") == "positive_x"
        and abs(pose[4] + expected_pitch) <= 1.0e-6
    )
    checks["world.slope.static"] = slope.findtext("static") == "true"

    stairs_spec = scenarios["stairs"]
    stairs_root = ET.parse(project_root / stairs_spec["world"]).getroot()
    prefix = str(stairs_spec["feature_model_prefix"])
    stairs = [
        model
        for model in stairs_root.findall("./world/model")
        if str(model.get("name", "")).startswith(prefix)
    ]
    expected_count = int(stairs_spec["step_count"])
    expected_height = float(stairs_spec["step_height_m"])
    stairs.sort(key=lambda model: _model_pose(model)[0])
    sizes = [_box_size(model) for model in stairs]
    poses = [_model_pose(model) for model in stairs]
    checks["world.stairs.count"] = len(stairs) == expected_count
    first_start = float(stairs_spec["first_step_start_x_m"])
    depth = float(stairs_spec["step_depth_m"])
    checks["world.stairs.geometry"] = len(stairs) == expected_count and all(
        abs(size[0] - depth) <= 1.0e-9
        and abs(size[2] - expected_height * (index + 1)) <= 1.0e-9
        and abs(pose[0] - (first_start + depth * (index + 0.5))) <= 1.0e-9
        and abs(pose[2] - size[2] / 2.0) <= 1.0e-9
        for index, (size, pose) in enumerate(zip(sizes, poses))
    )

    friction_spec = scenarios["low_friction"]
    friction_root = ET.parse(project_root / friction_spec["world"]).getroot()
    floor = _model(friction_root, str(friction_spec["feature_model"]))
    mu = float(floor.findtext("./link/collision/surface/friction/ode/mu", "inf"))
    mu2 = float(floor.findtext("./link/collision/surface/friction/ode/mu2", "inf"))
    expected_mu = float(friction_spec["friction_coefficient"])
    checks["world.low_friction.coefficient"] = (
        abs(mu - expected_mu) <= 1.0e-9 and abs(mu2 - expected_mu) <= 1.0e-9
    )
    return checks


def audit_terrain_results(
    project_root: Path,
    protocol: Mapping[str, Any],
    results: Mapping[str, Mapping[str, Any]],
) -> Dict[str, Any]:
    missing = [name for name in TERRAIN_SCENARIOS if name not in results]
    if missing:
        raise ValueError("missing terrain results: " + ", ".join(missing))
    acceptance = protocol["acceptance"]
    frequency_floor = float(acceptance["minimum_policy_frequency_hz"]) - 0.5
    checks = audit_terrain_worlds(project_root, protocol)
    for name in TERRAIN_SCENARIOS:
        result = results[name]
        scenario = protocol["scenarios"][name]
        prefix = name + "."
        checks[prefix + "schema"] = (
            result.get("experiment_id") == protocol["experiment_id"]
            and result.get("scenario") == name
            and int(result.get("sample_count", 0)) > 0
        )
        checks[prefix + "controller"] = (
            result.get("final_status", {}).get("lower_level_controller")
            == protocol["lower_level_controller"]
        )
        checks[prefix + "safe"] = (
            not bool(result.get("safe_stop_seen", True))
            and not str(result.get("safety_reason", ""))
        )
        checks[prefix + "frequency"] = (
            float(result.get("steady_state_policy_frequency_hz", 0.0)) >= frequency_floor
        )
        checks[prefix + "latency"] = (
            float(result.get("maximum_policy_p95_latency_ms", float("inf")))
            <= float(acceptance["maximum_policy_p95_latency_ms"])
        )
        checks[prefix + "contact"] = (
            int(result.get("minimum_contact_feet", 0))
            >= int(acceptance["minimum_contact_feet"])
        )
        checks[prefix + "tilt"] = (
            float(result.get("maximum_tilt_rad", float("inf")))
            <= float(acceptance["maximum_tilt_rad"])
        )
        checks[prefix + "joint_velocity"] = (
            float(result.get("maximum_joint_velocity_radps", float("inf")))
            <= float(acceptance["maximum_joint_velocity_radps"])
        )
        checks[prefix + "forward_progress"] = (
            float(result.get("local_displacement_x_m", float("-inf")))
            >= float(scenario["minimum_forward_progress_m"])
        )
        if "minimum_terrain_elevation_gain_m" in scenario:
            checks[prefix + "terrain_elevation_gain"] = (
                float(result.get("terrain_elevation_gain_m", float("-inf")))
                >= float(scenario["minimum_terrain_elevation_gain_m"])
            )
        if "minimum_foot_lift_m" in scenario:
            checks[prefix + "foot_lift"] = (
                float(result.get("maximum_foot_lift_m", float("-inf")))
                >= float(scenario["minimum_foot_lift_m"])
            )
        checks[prefix + "yaw_drift"] = (
            abs(float(result.get("yaw_change_rad", float("inf"))))
            <= float(acceptance["maximum_yaw_drift_rad"])
        )
        checks[prefix + "lateral_drift"] = (
            abs(float(result.get("local_displacement_y_m", float("inf"))))
            <= float(acceptance["maximum_lateral_drift_m"])
        )
    failed = sorted(name for name, passed in checks.items() if not passed)
    return {
        "schema_version": 1,
        "experiment_id": protocol["experiment_id"],
        "status": "passed" if not failed else "failed",
        "checks": checks,
        "failed_checks": failed,
        "required_scenarios": list(TERRAIN_SCENARIOS),
        "capability_boundary": protocol["capability_boundary"],
    }


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = argparse.ArgumentParser(description="Audit E15 M1 terrain trials")
    parser.add_argument("--project-root", type=Path, required=True)
    parser.add_argument("--protocol", type=Path, required=True)
    parser.add_argument("--results", type=Path, nargs="+", required=True)
    parser.add_argument("--output", type=Path, required=True)
    arguments = parser.parse_args(argv)
    if arguments.output.exists():
        parser.error("refusing to overwrite terrain audit: " + str(arguments.output))
    try:
        protocol = load_terrain_protocol(arguments.protocol)
        results = {}
        for path in arguments.results:
            result = json.loads(path.read_text(encoding="utf-8"))
            scenario = str(result.get("scenario", ""))
            if scenario in results:
                raise ValueError("duplicate terrain result: " + scenario)
            results[scenario] = result
        audit = audit_terrain_results(arguments.project_root, protocol, results)
        arguments.output.write_text(
            json.dumps(audit, indent=2, sort_keys=True) + "\n", encoding="utf-8"
        )
        print(json.dumps({"status": audit["status"], "failed_checks": audit["failed_checks"]}))
        return 0 if audit["status"] == "passed" else 1
    except (ET.ParseError, FileNotFoundError, KeyError, TypeError, ValueError) as exc:
        print("ERROR: " + str(exc), file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
