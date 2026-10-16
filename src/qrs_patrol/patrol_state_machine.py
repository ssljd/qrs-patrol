"""Deterministic E12 patrol-route validation and state persistence helpers."""

from __future__ import annotations

import hashlib
import json
import math
from pathlib import Path
from typing import Any, Dict, Mapping, Optional, Sequence, Tuple


STATES = {
    "INIT",
    "NAVIGATE",
    "ARRIVED",
    "INSPECT",
    "NEXT",
    "RETRY",
    "SKIP",
    "RETURN",
    "PAUSED",
    "SAFE_STOP",
    "FINISHED",
}
FAILURE_POLICIES = {"skip", "return", "safe_stop"}
WAYPOINT_RECORD_FIELDS = {
    "waypoint_id",
    "goal_pose",
    "actual_arrival_pose",
    "arrival_error_m",
    "arrival_heading_error_deg",
    "elapsed_seconds",
    "retry_count",
    "inspection_result",
    "failure_reason",
    "required",
    "outcome",
}


def normalize_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def _finite_number(value: Any, field: str) -> float:
    number = float(value)
    if not math.isfinite(number):
        raise ValueError(field + " must be finite")
    return number


def validate_route_document(document: Mapping[str, Any]) -> Dict[str, Any]:
    route_id = str(document.get("route_id", "")).strip()
    if not route_id:
        raise ValueError("route_id is required")
    if document.get("frame_id") != "map":
        raise ValueError("E12 route frame_id must be map")
    raw_waypoints = document.get("waypoints")
    if not isinstance(raw_waypoints, list) or not raw_waypoints:
        raise ValueError("route requires at least one waypoint")

    waypoint_ids = set()
    waypoints = []
    for index, raw in enumerate(raw_waypoints):
        if not isinstance(raw, Mapping):
            raise ValueError("waypoint must be a mapping at index " + str(index))
        waypoint_id = str(raw.get("id", "")).strip()
        if not waypoint_id or waypoint_id in waypoint_ids:
            raise ValueError("waypoint ids must be non-empty and unique")
        waypoint_ids.add(waypoint_id)
        required = bool(raw.get("required", True))
        policy = str(raw.get("on_failure", "safe_stop" if required else "skip"))
        if policy not in FAILURE_POLICIES:
            raise ValueError("invalid on_failure for " + waypoint_id + ": " + policy)
        if required and policy == "skip":
            raise ValueError("required waypoint cannot use skip: " + waypoint_id)
        waypoint = {
            "id": waypoint_id,
            "x": _finite_number(raw.get("x"), waypoint_id + ".x"),
            "y": _finite_number(raw.get("y"), waypoint_id + ".y"),
            "yaw": _finite_number(raw.get("yaw"), waypoint_id + ".yaw"),
            "inspect_seconds": _finite_number(
                raw.get("inspect_seconds", 0.0), waypoint_id + ".inspect_seconds"
            ),
            "required": required,
            "max_retries": int(raw.get("max_retries", 0)),
            "timeout_seconds": _finite_number(
                raw.get("timeout_seconds", 30.0), waypoint_id + ".timeout_seconds"
            ),
            "on_failure": policy,
        }
        if waypoint["inspect_seconds"] < 0.0:
            raise ValueError("inspect_seconds cannot be negative")
        if waypoint["max_retries"] < 0:
            raise ValueError("max_retries cannot be negative")
        if waypoint["timeout_seconds"] <= 0.0:
            raise ValueError("timeout_seconds must be positive")
        waypoints.append(waypoint)

    control_raw = document.get("control", {})
    control = {
        "rate_hz": _finite_number(control_raw.get("rate_hz", 10.0), "control.rate_hz"),
        "maximum_linear_speed_mps": _finite_number(
            control_raw.get("maximum_linear_speed_mps", 0.25),
            "control.maximum_linear_speed_mps",
        ),
        "maximum_angular_speed_radps": _finite_number(
            control_raw.get("maximum_angular_speed_radps", 0.7),
            "control.maximum_angular_speed_radps",
        ),
        "position_tolerance_m": _finite_number(
            control_raw.get("position_tolerance_m", 0.16),
            "control.position_tolerance_m",
        ),
        "heading_tolerance_rad": _finite_number(
            control_raw.get("heading_tolerance_rad", 0.18),
            "control.heading_tolerance_rad",
        ),
        "minimum_transient_base_height_m": _finite_number(
            control_raw.get("minimum_transient_base_height_m", 0.25),
            "control.minimum_transient_base_height_m",
        ),
        "linear_gain": _finite_number(control_raw.get("linear_gain", 0.7), "control.linear_gain"),
        "angular_gain": _finite_number(control_raw.get("angular_gain", 1.4), "control.angular_gain"),
    }
    if any(value <= 0.0 for value in control.values()):
        raise ValueError("all E12 control values must be positive")

    return {
        "route_id": route_id,
        "frame_id": "map",
        "return_waypoint_id": str(document.get("return_waypoint_id", waypoints[0]["id"])),
        "control": control,
        "waypoints": waypoints,
    }


def load_route(path: Path) -> Dict[str, Any]:
    import yaml

    document = yaml.safe_load(path.read_text(encoding="utf-8"))
    if not isinstance(document, Mapping):
        raise ValueError("route YAML root must be a mapping")
    route = validate_route_document(document)
    ids = {item["id"] for item in route["waypoints"]}
    if route["return_waypoint_id"] not in ids:
        raise ValueError("return_waypoint_id does not exist in route")
    route["source"] = str(path)
    route["sha256"] = hashlib.sha256(path.read_bytes()).hexdigest()
    return route


def compute_guidance(
    pose: Mapping[str, float], waypoint: Mapping[str, Any], control: Mapping[str, float]
) -> Dict[str, float]:
    dx = float(waypoint["x"]) - float(pose["x"])
    dy = float(waypoint["y"]) - float(pose["y"])
    distance = math.hypot(dx, dy)
    goal_heading = math.atan2(dy, dx) if distance > 1e-9 else float(waypoint["yaw"])
    travel_heading_error = normalize_angle(goal_heading - float(pose["yaw"]))
    final_heading_error = normalize_angle(float(waypoint["yaw"]) - float(pose["yaw"]))
    arrived_position = distance <= float(control["position_tolerance_m"])
    arrived = arrived_position and abs(final_heading_error) <= float(control["heading_tolerance_rad"])

    if arrived:
        linear = 0.0
        angular = 0.0
    elif arrived_position:
        linear = 0.0
        angular = max(
            -float(control["maximum_angular_speed_radps"]),
            min(
                float(control["maximum_angular_speed_radps"]),
                float(control["angular_gain"]) * final_heading_error,
            ),
        )
    else:
        alignment = max(0.0, math.cos(travel_heading_error))
        linear = min(
            float(control["maximum_linear_speed_mps"]),
            float(control["linear_gain"]) * distance,
        ) * alignment
        angular = max(
            -float(control["maximum_angular_speed_radps"]),
            min(
                float(control["maximum_angular_speed_radps"]),
                float(control["angular_gain"]) * travel_heading_error,
            ),
        )
    return {
        "linear_x": linear,
        "angular_z": angular,
        "distance_m": distance,
        "travel_heading_error_rad": travel_heading_error,
        "final_heading_error_rad": final_heading_error,
        "arrived": bool(arrived),
    }


def new_progress(route: Mapping[str, Any]) -> Dict[str, Any]:
    return {
        "schema_version": 1,
        "route_id": route["route_id"],
        "route_sha256": route["sha256"],
        "state": "INIT",
        "previous_state": None,
        "current_index": 0,
        "retry_count": 0,
        "records": [],
        "pause_count": 0,
        "resume_count": 0,
        "resumed_from_checkpoint": False,
        "resume_index": None,
        "failure_reason": None,
    }


def restore_progress(route: Mapping[str, Any], payload: Mapping[str, Any]) -> Dict[str, Any]:
    if payload.get("route_id") != route["route_id"]:
        raise ValueError("checkpoint route_id does not match selected route")
    if payload.get("route_sha256") != route["sha256"]:
        raise ValueError("checkpoint route hash does not match selected route")
    state = str(payload.get("state"))
    if state not in STATES:
        raise ValueError("checkpoint has an invalid state")
    index = int(payload.get("current_index", 0))
    if index < 0 or index > len(route["waypoints"]):
        raise ValueError("checkpoint current_index is out of range")
    progress = dict(payload)
    progress["resumed_from_checkpoint"] = True
    progress["resume_index"] = index
    if state in {"FINISHED", "SAFE_STOP"}:
        progress["state"] = state
    elif state == "PAUSED":
        progress["state"] = str(payload.get("previous_state") or "NAVIGATE")
    else:
        progress["state"] = "NAVIGATE"
    return progress


def build_mission_summary(route: Mapping[str, Any], progress: Mapping[str, Any]) -> Dict[str, Any]:
    records = list(progress.get("records", []))
    successful_ids = {
        item["waypoint_id"] for item in records if item.get("outcome") == "succeeded"
    }
    skipped_ids = {
        item["waypoint_id"] for item in records if item.get("outcome") == "skipped"
    }
    required_ids = {item["id"] for item in route["waypoints"] if item["required"]}
    completion_rate = len(successful_ids) / len(route["waypoints"])
    return {
        "experiment_id": "P01-E12-M0",
        "route_id": route["route_id"],
        "route_sha256": route["sha256"],
        "final_state": progress["state"],
        "route_completion_rate": completion_rate,
        "successful_waypoints": sorted(successful_ids),
        "skipped_waypoints": sorted(skipped_ids),
        "required_waypoints": sorted(required_ids),
        "required_waypoints_completed": required_ids.issubset(successful_ids),
        "pause_count": int(progress.get("pause_count", 0)),
        "resume_count": int(progress.get("resume_count", 0)),
        "resumed_from_checkpoint": bool(progress.get("resumed_from_checkpoint", False)),
        "resume_index": progress.get("resume_index"),
        "failure_reason": progress.get("failure_reason"),
        "waypoint_records": records,
    }


def audit_mission_summary(route: Mapping[str, Any], summary: Mapping[str, Any]) -> Dict[str, Any]:
    records = list(summary.get("waypoint_records", []))
    successful = [item for item in records if item.get("outcome") == "succeeded"]
    expected_rate = len(successful) / len(route["waypoints"])
    record_fields_complete = all(WAYPOINT_RECORD_FIELDS.issubset(item) for item in records)
    checks = {
        "finished": summary.get("final_state") == "FINISHED",
        "all_waypoints_completed": len(successful) == len(route["waypoints"]),
        "required_waypoints_not_skipped": bool(summary.get("required_waypoints_completed")),
        "pause_and_resume_observed": int(summary.get("pause_count", 0)) >= 1
        and int(summary.get("resume_count", 0)) >= 1,
        "checkpoint_resume_observed": bool(summary.get("resumed_from_checkpoint"))
        and int(summary.get("resume_index") or 0) >= 1,
        "completion_rate_recomputed": math.isclose(
            float(summary.get("route_completion_rate", -1.0)), expected_rate, abs_tol=1e-12
        ),
        "waypoint_records_complete": record_fields_complete,
    }
    return {
        "experiment_id": "P01-E12-M0",
        "route_id": route["route_id"],
        "checks": checks,
        "evaluator_status": "passed" if all(checks.values()) else "failed",
        "route_completion_rate": expected_rate,
        "waypoint_count": len(route["waypoints"]),
        "record_count": len(records),
    }


def write_json(path: Path, payload: Mapping[str, Any]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(payload, indent=2, sort_keys=True) + "\n", encoding="utf-8")


def load_json(path: Path) -> Dict[str, Any]:
    payload = json.loads(path.read_text(encoding="utf-8"))
    if not isinstance(payload, dict):
        raise ValueError("JSON payload must be an object: " + str(path))
    return payload
