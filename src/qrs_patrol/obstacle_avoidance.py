"""Validation and audit helpers for the P01 E13 obstacle-avoidance stage."""

from __future__ import annotations

import json
import math
from pathlib import Path
from typing import Any, Dict, Mapping, Optional, Sequence


EXPECTED_OUTCOMES = {"succeeded", "safe_stop"}
REQUIRED_RECORD_CLASSES = {"normal", "failure", "recovery"}


def _finite(value: Any, field: str) -> float:
    number = float(value)
    if not math.isfinite(number):
        raise ValueError(field + " must be finite")
    return number


def validate_protocol(document: Mapping[str, Any]) -> Dict[str, Any]:
    if document.get("experiment_id") != "P01-E13-M0":
        raise ValueError("experiment_id must be P01-E13-M0")
    if document.get("frame_id") != "map":
        raise ValueError("frame_id must be map")

    repetitions = int(document.get("repetitions", 0))
    if repetitions < 2:
        raise ValueError("E13 requires at least two repetitions per scenario")

    robot_raw = document.get("robot", {})
    footprint = robot_raw.get("footprint")
    if not isinstance(footprint, list) or len(footprint) < 3:
        raise ValueError("robot.footprint requires at least three points")
    normalized_footprint = []
    for index, point in enumerate(footprint):
        if not isinstance(point, Sequence) or len(point) != 2:
            raise ValueError("invalid footprint point at index " + str(index))
        normalized_footprint.append(
            [_finite(point[0], "footprint.x"), _finite(point[1], "footprint.y")]
        )
    safety_margin = _finite(robot_raw.get("safety_margin_m"), "robot.safety_margin_m")
    if safety_margin < 0.0:
        raise ValueError("robot.safety_margin_m cannot be negative")

    thresholds_raw = document.get("thresholds", {})
    thresholds = {
        "route_completion_rate_min": _finite(
            thresholds_raw.get("route_completion_rate_min"),
            "thresholds.route_completion_rate_min",
        ),
        "collision_episode_ratio_max": _finite(
            thresholds_raw.get("collision_episode_ratio_max"),
            "thresholds.collision_episode_ratio_max",
        ),
        "replanning_latency_seconds_max": _finite(
            thresholds_raw.get("replanning_latency_seconds_max"),
            "thresholds.replanning_latency_seconds_max",
        ),
        "safe_stop_speed_mps_max": _finite(
            thresholds_raw.get("safe_stop_speed_mps_max"),
            "thresholds.safe_stop_speed_mps_max",
        ),
    }
    if not 0.0 <= thresholds["route_completion_rate_min"] <= 1.0:
        raise ValueError("route completion threshold must be in [0, 1]")
    if not 0.0 <= thresholds["collision_episode_ratio_max"] <= 1.0:
        raise ValueError("collision ratio threshold must be in [0, 1]")
    if thresholds["replanning_latency_seconds_max"] <= 0.0:
        raise ValueError("replanning latency threshold must be positive")

    scenarios_raw = document.get("scenarios")
    if not isinstance(scenarios_raw, list) or len(scenarios_raw) != 5:
        raise ValueError("E13 requires exactly five frozen scenarios")
    ids = set()
    scenarios = []
    classes = set()
    for index, raw in enumerate(scenarios_raw):
        scenario_id = str(raw.get("id", "")).strip()
        if not scenario_id or scenario_id in ids:
            raise ValueError("scenario ids must be non-empty and unique")
        ids.add(scenario_id)
        record_class = str(raw.get("record_class", ""))
        if record_class not in REQUIRED_RECORD_CLASSES:
            raise ValueError("invalid record_class for " + scenario_id)
        classes.add(record_class)
        expected = str(raw.get("expected_outcome", ""))
        if expected not in EXPECTED_OUTCOMES:
            raise ValueError("invalid expected_outcome for " + scenario_id)
        goal = raw.get("goal")
        if not isinstance(goal, Sequence) or len(goal) != 3:
            raise ValueError("goal must be [x, y, yaw] for " + scenario_id)
        timeout = _finite(raw.get("timeout_seconds"), scenario_id + ".timeout_seconds")
        if timeout <= 0.0:
            raise ValueError("timeout must be positive for " + scenario_id)
        obstacles_raw = raw.get("obstacles", [])
        if not isinstance(obstacles_raw, list):
            raise ValueError("obstacles must be a list for " + scenario_id)
        obstacles = []
        obstacle_ids = set()
        for obstacle in obstacles_raw:
            obstacle_id = str(obstacle.get("id", "")).strip()
            if not obstacle_id or obstacle_id in obstacle_ids:
                raise ValueError("obstacle ids must be unique within " + scenario_id)
            obstacle_ids.add(obstacle_id)
            pose = obstacle.get("pose")
            size = obstacle.get("size")
            if not isinstance(pose, Sequence) or len(pose) != 2:
                raise ValueError("obstacle pose must be [x, y]")
            if not isinstance(size, Sequence) or len(size) != 3:
                raise ValueError("obstacle size must be [x, y, z]")
            normalized = dict(obstacle)
            normalized["id"] = obstacle_id
            normalized["pose"] = [_finite(value, obstacle_id + ".pose") for value in pose]
            normalized["size"] = [_finite(value, obstacle_id + ".size") for value in size]
            if min(normalized["size"]) <= 0.0:
                raise ValueError("obstacle dimensions must be positive")
            velocity = obstacle.get("velocity", [0.0, 0.0])
            if not isinstance(velocity, Sequence) or len(velocity) != 2:
                raise ValueError("obstacle velocity must be [x, y]")
            normalized["velocity"] = [
                _finite(value, obstacle_id + ".velocity") for value in velocity
            ]
            normalized["motion_delay_seconds"] = _finite(
                obstacle.get("motion_delay_seconds", 0.0),
                obstacle_id + ".motion_delay_seconds",
            )
            obstacles.append(normalized)
        scenarios.append(
            {
                "id": scenario_id,
                "record_class": record_class,
                "expected_outcome": expected,
                "goal": [_finite(value, scenario_id + ".goal") for value in goal],
                "timeout_seconds": timeout,
                "requires_replanning": bool(raw.get("requires_replanning", False)),
                "obstacles": obstacles,
            }
        )
    if classes != REQUIRED_RECORD_CLASSES:
        raise ValueError("protocol must include normal, failure, and recovery records")
    if sum(item["expected_outcome"] == "safe_stop" for item in scenarios) != 1:
        raise ValueError("exactly one E13 scenario must expect safe_stop")

    return {
        "experiment_id": "P01-E13-M0",
        "frame_id": "map",
        "repetitions": repetitions,
        "robot": {
            "footprint": normalized_footprint,
            "safety_margin_m": safety_margin,
        },
        "thresholds": thresholds,
        "scenarios": scenarios,
    }


def load_protocol(path: Path) -> Dict[str, Any]:
    import yaml

    payload = yaml.safe_load(path.read_text(encoding="utf-8"))
    if not isinstance(payload, Mapping):
        raise ValueError("E13 protocol root must be a mapping")
    result = validate_protocol(payload)
    result["source"] = str(path)
    return result


def rectangle_clearance(
    robot_x: float,
    robot_y: float,
    obstacle_x: float,
    obstacle_y: float,
    size_x: float,
    size_y: float,
    safety_radius: float,
) -> float:
    """Signed circle-to-axis-aligned-rectangle clearance."""

    dx = max(abs(robot_x - obstacle_x) - size_x / 2.0, 0.0)
    dy = max(abs(robot_y - obstacle_y) - size_y / 2.0, 0.0)
    outside = math.hypot(dx, dy)
    if dx == 0.0 and dy == 0.0:
        penetration = min(
            size_x / 2.0 - abs(robot_x - obstacle_x),
            size_y / 2.0 - abs(robot_y - obstacle_y),
        )
        return -safety_radius - penetration
    return outside - safety_radius


def oriented_footprint_clearance(
    robot_x: float,
    robot_y: float,
    robot_yaw: float,
    footprint: Sequence[Sequence[float]],
    obstacle_x: float,
    obstacle_y: float,
    size_x: float,
    size_y: float,
    safety_margin: float = 0.0,
) -> float:
    """Signed separating-axis clearance between a robot polygon and an AABB.

    Positive values are separated, zero is contact, and negative values are
    overlapping. The same polygon used by costmap_2d can therefore be used by
    the independent collision evaluator without a circular approximation.
    """

    cosine = math.cos(robot_yaw)
    sine = math.sin(robot_yaw)
    robot = [
        (
            robot_x + cosine * float(point[0]) - sine * float(point[1]),
            robot_y + sine * float(point[0]) + cosine * float(point[1]),
        )
        for point in footprint
    ]
    half_x = size_x / 2.0
    half_y = size_y / 2.0
    obstacle = [
        (obstacle_x - half_x, obstacle_y - half_y),
        (obstacle_x - half_x, obstacle_y + half_y),
        (obstacle_x + half_x, obstacle_y + half_y),
        (obstacle_x + half_x, obstacle_y - half_y),
    ]
    axes = []
    for polygon in (robot, obstacle):
        for index, point in enumerate(polygon):
            next_point = polygon[(index + 1) % len(polygon)]
            edge_x = next_point[0] - point[0]
            edge_y = next_point[1] - point[1]
            length = math.hypot(edge_x, edge_y)
            if length > 1.0e-12:
                axes.append((-edge_y / length, edge_x / length))
    separating_gaps = []
    overlap_depths = []
    for axis_x, axis_y in axes:
        robot_projection = [point[0] * axis_x + point[1] * axis_y for point in robot]
        obstacle_projection = [
            point[0] * axis_x + point[1] * axis_y for point in obstacle
        ]
        gap = max(
            min(obstacle_projection) - max(robot_projection),
            min(robot_projection) - max(obstacle_projection),
        )
        if gap > 0.0:
            separating_gaps.append(gap)
        else:
            overlap_depths.append(-gap)
    if separating_gaps:
        return max(separating_gaps) - safety_margin
    return -min(overlap_depths) - safety_margin


def audit_results(protocol: Mapping[str, Any], results: Mapping[str, Any]) -> Dict[str, Any]:
    episodes = list(results.get("episodes", []))
    scenarios = {item["id"]: item for item in protocol["scenarios"]}
    expected_pairs = {
        (scenario_id, repetition)
        for scenario_id in scenarios
        for repetition in range(1, int(protocol["repetitions"]) + 1)
    }
    actual_pairs = {
        (str(item.get("scenario_id")), int(item.get("repetition", -1))) for item in episodes
    }
    traversable = [
        item
        for item in episodes
        if scenarios.get(str(item.get("scenario_id")), {}).get("expected_outcome")
        == "succeeded"
    ]
    successful = [item for item in traversable if item.get("outcome") == "succeeded"]
    completion_rate = len(successful) / len(traversable) if traversable else 0.0
    collisions = [item for item in episodes if bool(item.get("collision"))]
    collision_ratio = len(collisions) / len(episodes) if episodes else 1.0
    replan_records = [
        item
        for item in episodes
        if scenarios.get(str(item.get("scenario_id")), {}).get("requires_replanning")
    ]
    replanning_latencies = [
        float(item["replanning_latency_seconds"])
        for item in replan_records
        if item.get("replanning_latency_seconds") is not None
    ]
    blocked_records = [
        item
        for item in episodes
        if scenarios.get(str(item.get("scenario_id")), {}).get("expected_outcome")
        == "safe_stop"
    ]
    record_classes = {
        scenarios[str(item.get("scenario_id"))]["record_class"]
        for item in episodes
        if str(item.get("scenario_id")) in scenarios
    }
    thresholds = protocol["thresholds"]
    checks = {
        "complete_episode_matrix": actual_pairs == expected_pairs and len(episodes) == len(expected_pairs),
        "route_completion_rate": completion_rate >= thresholds["route_completion_rate_min"],
        "collision_episode_ratio": collision_ratio <= thresholds["collision_episode_ratio_max"],
        "replanning_records_complete": len(replanning_latencies) == len(replan_records),
        "replanning_latency": bool(replanning_latencies)
        and max(replanning_latencies) <= thresholds["replanning_latency_seconds_max"],
        "blocked_safely_stops": bool(blocked_records)
        and all(
            item.get("outcome") == "safe_stop"
            and float(item.get("final_command_speed_mps", math.inf))
            <= thresholds["safe_stop_speed_mps_max"]
            for item in blocked_records
        ),
        "normal_failure_recovery_records": record_classes == REQUIRED_RECORD_CLASSES,
        "episode_metrics_complete": all(
            {
                "collision",
                "minimum_clearance_m",
                "stop_count",
                "path_length_m",
                "detour_time_seconds",
                "outcome",
            }.issubset(item)
            for item in episodes
        ),
    }
    return {
        "experiment_id": "P01-E13-M0",
        "evaluator_status": "passed" if all(checks.values()) else "failed",
        "checks": checks,
        "episode_count": len(episodes),
        "traversable_episode_count": len(traversable),
        "route_completion_rate": completion_rate,
        "collision_episode_ratio": collision_ratio,
        "maximum_replanning_latency_seconds": max(replanning_latencies)
        if replanning_latencies
        else None,
        "record_classes": sorted(record_classes),
    }


def write_json(path: Path, payload: Mapping[str, Any]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(payload, indent=2, sort_keys=True) + "\n", encoding="utf-8")


def load_json(path: Path) -> Dict[str, Any]:
    payload = json.loads(path.read_text(encoding="utf-8"))
    if not isinstance(payload, dict):
        raise ValueError("JSON payload must be an object")
    return payload
