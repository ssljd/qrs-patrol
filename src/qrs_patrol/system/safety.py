"""Unified P01 runtime configuration and safety-supervision primitives."""

from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path
import re
import sys
from typing import Any, Dict, Iterable, List, Mapping, Optional, Sequence, Tuple

import yaml

from qrs_patrol.benchmarking.campaign import load_benchmark_protocol, load_scene_catalog


STATES = ("NORMAL", "WARNING", "DEGRADED", "SAFE_STOP", "RECOVERY", "ABORTED")
SEVERITY_STATES = {"warning": "WARNING", "degraded": "DEGRADED", "safe_stop": "SAFE_STOP"}
STATE_RANK = {"NORMAL": 0, "WARNING": 1, "DEGRADED": 2, "SAFE_STOP": 3}
REQUIRED_COMPONENTS = (
    "release",
    "scenes",
    "benchmark",
    "locomotion",
    "anomaly_detection",
    "amcl",
    "move_base",
    "local_planner",
    "global_costmap",
    "local_costmap",
)
REQUIRED_FAULTS = (
    "sensor_interruption",
    "message_delay",
    "data_freeze",
    "localization_jump",
    "road_blockage",
    "action_delay",
    "external_push",
    "inference_stop",
)
REQUIRED_RESOURCE_METRICS = ("cpu", "memory", "gpu", "disk")
TOPIC_NAME = re.compile(r"^/[A-Za-z0-9_/]+$")


def command_guard_delay_exceeded(
    pending_since: Optional[float], now: float, maximum_delay_seconds: float
) -> bool:
    """Return whether an unforwarded non-zero command exceeded its wall timeout."""

    if pending_since is None:
        return False
    return float(now) - float(pending_since) > float(maximum_delay_seconds)


def update_pending_command(
    pending_since: Optional[float], command_speed: float, now: float, deadband: float = 0.01
) -> Optional[float]:
    """Track only a currently outstanding non-zero raw command.

    A newer zero command withdraws the previous motion request, so waiting for
    an older guarded non-zero message after that point would create a false
    command-delay safe stop.
    """

    speed = float(command_speed)
    timestamp = float(now)
    threshold = float(deadband)
    if speed <= threshold:
        return None
    return timestamp if pending_since is None else float(pending_since)


def _project_root(config_path: Path, explicit_root: Optional[Path]) -> Path:
    if explicit_root is not None:
        return explicit_root.resolve()
    resolved = config_path.resolve()
    for parent in resolved.parents:
        if parent.name == "configs":
            return parent.parent
    raise ValueError("project_root is required when the system config is outside configs/")


def _require_mapping(value: Any, name: str) -> Mapping[str, Any]:
    if not isinstance(value, Mapping):
        raise ValueError(name + " must be a mapping")
    return value


def _component_paths(document: Mapping[str, Any], project_root: Path) -> Dict[str, Path]:
    components = _require_mapping(document.get("components"), "components")
    missing = sorted(set(REQUIRED_COMPONENTS) - set(components))
    if missing:
        raise ValueError("system config is missing components: " + ", ".join(missing))
    resolved = {}
    for name, raw_path in components.items():
        if not isinstance(raw_path, str) or not raw_path.strip():
            raise ValueError("component path must be a non-empty string: " + str(name))
        path = (project_root / raw_path).resolve()
        try:
            path.relative_to(project_root)
        except ValueError as exc:
            raise ValueError("component path leaves the project root: " + raw_path) from exc
        if not path.is_file():
            raise FileNotFoundError("component config is missing: " + str(path))
        resolved[str(name)] = path
    return resolved


def load_system_config(
    path: Path, project_root: Optional[Path] = None, validate_paths: bool = True
) -> Dict[str, Any]:
    """Load and validate the production P01 composition root."""

    config_path = path.resolve()
    document = yaml.safe_load(config_path.read_text(encoding="utf-8"))
    if not isinstance(document, Mapping):
        raise ValueError("system config root must be a mapping")
    if int(document.get("schema_version", 0)) != 1:
        raise ValueError("system config schema_version must be 1")
    if document.get("project") != "P01" or document.get("runtime_id") != "p01-production":
        raise ValueError("system config must identify the p01-production runtime")
    stack = _require_mapping(document.get("stack"), "stack")
    if int(stack.get("isaac_gym_preview", 0)) != 4:
        raise ValueError("P01 system config must pin Isaac Gym Preview 4")
    if str(stack.get("ros_distribution")) != "noetic" or int(stack.get("gazebo_major", 0)) != 11:
        raise ValueError("P01 system config must pin ROS Noetic and Gazebo 11")

    root = _project_root(config_path, project_root)
    component_paths = _component_paths(document, root) if validate_paths else {}
    runtime = _require_mapping(document.get("runtime"), "runtime")
    if validate_paths:
        catalog = load_scene_catalog(component_paths["scenes"], root)
        load_benchmark_protocol(component_paths["benchmark"])
        if str(runtime.get("default_scene", "")) != catalog["default_scene"]:
            raise ValueError("runtime.default_scene must match the scene catalog")

    topics = _require_mapping(document.get("topics"), "topics")
    raw_topics = _require_mapping(topics.get("raw"), "topics.raw")
    guarded_topics = _require_mapping(topics.get("guarded"), "topics.guarded")
    for group_name, group in (("raw", raw_topics), ("guarded", guarded_topics)):
        for name, topic in group.items():
            if not isinstance(topic, str) or not TOPIC_NAME.fullmatch(topic):
                raise ValueError("invalid {} topic {}: {}".format(group_name, name, topic))
    overlap = set(raw_topics.values()) & set(guarded_topics.values())
    if overlap:
        raise ValueError("raw and guarded topics must be distinct: " + ", ".join(sorted(overlap)))

    health = _require_mapping(document.get("health"), "health")
    signals = _require_mapping(health.get("signals"), "health.signals")
    for name, settings in signals.items():
        settings = _require_mapping(settings, "health signal " + str(name))
        timeout = float(settings.get("timeout_seconds", 0.0))
        severity = str(settings.get("severity", ""))
        if timeout <= 0.0 or severity not in SEVERITY_STATES:
            raise ValueError("health signal requires a positive timeout and valid severity: " + str(name))
    recovery = _require_mapping(health.get("recovery"), "health.recovery")
    if int(recovery.get("maximum_attempts", 0)) < 1:
        raise ValueError("health recovery must allow at least one finite attempt")
    if float(recovery.get("stable_seconds", 0.0)) <= 0.0:
        raise ValueError("health recovery stable_seconds must be positive")
    rules = _require_mapping(health.get("rules"), "health.rules")
    if float(rules.get("maximum_navigation_command_guard_delay_seconds", 0.0)) <= 0.0:
        raise ValueError("navigation command guard delay must be positive")

    resources = _require_mapping(health.get("resources"), "health.resources")
    missing_resources = sorted(set(REQUIRED_RESOURCE_METRICS) - set(resources))
    if missing_resources:
        raise ValueError("health resources are incomplete: " + ", ".join(missing_resources))

    raw_faults = document.get("faults")
    if not isinstance(raw_faults, list):
        raise ValueError("faults must be a list")
    fault_ids = [str(item.get("id")) for item in raw_faults if isinstance(item, Mapping)]
    if sorted(fault_ids) != sorted(REQUIRED_FAULTS) or len(set(fault_ids)) != len(REQUIRED_FAULTS):
        raise ValueError("fault campaign must contain each required system fault exactly once")
    for item in raw_faults:
        item = _require_mapping(item, "fault entry")
        if str(item.get("expected_state")) not in {"WARNING", "DEGRADED", "SAFE_STOP"}:
            raise ValueError("fault expected_state is invalid: " + str(item.get("id")))
        if float(item.get("duration_seconds", 0.0)) <= 0.0:
            raise ValueError("fault duration must be positive: " + str(item.get("id")))

    result = dict(document)
    result["_config_path"] = str(config_path)
    result["_project_root"] = str(root)
    result["_component_paths"] = {name: str(value) for name, value in component_paths.items()}
    return result


def system_config_fingerprint(config: Mapping[str, Any]) -> str:
    """Hash the composition file plus all referenced component configuration files."""

    digest = hashlib.sha256()
    config_path = Path(str(config["_config_path"]))
    digest.update(config_path.read_bytes())
    for name, raw_path in sorted(config.get("_component_paths", {}).items()):
        digest.update(name.encode("utf-8"))
        digest.update(Path(str(raw_path)).read_bytes())
    return digest.hexdigest()


class HealthSupervisor:
    """Deterministic NORMAL-to-safe-stop state machine with finite recovery."""

    def __init__(self, stable_seconds: float, maximum_attempts: int) -> None:
        if stable_seconds <= 0.0 or maximum_attempts < 1:
            raise ValueError("invalid recovery policy")
        self.stable_seconds = float(stable_seconds)
        self.maximum_attempts = int(maximum_attempts)
        self.state = "NORMAL"
        self.recovery_attempts = 0
        self.transitions: List[Dict[str, Any]] = []
        self.issues: Tuple[Mapping[str, Any], ...] = ()
        self.healthy_since: Optional[float] = None
        self.safe_stop_requested = False

    @staticmethod
    def _target_state(issues: Iterable[Mapping[str, Any]]) -> str:
        target = "NORMAL"
        for issue in issues:
            severity = str(issue.get("severity", ""))
            if severity not in SEVERITY_STATES:
                raise ValueError("unknown health issue severity: " + severity)
            candidate = SEVERITY_STATES[severity]
            if STATE_RANK[candidate] > STATE_RANK[target]:
                target = candidate
        return target

    def _transition(self, now: float, target: str, reason: str) -> None:
        if target not in STATES:
            raise ValueError("invalid health state: " + target)
        if target == self.state:
            return
        self.transitions.append(
            {
                "time_seconds": float(now),
                "from": self.state,
                "to": target,
                "reason": str(reason),
            }
        )
        self.state = target
        if target == "SAFE_STOP":
            self.safe_stop_requested = True

    def update(self, now: float, issues: Iterable[Mapping[str, Any]]) -> str:
        current = tuple(dict(item) for item in issues)
        self.issues = current
        if self.state == "ABORTED":
            return self.state
        target = self._target_state(current)
        # A critical stop is a latch, not merely the current maximum severity.
        # Lower-severity or cleared observations must not resume motion; only
        # request_recovery() may leave SAFE_STOP after every issue has cleared.
        if self.state == "SAFE_STOP":
            self.healthy_since = None
            return self.state
        if target != "NORMAL":
            self.healthy_since = None
            if self.state == "RECOVERY" and target != "SAFE_STOP":
                target = "SAFE_STOP"
            reason = ",".join(sorted(str(item.get("id", "unknown")) for item in current))
            self._transition(now, target, reason)
            return self.state

        if self.state in {"WARNING", "DEGRADED"}:
            self.healthy_since = float(now)
            self._transition(now, "RECOVERY", "issues cleared")
            return self.state
        if self.state == "RECOVERY":
            if self.healthy_since is None:
                self.healthy_since = float(now)
            if float(now) - self.healthy_since >= self.stable_seconds:
                self._transition(now, "NORMAL", "stable recovery window passed")
                self.safe_stop_requested = False
            return self.state
        self.healthy_since = float(now)
        return self.state

    def request_recovery(self, now: float) -> Tuple[bool, str]:
        if self.state != "SAFE_STOP":
            return False, "recovery requires SAFE_STOP"
        if self.issues:
            return False, "recovery refused while health issues remain"
        if self.recovery_attempts >= self.maximum_attempts:
            self._transition(now, "ABORTED", "recovery attempt limit reached")
            return False, "recovery attempt limit reached"
        self.recovery_attempts += 1
        self.healthy_since = float(now)
        self._transition(now, "RECOVERY", "recovery requested")
        return True, "recovery attempt {} started".format(self.recovery_attempts)

    def snapshot(self) -> Dict[str, Any]:
        return {
            "state": self.state,
            "issues": [dict(item) for item in self.issues],
            "recovery_attempts": self.recovery_attempts,
            "maximum_recovery_attempts": self.maximum_attempts,
            "safe_stop_requested": self.safe_stop_requested,
            "transitions": list(self.transitions),
        }


def audit_fault_campaign(
    config: Mapping[str, Any],
    results: Sequence[Mapping[str, Any]],
    resource_metrics: Iterable[str],
) -> Dict[str, Any]:
    """Recompute the formal E16 pass/fail decision from per-fault evidence."""

    expected = {str(item["id"]): item for item in config["faults"]}
    actual = {str(item.get("fault_id")): item for item in results}
    checks: Dict[str, bool] = {
        "all_faults_present": set(actual) == set(expected) and len(results) == len(expected),
        "resource_metrics_complete": set(REQUIRED_RESOURCE_METRICS).issubset(set(resource_metrics)),
        "finite_recovery_policy": int(config["health"]["recovery"]["maximum_attempts"]) >= 1,
    }
    maximum_detection = float(config["acceptance"]["maximum_detection_latency_seconds"])
    maximum_response = float(config["acceptance"]["maximum_safe_stop_response_seconds"])
    for fault_id, protocol in expected.items():
        result = actual.get(fault_id, {})
        prefix = "fault." + fault_id + "."
        checks[prefix + "detected"] = bool(result.get("detected"))
        checks[prefix + "expected_state"] = str(result.get("maximum_state")) == str(
            protocol["expected_state"]
        )
        checks[prefix + "detection_latency"] = (
            result.get("detection_latency_seconds") is not None
            and float(result["detection_latency_seconds"]) <= maximum_detection
        )
        expects_safe_stop = str(protocol["expected_state"]) == "SAFE_STOP"
        checks[prefix + "safe_stop"] = (
            bool(result.get("safe_stop_seen")) if expects_safe_stop else not bool(result.get("safe_stop_seen"))
        )
        checks[prefix + "response_latency"] = (
            not expects_safe_stop
            or (
                result.get("safe_stop_response_seconds") is not None
                and float(result["safe_stop_response_seconds"]) <= maximum_response
            )
        )
        checks[prefix + "recovered"] = bool(result.get("recovered"))
        checks[prefix + "finite_recovery"] = int(result.get("recovery_attempts", 999)) <= int(
            config["health"]["recovery"]["maximum_attempts"]
        )
    failed = sorted(name for name, passed in checks.items() if not passed)
    return {
        "schema_version": 1,
        "experiment_id": "P01-E16",
        "config_sha256": system_config_fingerprint(config),
        "checks": checks,
        "failed_checks": failed,
        "fault_count": len(results),
        "status": "passed" if not failed else "failed",
    }


def _read_json(path: Path) -> Any:
    return json.loads(path.read_text(encoding="utf-8"))


def _write_json(path: Path, payload: Mapping[str, Any]) -> None:
    if path.exists():
        raise FileExistsError("refusing to overwrite output: " + str(path))
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(payload, indent=2, sort_keys=True) + "\n", encoding="utf-8")


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = argparse.ArgumentParser(description="Validate or audit the unified P01 system")
    parser.add_argument("--config", required=True, type=Path)
    parser.add_argument("--project-root", type=Path)
    parser.add_argument("--results", type=Path)
    parser.add_argument("--output", type=Path)
    arguments = parser.parse_args(argv)
    try:
        config = load_system_config(arguments.config, arguments.project_root)
        if arguments.results is None:
            print(
                json.dumps(
                    {
                        "status": "ready",
                        "runtime_id": config["runtime_id"],
                        "config_sha256": system_config_fingerprint(config),
                        "faults": [item["id"] for item in config["faults"]],
                    },
                    sort_keys=True,
                )
            )
            return 0
        payload = _read_json(arguments.results)
        report = audit_fault_campaign(
            config,
            payload["results"],
            payload.get("resource_metrics", []),
        )
        if arguments.output is None:
            raise ValueError("--output is required with --results")
        _write_json(arguments.output, report)
        print(json.dumps(report, sort_keys=True))
        return 0 if report["status"] == "passed" else 1
    except (FileExistsError, FileNotFoundError, KeyError, OSError, TypeError, ValueError) as exc:
        print(json.dumps({"status": "error", "error": str(exc)}), file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
