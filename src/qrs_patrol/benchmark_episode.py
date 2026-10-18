"""Pure result assembly for one independently observed E17 ROS episode."""

from __future__ import annotations

import math
import statistics
import time
from typing import Any, Callable, Dict, Mapping, Optional, Sequence


def observe_until(
    predicate: Callable[[], bool],
    timeout_seconds: float,
    *,
    shutdown: Optional[Callable[[], bool]] = None,
    monotonic: Callable[[], float] = time.monotonic,
    sleep: Callable[[float], None] = time.sleep,
    interval_seconds: float = 0.05,
) -> bool:
    """Observe a runtime outcome for a bounded wall-clock interval.

    A missing benchmark outcome is a measured failure, not a probe crash.  The
    caller can therefore persist ``False`` in its result while genuine setup or
    I/O errors continue to raise normally.
    """

    deadline = monotonic() + max(0.0, float(timeout_seconds))
    is_shutdown = shutdown or (lambda: False)
    while not is_shutdown():
        if predicate():
            return True
        remaining = deadline - monotonic()
        if remaining <= 0.0:
            return False
        sleep(min(max(0.001, float(interval_seconds)), remaining))
    return False


def quaternion_tilt(x: float, y: float, z: float, w: float) -> float:
    norm = math.sqrt(x * x + y * y + z * z + w * w)
    if norm <= 1.0e-12:
        return float("inf")
    x, y = x / norm, y / norm
    return math.acos(max(-1.0, min(1.0, 1.0 - 2.0 * (x * x + y * y))))


def is_fall_sample(base_height_m: float, tilt_rad: float) -> bool:
    """Apply the frozen E05 fall geometry to one E17 truth sample."""

    return float(base_height_m) < 0.30 and float(tilt_rad) > math.radians(45.0)


def resource_maxima(samples: Sequence[Mapping[str, Any]]) -> Dict[str, float]:
    maxima = {"cpu_percent": 0.0, "memory_percent": 0.0, "gpu_percent": 0.0}
    for sample in samples:
        cpu = sample.get("cpu", {})
        memory = sample.get("memory", {})
        gpu = sample.get("gpu", {})
        if isinstance(cpu, Mapping) and cpu.get("available"):
            maxima["cpu_percent"] = max(maxima["cpu_percent"], float(cpu["percent"]))
        if isinstance(memory, Mapping) and memory.get("available"):
            maxima["memory_percent"] = max(
                maxima["memory_percent"], float(memory["percent"])
            )
        if isinstance(gpu, Mapping) and gpu.get("available"):
            for device in gpu.get("devices", []):
                maxima["gpu_percent"] = max(
                    maxima["gpu_percent"], float(device.get("utilization_percent", 0.0))
                )
    return maxima


def assemble_episode_result(
    identity: Mapping[str, Any],
    summary: Mapping[str, Any],
    observation: Mapping[str, Any],
) -> Dict[str, Any]:
    """Freeze one raw ROS/Gazebo observation into the campaign episode schema."""

    records = summary.get("waypoint_records", [])
    checkpoint_errors = [
        float(item["arrival_error_m"])
        for item in records
        if item.get("arrival_error_m") is not None
    ]
    if not checkpoint_errors:
        fallback = observation.get("unfinished_checkpoint_error_m")
        if fallback is None or not math.isfinite(float(fallback)):
            raise ValueError("episode has no measurable checkpoint error")
        checkpoint_errors = [float(fallback)]
    frequencies = [float(value) for value in observation.get("inference_frequencies_hz", [])]
    if not frequencies:
        raise ValueError("episode has no inference-frequency samples")
    replanning = [float(value) for value in observation.get("replanning_latencies_seconds", [])]
    if not replanning:
        raise ValueError("episode has no replanning-latency samples")
    resources = resource_maxima(observation.get("resource_samples", []))
    route_completed = bool(summary.get("required_waypoints_completed")) and float(
        summary.get("route_completion_rate", 0.0)
    ) >= 1.0
    fell = bool(observation.get("fell"))
    safe_stop = bool(observation.get("policy_safe_stop_seen"))
    fault_expected = bool(observation.get("fault_expected"))
    fault_recovered = bool(observation.get("fault_recovered"))
    result = {
        key: identity[key]
        for key in ("scene", "condition", "profile", "seed", "episode")
    }
    result.update(
        {
            "applied_perturbations": list(observation["applied_perturbations"]),
            "perturbation_evidence": dict(observation["perturbation_evidence"]),
            "locomotion_success": route_completed
            and not fell
            and (not safe_stop or (fault_expected and fault_recovered)),
            "fell": fell,
            "route_completed": route_completed,
            "checkpoint_errors_m": checkpoint_errors,
            "collision": bool(observation.get("collision")),
            "minimum_clearance_m": float(observation["minimum_clearance_m"]),
            "replanning_latencies_seconds": replanning,
            "anomaly_counts": dict(observation["anomaly_counts"]),
            # One scheduler outlier must not turn a sustained 50 Hz controller
            # into a false failure.  Preserve the per-sample trace in the raw
            # episode evidence and use its median as the episode metric.
            "inference_frequency_hz": round(statistics.median(frequencies), 3),
            "real_time_factor": float(observation["real_time_factor"]),
            **resources,
            "fault_expected": fault_expected,
            "fault_detected": bool(observation.get("fault_detected")),
            "fault_response_seconds": observation.get("fault_response_seconds"),
            "fault_recovered": fault_recovered,
        }
    )
    return result
