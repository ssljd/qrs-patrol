"""Pure P01 E08 export protocol, selection, and interface helpers."""

from __future__ import annotations

import hashlib
from pathlib import Path
from typing import Any, Dict, Mapping, Sequence, Tuple


EXPORT_PHASE = "dr2"
EXPORT_SEED = 2
EXPORT_CHECKPOINT = 300
EXPORT_CAPTURE_SEED = 42
EXPORT_ENVIRONMENTS = 4
EXPORT_SAMPLES = 64
OBSERVATION_COUNT = 48
ACTION_COUNT = 12
OBSERVATION_CLIP = 100.0
ACTION_CLIP = 100.0
ACTION_SCALE = 0.5
CONTROL_FREQUENCY_HZ = 50.0
MAXIMUM_ACTION_ERROR = 1e-5
MAXIMUM_OBSERVATION_ERROR = 1e-6
MINIMUM_BATCH1_FREQUENCY_HZ = 50.0
TARGET_BATCH1_FREQUENCY_HZ = 100.0
MAXIMUM_BATCH1_P95_LATENCY_MS = 20.0
BENCHMARK_WARMUP_ITERATIONS = 1000
BENCHMARK_TIMED_ITERATIONS = 10000
BENCHMARK_CPU_THREADS = 1

OBSERVATION_SEGMENTS: Tuple[Dict[str, Any], ...] = (
    {"name": "base_linear_velocity", "indices": [0, 3], "unit": "m/s", "scale": [2.0, 2.0, 2.0]},
    {"name": "base_angular_velocity", "indices": [3, 6], "unit": "rad/s", "scale": [0.25, 0.25, 0.25]},
    {"name": "projected_gravity", "indices": [6, 9], "unit": "unitless", "scale": [1.0, 1.0, 1.0]},
    {"name": "velocity_command", "indices": [9, 12], "unit": "m/s,m/s,rad/s", "scale": [2.0, 2.0, 0.25]},
    {"name": "joint_position", "indices": [12, 24], "unit": "rad", "scale": [1.0] * 12, "offset": "default_joint_position"},
    {"name": "joint_velocity", "indices": [24, 36], "unit": "rad/s", "scale": [0.05] * 12},
    {"name": "previous_action", "indices": [36, 48], "unit": "normalized_action", "scale": [1.0] * 12},
)


def sha256_file(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def observation_scale_vector() -> Tuple[float, ...]:
    values = []
    for segment in OBSERVATION_SEGMENTS:
        values.extend(float(item) for item in segment["scale"])
    if len(values) != OBSERVATION_COUNT:
        raise ValueError("E08 observation scale vector must contain 48 values")
    return tuple(values)


def select_median_seed(scores: Mapping[int, float]) -> int:
    """Select a representative seed without choosing the most favorable result."""

    if set(scores) != {0, 1, 2}:
        raise ValueError("E08 selection requires exactly seeds 0, 1, and 2")
    ordered = sorted(scores.items(), key=lambda item: (float(item[1]), item[0]))
    return ordered[1][0]


def validate_export_arguments(
    task: str,
    source_phase: str,
    source_seed: int,
    checkpoint: int,
    capture_seed: int,
    environments: int,
    sample_count: int,
    headless: bool,
) -> None:
    expected = (
        task == "anymal_c_flat",
        source_phase == EXPORT_PHASE,
        source_seed == EXPORT_SEED,
        checkpoint == EXPORT_CHECKPOINT,
        capture_seed == EXPORT_CAPTURE_SEED,
        environments == EXPORT_ENVIRONMENTS,
        sample_count == EXPORT_SAMPLES,
        headless,
    )
    if not all(expected):
        raise ValueError(
            "E08 requires anymal_c_flat, DR2 seed 2 model_300.pt, capture seed 42, "
            "4 headless environments, and 64 samples"
        )


def contract_record(
    joint_names: Sequence[str], default_joint_positions: Sequence[float]
) -> Dict[str, Any]:
    if len(joint_names) != ACTION_COUNT or len(default_joint_positions) != ACTION_COUNT:
        raise ValueError("E08 requires exactly 12 ordered joints")
    return {
        "schema_version": 1,
        "raw_observation_count": OBSERVATION_COUNT,
        "action_count": ACTION_COUNT,
        "segments": list(OBSERVATION_SEGMENTS),
        "joint_order": list(joint_names),
        "default_joint_position_rad": [float(item) for item in default_joint_positions],
        "observation_clip": OBSERVATION_CLIP,
        "action_clip": ACTION_CLIP,
        "action_scale": ACTION_SCALE,
        "joint_target_formula": "target_rad = clipped_action * 0.5 + default_joint_position_rad",
        "control_frequency_hz": CONTROL_FREQUENCY_HZ,
        "history": "previous clipped policy action at raw observation indices 36:48",
    }


def percentile(values: Sequence[float], probability: float) -> float:
    if not values:
        raise ValueError("cannot compute percentile of an empty sequence")
    if not 0.0 <= probability <= 1.0:
        raise ValueError("percentile probability must be between zero and one")
    ordered = sorted(float(item) for item in values)
    index = int(round((len(ordered) - 1) * probability))
    return ordered[index]
