"""Pure protocol and aggregation helpers for the P01 E05 evaluator."""

from __future__ import annotations

import hashlib
import json
from pathlib import Path
from typing import Any, Dict, Iterable, Mapping, Sequence, Tuple


EVALUATION_SCENARIOS: Tuple[str, ...] = (
    "flat_tracking",
    "slope",
    "stairs",
    "random_terrain",
    "push",
    "low_friction",
)
EVALUATION_SEED = 42
EVALUATION_EPISODES = 20
EVALUATION_CHECKPOINT = 300
FAILURE_TRACE_STEPS = 50
FALL_MAXIMUM_BASE_HEIGHT_M = 0.30
FALL_MINIMUM_TILT_DEG = 45.0
FALL_MINIMUM_DURATION_S = 0.20


def fall_duration_steps(dt: float) -> int:
    """Convert the frozen duration to control steps without float-ceil drift."""

    if dt <= 0:
        raise ValueError("evaluation dt must be positive")
    return max(1, int(round(FALL_MINIMUM_DURATION_S / dt)))


def validate_evaluation_arguments(
    task: str,
    scenario: str,
    episodes: int,
    num_envs: int,
    seed: int,
    checkpoint: int,
    headless: bool,
) -> None:
    """Reject an invocation that diverges from the frozen E05 protocol."""

    if task != "anymal_c_flat":
        raise ValueError("E05 requires task anymal_c_flat")
    if scenario not in EVALUATION_SCENARIOS:
        raise ValueError("E05 scenario must be one of: " + ", ".join(EVALUATION_SCENARIOS))
    if episodes != EVALUATION_EPISODES or num_envs != EVALUATION_EPISODES:
        raise ValueError("E05 requires exactly 20 episodes and 20 environments")
    if seed != EVALUATION_SEED:
        raise ValueError("E05 requires evaluation seed 42")
    if checkpoint != EVALUATION_CHECKPOINT:
        raise ValueError("E05 requires final checkpoint model_300.pt")
    if not headless:
        raise ValueError("E05 formal evaluation must run headless")


def scenario_settings(scenario: str) -> Dict[str, Any]:
    """Return explicit simulator overrides for one frozen scenario."""

    if scenario not in EVALUATION_SCENARIOS:
        raise ValueError("unknown evaluation scenario: " + scenario)
    common: Dict[str, Any] = {
        "mesh_type": "plane",
        "terrain_proportions": [1.0, 0.0, 0.0, 0.0, 0.0],
        "static_friction": 1.0,
        "dynamic_friction": 1.0,
        "randomize_friction": False,
        "friction_range": [1.0, 1.0],
        "push_robots": False,
        "push_interval_s": 5.0,
        "max_push_vel_xy": 1.0,
    }
    if scenario == "slope":
        common.update(mesh_type="trimesh", terrain_proportions=[1.0, 0.0, 0.0, 0.0, 0.0])
    elif scenario == "stairs":
        common.update(mesh_type="trimesh", terrain_proportions=[0.0, 0.0, 0.5, 0.5, 0.0])
    elif scenario == "random_terrain":
        common.update(mesh_type="trimesh", terrain_proportions=[0.1, 0.1, 0.35, 0.25, 0.2])
    elif scenario == "push":
        common["push_robots"] = True
    elif scenario == "low_friction":
        common.update(
            static_friction=0.1,
            dynamic_friction=0.1,
            randomize_friction=True,
            friction_range=[0.0, 0.0],
        )
    return common


def summarize_episodes(episodes: Sequence[Mapping[str, Any]]) -> Dict[str, Any]:
    """Aggregate complete per-episode records without hiding failures."""

    if len(episodes) != EVALUATION_EPISODES:
        raise ValueError("E05 summary requires exactly 20 episode records")
    successes = sum(bool(item["success"]) for item in episodes)
    falls = sum(bool(item["fall"]) for item in episodes)

    def mean(name: str) -> float:
        return sum(float(item[name]) for item in episodes) / len(episodes)

    return {
        "episodes": len(episodes),
        "successes": successes,
        "falls": falls,
        "success_rate": successes / len(episodes),
        "fall_rate": falls / len(episodes),
        "linear_velocity_tracking_rmse_mps": mean("linear_velocity_tracking_rmse_mps"),
        "yaw_velocity_tracking_rmse_rad_s": mean("yaw_velocity_tracking_rmse_rad_s"),
        "mean_posture_error_deg": mean("mean_posture_error_deg"),
        "energy_proxy_j": mean("energy_proxy_j"),
        "foot_slip_distance_m": mean("foot_slip_distance_m"),
        "mean_contact_foot_slip_speed_mps": mean("mean_contact_foot_slip_speed_mps"),
        "mean_episode_duration_s": mean("episode_duration_s"),
    }


def prepare_output_directory(path: Path) -> Path:
    """Create a fresh evidence directory and refuse silent overwrites."""

    resolved = path.resolve()
    resolved.mkdir(parents=True, exist_ok=True)
    if any(resolved.iterdir()):
        raise FileExistsError("evaluation output is not empty: " + str(resolved))
    return resolved


def write_json(path: Path, value: Mapping[str, Any]) -> None:
    path.write_text(json.dumps(value, indent=2, sort_keys=True) + "\n", encoding="utf-8")


def write_jsonl(path: Path, rows: Iterable[Mapping[str, Any]]) -> None:
    content = "".join(json.dumps(row, sort_keys=True) + "\n" for row in rows)
    path.write_text(content, encoding="utf-8")


def sha256_file(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()
