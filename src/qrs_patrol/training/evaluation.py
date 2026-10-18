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
EVALUATION_SCENARIO_INFO: Dict[str, Dict[str, str]] = {
    "flat_tracking": {
        "title": "平地速度跟踪",
        "description": "平整高摩擦地面，无外部推扰，用于观察基础步态和速度跟踪。",
    },
    "slope": {
        "title": "坡地",
        "description": "Isaac Gym 三角网格坡地，用于观察上坡、下坡和姿态稳定性。",
    },
    "stairs": {
        "title": "台阶",
        "description": "上、下台阶混合地形，用于观察抬脚、落脚和越障能力。",
    },
    "random_terrain": {
        "title": "随机混合地形",
        "description": "随机组合坡地、粗糙坡、台阶和离散地形的综合压力场景。",
    },
    "push": {
        "title": "外力推扰",
        "description": "平地运行期间周期性施加横向外扰，用于观察恢复和平衡能力。",
    },
    "low_friction": {
        "title": "低摩擦",
        "description": "降低接触摩擦的压力场景，用于观察打滑、姿态和步态恢复。",
    },
}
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


def configure_scenario_environment(
    env_cfg: Any,
    scenario: str,
    num_envs: int,
    seed: int,
    episode_length_s: float = 20.0,
) -> Dict[str, Any]:
    """Apply one frozen evaluation scene to a legged_gym environment config."""

    if num_envs < 1:
        raise ValueError("scenario visualization requires at least one environment")
    if episode_length_s <= 0:
        raise ValueError("scenario episode length must be positive")
    settings = scenario_settings(scenario)
    env_cfg.seed = seed
    env_cfg.env.num_envs = num_envs
    env_cfg.env.episode_length_s = episode_length_s
    env_cfg.noise.add_noise = False
    env_cfg.commands.curriculum = False
    env_cfg.domain_rand.randomize_base_mass = False
    env_cfg.domain_rand.randomize_friction = settings["randomize_friction"]
    env_cfg.domain_rand.friction_range = settings["friction_range"]
    env_cfg.domain_rand.push_robots = settings["push_robots"]
    env_cfg.domain_rand.push_interval_s = settings["push_interval_s"]
    env_cfg.domain_rand.max_push_vel_xy = settings["max_push_vel_xy"]
    env_cfg.asset.terminate_after_contacts_on = []
    env_cfg.terrain.mesh_type = settings["mesh_type"]
    env_cfg.terrain.measure_heights = False
    env_cfg.terrain.curriculum = False
    env_cfg.terrain.selected = False
    env_cfg.terrain.num_rows = 4
    env_cfg.terrain.num_cols = 5
    env_cfg.terrain.max_init_terrain_level = 3
    env_cfg.terrain.terrain_proportions = settings["terrain_proportions"]
    env_cfg.terrain.static_friction = settings["static_friction"]
    env_cfg.terrain.dynamic_friction = settings["dynamic_friction"]
    return settings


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
