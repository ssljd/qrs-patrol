"""Frozen P01 E07 domain-randomization stages and protocol helpers."""

from __future__ import annotations

from dataclasses import asdict, dataclass
from typing import Any, Dict, Tuple


ROBUST_TASK = "qrs_anymal_c_robust"
ROBUST_SEEDS = (0, 1, 2)
ROBUST_ENVIRONMENT_COUNT = 2048
ROBUST_ITERATIONS = 300


@dataclass(frozen=True)
class RobustStage:
    name: str
    terrain_mesh_type: str
    terrain_curriculum: bool
    max_initial_terrain_level: int
    randomize_friction: bool
    friction_range: Tuple[float, float]
    randomize_base_mass: bool
    added_mass_range_kg: Tuple[float, float]
    randomize_center_of_mass: bool
    center_of_mass_range_m: Tuple[Tuple[float, float], ...]
    push_robots: bool
    push_interval_s: float
    maximum_push_velocity_mps: float
    observation_noise: bool
    observation_noise_level: float
    action_delay_steps: Tuple[int, int]
    motor_strength_range: Tuple[float, float]
    prediction: str


ROBUST_STAGES: Dict[str, RobustStage] = {
    "dr0": RobustStage(
        name="dr0",
        terrain_mesh_type="plane",
        terrain_curriculum=False,
        max_initial_terrain_level=0,
        randomize_friction=False,
        friction_range=(1.0, 1.0),
        randomize_base_mass=False,
        added_mass_range_kg=(0.0, 0.0),
        randomize_center_of_mass=False,
        center_of_mass_range_m=((0.0, 0.0), (0.0, 0.0), (0.0, 0.0)),
        push_robots=False,
        push_interval_s=8.0,
        maximum_push_velocity_mps=0.0,
        observation_noise=False,
        observation_noise_level=0.0,
        action_delay_steps=(0, 0),
        motor_strength_range=(1.0, 1.0),
        prediction="Nominal training should preserve normal-condition performance but remain fragile under stress.",
    ),
    "dr1": RobustStage(
        name="dr1",
        terrain_mesh_type="plane",
        terrain_curriculum=False,
        max_initial_terrain_level=0,
        randomize_friction=True,
        friction_range=(0.7, 1.3),
        randomize_base_mass=True,
        added_mass_range_kg=(-2.0, 2.0),
        randomize_center_of_mass=True,
        center_of_mass_range_m=((-0.02, 0.02), (-0.02, 0.02), (-0.01, 0.01)),
        push_robots=False,
        push_interval_s=8.0,
        maximum_push_velocity_mps=0.0,
        observation_noise=False,
        observation_noise_level=0.0,
        action_delay_steps=(0, 0),
        motor_strength_range=(1.0, 1.0),
        prediction="Physics randomization should improve low-friction robustness without materially reducing flat tracking.",
    ),
    "dr2": RobustStage(
        name="dr2",
        terrain_mesh_type="trimesh",
        terrain_curriculum=True,
        max_initial_terrain_level=0,
        randomize_friction=True,
        friction_range=(0.7, 1.3),
        randomize_base_mass=True,
        added_mass_range_kg=(-2.0, 2.0),
        randomize_center_of_mass=True,
        center_of_mass_range_m=((-0.02, 0.02), (-0.02, 0.02), (-0.01, 0.01)),
        push_robots=True,
        push_interval_s=8.0,
        maximum_push_velocity_mps=0.8,
        observation_noise=False,
        observation_noise_level=0.0,
        action_delay_steps=(0, 0),
        motor_strength_range=(1.0, 1.0),
        prediction="Terrain curriculum and pushes should improve rough-terrain and push success at a bounded nominal cost.",
    ),
    "dr3": RobustStage(
        name="dr3",
        terrain_mesh_type="trimesh",
        terrain_curriculum=True,
        max_initial_terrain_level=0,
        randomize_friction=True,
        friction_range=(0.7, 1.3),
        randomize_base_mass=True,
        added_mass_range_kg=(-2.0, 2.0),
        randomize_center_of_mass=True,
        center_of_mass_range_m=((-0.02, 0.02), (-0.02, 0.02), (-0.01, 0.01)),
        push_robots=True,
        push_interval_s=8.0,
        maximum_push_velocity_mps=0.8,
        observation_noise=True,
        observation_noise_level=0.5,
        action_delay_steps=(0, 2),
        motor_strength_range=(0.9, 1.1),
        prediction="Sensor and actuator uncertainty should improve full stress robustness while limiting flat success loss to five points.",
    ),
}


def get_robust_stage(name: str) -> RobustStage:
    try:
        return ROBUST_STAGES[name]
    except KeyError as exc:
        raise ValueError(
            "E07 robust stage must be one of: " + ", ".join(ROBUST_STAGES)
        ) from exc


def apply_robust_stage(env_cfg: Any, name: str) -> RobustStage:
    """Apply one cumulative E07 stage while preserving the 48-value observation ABI."""

    stage = get_robust_stage(name)
    if int(env_cfg.env.num_observations) != 48:
        raise ValueError("E07 requires the anymal_c_flat 48-observation interface")

    env_cfg.terrain.mesh_type = stage.terrain_mesh_type
    env_cfg.terrain.measure_heights = False
    env_cfg.terrain.curriculum = stage.terrain_curriculum
    env_cfg.terrain.max_init_terrain_level = stage.max_initial_terrain_level
    env_cfg.terrain.num_rows = 10
    env_cfg.terrain.num_cols = 20
    env_cfg.terrain.terrain_proportions = [0.1, 0.1, 0.35, 0.25, 0.2]

    domain = env_cfg.domain_rand
    domain.randomize_friction = stage.randomize_friction
    domain.friction_range = list(stage.friction_range)
    domain.randomize_base_mass = stage.randomize_base_mass
    domain.added_mass_range = list(stage.added_mass_range_kg)
    domain.randomize_center_of_mass = stage.randomize_center_of_mass
    domain.center_of_mass_range = [list(item) for item in stage.center_of_mass_range_m]
    domain.push_robots = stage.push_robots
    domain.push_interval_s = stage.push_interval_s
    domain.max_push_vel_xy = stage.maximum_push_velocity_mps
    domain.action_delay_steps = list(stage.action_delay_steps)
    domain.motor_strength_range = list(stage.motor_strength_range)

    env_cfg.noise.add_noise = stage.observation_noise
    env_cfg.noise.noise_level = stage.observation_noise_level
    return stage


def protocol_record(
    stage: RobustStage,
    seed: int,
    debug: bool = False,
    scale_environment_count: int = 0,
) -> Dict[str, Any]:
    if debug and scale_environment_count:
        raise ValueError("E07 protocol cannot be both debug and scale")
    environments = (
        64 if debug else scale_environment_count or ROBUST_ENVIRONMENT_COUNT
    )
    iterations = 5 if debug or scale_environment_count else ROBUST_ITERATIONS
    experiment_id = (
        "P01-E07-debug"
        if debug
        else "P01-E07-scale"
        if scale_environment_count
        else "P01-E07"
    )
    record = asdict(stage)
    record.update(
        {
            "experiment_id": experiment_id,
            "method": stage.name,
            "cumulative_randomization": True,
            "seed": seed,
            "task": ROBUST_TASK,
            "evaluation_task": "anymal_c_flat",
            "num_envs": environments,
            "learning_iterations": iterations,
            "checkpoint": iterations,
            "observation_count": 48,
            "height_observations_added": False,
            "evaluation_protocol": "P01-E05",
            "normal_success_drop_limit_points": 5.0,
        }
    )
    return record
