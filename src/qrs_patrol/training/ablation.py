"""Frozen single-variable definitions for the P01 E06 ablations."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any, Dict


@dataclass(frozen=True)
class RewardAblation:
    name: str
    attribute: str
    baseline_value: float
    value: float
    prediction: str

    @property
    def parameter(self) -> str:
        return "rewards.scales." + self.attribute


ABLATIONS: Dict[str, RewardAblation] = {
    "orientation_x2": RewardAblation(
        name="orientation_x2",
        attribute="orientation",
        baseline_value=-5.0,
        value=-10.0,
        prediction=(
            "Stronger posture stabilization should reduce tilt and falls, "
            "with a possible tracking or energy cost."
        ),
    ),
    "tracking_lin_vel_x2": RewardAblation(
        name="tracking_lin_vel_x2",
        attribute="tracking_lin_vel",
        baseline_value=1.0,
        value=2.0,
        prediction=(
            "Stronger linear tracking should reduce velocity RMSE, with a "
            "possible energy, slip, or stability cost."
        ),
    ),
    "action_rate_x2": RewardAblation(
        name="action_rate_x2",
        attribute="action_rate",
        baseline_value=-0.01,
        value=-0.02,
        prediction=(
            "Stronger action smoothing should reduce aggressive motion and "
            "energy or slip, with a possible tracking or rough-terrain success cost."
        ),
    ),
}


def get_ablation(name: str) -> RewardAblation:
    try:
        return ABLATIONS[name]
    except KeyError as exc:
        allowed = ", ".join(sorted(ABLATIONS))
        raise ValueError(f"E06 ablation must be one of: {allowed}") from exc


def apply_reward_ablation(env_cfg: Any, name: str) -> RewardAblation:
    """Apply exactly one reward-scale change after checking the baseline value."""

    ablation = get_ablation(name)
    scales = env_cfg.rewards.scales
    current = float(getattr(scales, ablation.attribute))
    if current != ablation.baseline_value:
        raise ValueError(
            f"E06 expected {ablation.parameter}={ablation.baseline_value}, "
            f"found {current}"
        )
    setattr(scales, ablation.attribute, ablation.value)
    return ablation


def protocol_record(ablation: RewardAblation, seed: int) -> Dict[str, Any]:
    return {
        "experiment_id": "P01-E06",
        "method": ablation.name,
        "single_variable": True,
        "parameter": ablation.parameter,
        "baseline_value": ablation.baseline_value,
        "value": ablation.value,
        "prediction": ablation.prediction,
        "seed": seed,
        "task": "anymal_c_flat",
        "num_envs": 2048,
        "learning_iterations": 300,
        "checkpoint": 300,
        "evaluation_protocol": "P01-E05",
    }
