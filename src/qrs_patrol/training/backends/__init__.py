"""Pluggable reinforcement-learning backends for the shared locomotion task."""

from qrs_patrol.training.backends.base import reset_runner_state
from qrs_patrol.training.backends.registry import (
    AlgorithmSpec,
    apply_algorithm_spec,
    available_algorithms,
    create_algorithm_runner,
    load_algorithm_spec,
)

__all__ = (
    "AlgorithmSpec",
    "apply_algorithm_spec",
    "available_algorithms",
    "create_algorithm_runner",
    "load_algorithm_spec",
    "reset_runner_state",
)
