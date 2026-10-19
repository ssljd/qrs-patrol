"""Stable interface shared by reinforcement-learning backend adapters."""

from abc import ABC, abstractmethod
from typing import Any, Optional


class TrainingBackend(ABC):
    """Adapt one algorithm family to the shared QRS training entry points."""

    @abstractmethod
    def configure(self, train_cfg: Any, spec: Any) -> Any:
        """Return an isolated configuration for this backend."""

    @abstractmethod
    def create_runner(
        self,
        task_registry: Any,
        env: Any,
        args: Any,
        train_cfg: Any,
        log_root: Optional[str],
        spec: Any,
    ):
        """Create a runner with the common learn/load/inference contract."""


def reset_runner_state(runner: Any, dones: Any) -> None:
    """Reset recurrent state when a runner exposes it; stateless runners do nothing."""

    reset = getattr(runner, "reset_policy", None)
    if reset is not None:
        reset(dones)
        return
    actor_critic = getattr(getattr(runner, "alg", None), "actor_critic", None)
    if actor_critic is not None:
        actor_critic.reset(dones)
