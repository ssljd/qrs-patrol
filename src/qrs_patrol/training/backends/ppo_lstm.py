"""Explicit recurrent PPO variant for partial-observation locomotion."""

from typing import Any

from qrs_patrol.training.backends.ppo import PPO


class PPOLSTM(PPO):
    """PPO with an LSTM actor and critic supplied by ActorCriticRecurrent.

    Recurrent state storage, padded sequence masks and episode resets are
    handled by the shared :class:`PPO` implementation and pinned rsl_rl
    rollout storage.  This class makes the required recurrent-policy contract
    explicit and rejects accidental use with a stateless network.
    """

    def __init__(self, actor_critic: Any, *args: Any, **kwargs: Any) -> None:
        if not getattr(actor_critic, "is_recurrent", False):
            raise ValueError("PPOLSTM requires a recurrent actor-critic policy")
        super().__init__(actor_critic, *args, **kwargs)
