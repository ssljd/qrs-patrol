# SPDX-FileCopyrightText: Copyright (c) 2021 NVIDIA CORPORATION & AFFILIATES.
# SPDX-FileCopyrightText: Copyright (c) 2021 ETH Zurich, Nikita Rudin
# SPDX-License-Identifier: BSD-3-Clause
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions are met:
# 1. Redistributions of source code must retain the above copyright notice,
#    this list of conditions and the following disclaimer.
# 2. Redistributions in binary form must reproduce the above copyright notice,
#    this list of conditions and the following disclaimer in the documentation
#    and/or other materials provided with the distribution.
# 3. Neither the name of the copyright holder nor contributor names may be used
#    to endorse or promote derived products without specific prior permission.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
# AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
# IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE,
# ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
# LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
# CONSEQUENTIAL DAMAGES (INCLUDING PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
# LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND
# ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
# (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS
# SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
"""Project-local PPO algorithm and adapter for the pinned rsl_rl v1 runner.

The runner, rollout storage and actor-critic modules remain supplied by the
historical rsl_rl stack.  Keeping the optimizer here makes the clipped PPO
objective visible and replaceable without modifying that external checkout.

The PPO implementation follows the BSD-3-Clause rsl_rl v1.0.2 algorithm by
NVIDIA and ETH Zurich, adapted to use lazy imports and QRS naming.
"""

import copy
import importlib
from typing import Any, Mapping, Optional

from qrs_patrol.training.backends.base import TrainingBackend


_ALLOWED_PROFILE_OPTIONS = {
    # ActorCriticRecurrent consumes these fields although the legacy base
    # legged_gym policy config only documents them in comments.
    "policy": {"rnn_type", "rnn_hidden_size", "rnn_num_layers"},
    "algorithm": set(),
}


class PPO:
    """Clipped Proximal Policy Optimization for vectorized robot rollouts.

    ``OnPolicyRunner`` constructs this class through the provider declared in
    ``configs/algorithms/ppo.yaml``.  Imports from torch and rsl_rl are delayed
    until construction so configuration inspection remains available in a
    lightweight Python environment.
    """

    def __init__(
        self,
        actor_critic: Any,
        num_learning_epochs: int = 1,
        num_mini_batches: int = 1,
        clip_param: float = 0.2,
        gamma: float = 0.998,
        lam: float = 0.95,
        value_loss_coef: float = 1.0,
        entropy_coef: float = 0.0,
        learning_rate: float = 1e-3,
        max_grad_norm: float = 1.0,
        use_clipped_value_loss: bool = True,
        schedule: str = "fixed",
        desired_kl: Optional[float] = 0.01,
        device: str = "cpu",
    ) -> None:
        import torch.optim as optim
        from rsl_rl.storage import RolloutStorage

        self._rollout_storage_class = RolloutStorage
        self.device = device
        self.desired_kl = desired_kl
        self.schedule = schedule
        self.learning_rate = learning_rate

        self.actor_critic = actor_critic
        self.actor_critic.to(self.device)
        self.storage = None
        self.optimizer = optim.Adam(
            self.actor_critic.parameters(), lr=self.learning_rate
        )
        self.transition = RolloutStorage.Transition()

        self.clip_param = clip_param
        self.num_learning_epochs = num_learning_epochs
        self.num_mini_batches = num_mini_batches
        self.value_loss_coef = value_loss_coef
        self.entropy_coef = entropy_coef
        self.gamma = gamma
        self.lam = lam
        self.max_grad_norm = max_grad_norm
        self.use_clipped_value_loss = use_clipped_value_loss

    def init_storage(
        self,
        num_envs: int,
        num_transitions_per_env: int,
        actor_obs_shape: Any,
        critic_obs_shape: Any,
        action_shape: Any,
    ) -> None:
        """Allocate the rollout buffer expected by the legacy runner."""

        self.storage = self._rollout_storage_class(
            num_envs,
            num_transitions_per_env,
            actor_obs_shape,
            critic_obs_shape,
            action_shape,
            self.device,
        )

    def test_mode(self) -> None:
        self.actor_critic.test()

    def train_mode(self) -> None:
        self.actor_critic.train()

    def act(self, observations: Any, critic_observations: Any):
        """Sample an action and retain all values needed by the PPO ratio."""

        if self.actor_critic.is_recurrent:
            self.transition.hidden_states = self.actor_critic.get_hidden_states()
        self.transition.actions = self.actor_critic.act(observations).detach()
        self.transition.values = self.actor_critic.evaluate(
            critic_observations
        ).detach()
        self.transition.actions_log_prob = self.actor_critic.get_actions_log_prob(
            self.transition.actions
        ).detach()
        self.transition.action_mean = self.actor_critic.action_mean.detach()
        self.transition.action_sigma = self.actor_critic.action_std.detach()
        self.transition.observations = observations
        self.transition.critic_observations = critic_observations
        return self.transition.actions

    def process_env_step(self, rewards: Any, dones: Any, infos: Mapping[str, Any]) -> None:
        """Store one vectorized transition and reset completed RNN states."""

        import torch

        self.transition.rewards = rewards.clone()
        self.transition.dones = dones
        if "time_outs" in infos:
            time_outs = infos["time_outs"].unsqueeze(1).to(self.device)
            bootstrap = torch.squeeze(self.transition.values * time_outs, 1)
            self.transition.rewards += self.gamma * bootstrap
        self.storage.add_transitions(self.transition)
        self.transition.clear()
        self.actor_critic.reset(dones)

    def compute_returns(self, last_critic_observations: Any) -> None:
        last_values = self.actor_critic.evaluate(
            last_critic_observations
        ).detach()
        self.storage.compute_returns(last_values, self.gamma, self.lam)

    def _mini_batches(self):
        if self.actor_critic.is_recurrent:
            # The misspelling is part of the pinned rsl_rl v1.0.2 API.
            return self.storage.reccurent_mini_batch_generator(
                self.num_mini_batches, self.num_learning_epochs
            )
        return self.storage.mini_batch_generator(
            self.num_mini_batches, self.num_learning_epochs
        )

    def _adapt_learning_rate(
        self, mean: Any, sigma: Any, old_mean: Any, old_sigma: Any
    ) -> None:
        if self.desired_kl is None or self.schedule != "adaptive":
            return
        import torch

        with torch.inference_mode():
            kl = torch.sum(
                torch.log(sigma / old_sigma + 1e-5)
                + (
                    torch.square(old_sigma)
                    + torch.square(old_mean - mean)
                )
                / (2.0 * torch.square(sigma))
                - 0.5,
                dim=-1,
            )
            kl_mean = torch.mean(kl)
            if kl_mean > self.desired_kl * 2.0:
                self.learning_rate = max(1e-5, self.learning_rate / 1.5)
            elif 0.0 < kl_mean < self.desired_kl / 2.0:
                self.learning_rate = min(1e-2, self.learning_rate * 1.5)
            for parameter_group in self.optimizer.param_groups:
                parameter_group["lr"] = self.learning_rate

    def update(self):
        """Optimize clipped policy and value objectives over stored rollouts."""

        import torch
        import torch.nn as nn

        mean_value_loss = 0.0
        mean_surrogate_loss = 0.0
        for (
            observations,
            critic_observations,
            actions,
            target_values,
            advantages,
            returns,
            old_log_probability,
            old_mean,
            old_sigma,
            hidden_states,
            masks,
        ) in self._mini_batches():
            self.actor_critic.act(
                observations,
                masks=masks,
                hidden_states=hidden_states[0],
            )
            log_probability = self.actor_critic.get_actions_log_prob(actions)
            values = self.actor_critic.evaluate(
                critic_observations,
                masks=masks,
                hidden_states=hidden_states[1],
            )
            mean = self.actor_critic.action_mean
            sigma = self.actor_critic.action_std
            entropy = self.actor_critic.entropy

            self._adapt_learning_rate(mean, sigma, old_mean, old_sigma)

            probability_ratio = torch.exp(
                log_probability - torch.squeeze(old_log_probability)
            )
            surrogate = -torch.squeeze(advantages) * probability_ratio
            clipped_surrogate = -torch.squeeze(advantages) * torch.clamp(
                probability_ratio,
                1.0 - self.clip_param,
                1.0 + self.clip_param,
            )
            surrogate_loss = torch.max(surrogate, clipped_surrogate).mean()

            if self.use_clipped_value_loss:
                clipped_values = target_values + (values - target_values).clamp(
                    -self.clip_param, self.clip_param
                )
                value_loss = torch.max(
                    (values - returns).pow(2),
                    (clipped_values - returns).pow(2),
                ).mean()
            else:
                value_loss = (returns - values).pow(2).mean()

            loss = (
                surrogate_loss
                + self.value_loss_coef * value_loss
                - self.entropy_coef * entropy.mean()
            )
            self.optimizer.zero_grad()
            loss.backward()
            nn.utils.clip_grad_norm_(
                self.actor_critic.parameters(), self.max_grad_norm
            )
            self.optimizer.step()
            mean_value_loss += value_loss.item()
            mean_surrogate_loss += surrogate_loss.item()

        update_count = self.num_learning_epochs * self.num_mini_batches
        mean_value_loss /= update_count
        mean_surrogate_loss /= update_count
        self.storage.clear()
        return mean_value_loss, mean_surrogate_loss


def _apply_values(target: Any, values: Mapping[str, Any], section: str) -> None:
    for key, value in values.items():
        if not hasattr(target, key) and key not in _ALLOWED_PROFILE_OPTIONS[section]:
            raise ValueError(f"unknown {section} option for pinned rsl_rl: {key}")
        setattr(target, key, value)


class RslRlBackend(TrainingBackend):
    """Use legged_gym's OnPolicyRunner without modifying either external repo."""

    def configure(self, train_cfg: Any, spec: Any) -> Any:
        configured = copy.deepcopy(train_cfg)
        if configured.runner_class_name != spec.runner_class_name:
            raise ValueError(
                "algorithm runner is unavailable in the pinned stack: "
                + spec.runner_class_name
            )
        configured.runner.policy_class_name = spec.policy_class_name
        configured.runner.algorithm_class_name = spec.algorithm_class_name
        _apply_values(configured.policy, spec.policy, "policy")
        _apply_values(configured.algorithm, spec.algorithm, "algorithm")
        return configured

    @staticmethod
    def _install_algorithm_provider(spec: Any) -> None:
        if spec.provider == "rsl_rl":
            return
        try:
            module_name, symbol_name = spec.provider.split(":", 1)
        except ValueError as exc:
            raise ValueError("algorithm provider must use module:symbol syntax") from exc
        provider_module = importlib.import_module(module_name)
        algorithm_class = getattr(provider_module, symbol_name)
        runner_module = importlib.import_module("rsl_rl.runners.on_policy_runner")
        setattr(runner_module, spec.algorithm_class_name, algorithm_class)

    def create_runner(
        self,
        task_registry: Any,
        env: Any,
        args: Any,
        train_cfg: Any,
        log_root: Optional[str],
        spec: Any,
    ):
        self._install_algorithm_provider(spec)
        return task_registry.make_alg_runner(
            env=env,
            args=args,
            train_cfg=train_cfg,
            log_root=log_root,
        )
