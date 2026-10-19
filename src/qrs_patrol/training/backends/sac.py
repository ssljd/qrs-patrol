"""Native off-policy Soft Actor-Critic backend for vectorized Isaac Gym tasks."""

import copy
from datetime import datetime
import distutils.version  # noqa: F401 - required by torch 1.10 TensorBoard shim
import importlib
import math
from pathlib import Path
import time
from typing import Any, Dict, Optional, Sequence, Tuple

import torch
import torch.nn as nn
from torch.distributions import Normal
from torch.optim import Adam
from torch.utils.tensorboard import SummaryWriter

from qrs_patrol.training.backends.base import TrainingBackend


_REQUIRED_POLICY_FIELDS = {"actor_hidden_dims", "critic_hidden_dims"}
_REQUIRED_ALGORITHM_FIELDS = {
    "replay_capacity",
    "replay_device",
    "batch_size",
    "learning_starts",
    "updates_per_step",
    "actor_learning_rate",
    "critic_learning_rate",
    "temperature_learning_rate",
    "initial_temperature",
    "learn_temperature",
    "gamma",
    "tau",
    "reward_scale",
    "log_std_min",
    "log_std_max",
}


def _mlp(input_size: int, hidden_sizes: Sequence[int], output_size: int) -> nn.Sequential:
    layers = []
    size = input_size
    for hidden_size in hidden_sizes:
        layers.extend((nn.Linear(size, hidden_size), nn.ReLU()))
        size = hidden_size
    layers.append(nn.Linear(size, output_size))
    return nn.Sequential(*layers)


class SquashedGaussianActor(nn.Module):
    """Gaussian policy with a tanh transform for actions in [-1, 1]."""

    def __init__(
        self,
        observation_size: int,
        action_size: int,
        hidden_sizes: Sequence[int],
        log_std_min: float,
        log_std_max: float,
    ) -> None:
        super().__init__()
        self.network = _mlp(observation_size, hidden_sizes, action_size * 2)
        self.action_size = action_size
        self.log_std_min = log_std_min
        self.log_std_max = log_std_max

    def forward(self, observations: torch.Tensor) -> Tuple[torch.Tensor, torch.Tensor]:
        mean, log_std = self.network(observations).split(self.action_size, dim=-1)
        return mean, log_std.clamp(self.log_std_min, self.log_std_max)

    def sample(
        self, observations: torch.Tensor
    ) -> Tuple[torch.Tensor, torch.Tensor]:
        mean, log_std = self(observations)
        distribution = Normal(mean, log_std.exp())
        latent = distribution.rsample()
        actions = torch.tanh(latent)
        log_probability = distribution.log_prob(latent)
        log_probability -= torch.log(1.0 - actions.pow(2) + 1e-6)
        return actions, log_probability.sum(dim=-1, keepdim=True)

    def deterministic(self, observations: torch.Tensor) -> torch.Tensor:
        mean, _ = self(observations)
        return torch.tanh(mean)


class TwinCritic(nn.Module):
    """Independent Q-functions used to reduce positive value bias."""

    def __init__(
        self, observation_size: int, action_size: int, hidden_sizes: Sequence[int]
    ) -> None:
        super().__init__()
        input_size = observation_size + action_size
        self.q1 = _mlp(input_size, hidden_sizes, 1)
        self.q2 = _mlp(input_size, hidden_sizes, 1)

    def forward(
        self, observations: torch.Tensor, actions: torch.Tensor
    ) -> Tuple[torch.Tensor, torch.Tensor]:
        inputs = torch.cat((observations, actions), dim=-1)
        return self.q1(inputs), self.q2(inputs)


class ReplayBuffer:
    """Fixed-size replay storage, kept on CPU by default to preserve GPU memory."""

    def __init__(
        self,
        capacity: int,
        observation_size: int,
        action_size: int,
        device: str,
    ) -> None:
        if capacity < 1:
            raise ValueError("SAC replay capacity must be positive")
        self.capacity = capacity
        self.device = torch.device(device)
        self.observations = torch.empty(
            capacity, observation_size, dtype=torch.float32, device=self.device
        )
        self.next_observations = torch.empty_like(self.observations)
        self.actions = torch.empty(
            capacity, action_size, dtype=torch.float32, device=self.device
        )
        self.rewards = torch.empty(capacity, 1, dtype=torch.float32, device=self.device)
        self.dones = torch.empty_like(self.rewards)
        self.position = 0
        self.size = 0

    def add(
        self,
        observations: torch.Tensor,
        actions: torch.Tensor,
        rewards: torch.Tensor,
        next_observations: torch.Tensor,
        dones: torch.Tensor,
    ) -> None:
        batch_size = observations.shape[0]
        if batch_size >= self.capacity:
            observations = observations[-self.capacity :]
            actions = actions[-self.capacity :]
            rewards = rewards[-self.capacity :]
            next_observations = next_observations[-self.capacity :]
            dones = dones[-self.capacity :]
            batch_size = self.capacity
        indices = (
            torch.arange(batch_size, device=self.device) + self.position
        ) % self.capacity
        self.observations[indices] = observations.detach().to(self.device)
        self.actions[indices] = actions.detach().to(self.device)
        self.rewards[indices] = rewards.detach().reshape(-1, 1).to(self.device)
        self.next_observations[indices] = next_observations.detach().to(self.device)
        self.dones[indices] = dones.detach().reshape(-1, 1).to(self.device)
        self.position = (self.position + batch_size) % self.capacity
        self.size = min(self.size + batch_size, self.capacity)

    def sample(
        self, batch_size: int, target_device: torch.device
    ) -> Tuple[torch.Tensor, ...]:
        if self.size < batch_size:
            raise ValueError("SAC replay buffer does not contain one full batch")
        indices = torch.randint(self.size, (batch_size,), device=self.device)
        return tuple(
            value[indices].to(target_device)
            for value in (
                self.observations,
                self.actions,
                self.rewards,
                self.next_observations,
                self.dones,
            )
        )


class SAC:
    """Entropy-regularized actor-critic optimization independent of rsl_rl PPO."""

    def __init__(
        self,
        observation_size: int,
        action_size: int,
        actor_hidden_sizes: Sequence[int],
        critic_hidden_sizes: Sequence[int],
        config: Dict[str, Any],
        device: torch.device,
    ) -> None:
        self.device = device
        self.gamma = float(config["gamma"])
        self.tau = float(config["tau"])
        self.reward_scale = float(config["reward_scale"])
        self.learn_temperature = bool(config["learn_temperature"])
        self.target_entropy = float(config.get("target_entropy", -action_size))
        self.actor = SquashedGaussianActor(
            observation_size,
            action_size,
            actor_hidden_sizes,
            float(config["log_std_min"]),
            float(config["log_std_max"]),
        ).to(device)
        self.critic = TwinCritic(
            observation_size, action_size, critic_hidden_sizes
        ).to(device)
        self.target_critic = copy.deepcopy(self.critic).requires_grad_(False)
        self.actor_optimizer = Adam(
            self.actor.parameters(), lr=float(config["actor_learning_rate"])
        )
        self.critic_optimizer = Adam(
            self.critic.parameters(), lr=float(config["critic_learning_rate"])
        )
        self.log_alpha = torch.tensor(
            math.log(float(config["initial_temperature"])),
            dtype=torch.float32,
            device=device,
            requires_grad=self.learn_temperature,
        )
        self.alpha_optimizer = (
            Adam((self.log_alpha,), lr=float(config["temperature_learning_rate"]))
            if self.learn_temperature
            else None
        )

    @property
    def alpha(self) -> torch.Tensor:
        return self.log_alpha.exp()

    def update(self, batch: Tuple[torch.Tensor, ...]) -> Dict[str, float]:
        observations, actions, rewards, next_observations, dones = batch
        with torch.no_grad():
            next_actions, next_log_probability = self.actor.sample(next_observations)
            next_q1, next_q2 = self.target_critic(next_observations, next_actions)
            next_value = torch.minimum(next_q1, next_q2)
            next_value -= self.alpha.detach() * next_log_probability
            target = self.reward_scale * rewards
            target += self.gamma * (1.0 - dones) * next_value

        q1, q2 = self.critic(observations, actions)
        critic_loss = (q1 - target).pow(2).mean() + (q2 - target).pow(2).mean()
        self.critic_optimizer.zero_grad()
        critic_loss.backward()
        self.critic_optimizer.step()

        for parameter in self.critic.parameters():
            parameter.requires_grad_(False)
        sampled_actions, log_probability = self.actor.sample(observations)
        sampled_q1, sampled_q2 = self.critic(observations, sampled_actions)
        actor_loss = (
            self.alpha.detach() * log_probability
            - torch.minimum(sampled_q1, sampled_q2)
        ).mean()
        self.actor_optimizer.zero_grad()
        actor_loss.backward()
        self.actor_optimizer.step()
        for parameter in self.critic.parameters():
            parameter.requires_grad_(True)

        alpha_loss = torch.zeros((), device=self.device)
        if self.alpha_optimizer is not None:
            alpha_loss = -(
                self.log_alpha * (log_probability + self.target_entropy).detach()
            ).mean()
            self.alpha_optimizer.zero_grad()
            alpha_loss.backward()
            self.alpha_optimizer.step()

        with torch.no_grad():
            for target_parameter, parameter in zip(
                self.target_critic.parameters(), self.critic.parameters()
            ):
                target_parameter.mul_(1.0 - self.tau).add_(parameter, alpha=self.tau)

        return {
            "actor_loss": float(actor_loss.item()),
            "critic_loss": float(critic_loss.item()),
            "alpha_loss": float(alpha_loss.item()),
            "alpha": float(self.alpha.detach().item()),
        }


class SACRunner:
    """Vectorized off-policy runner with the QRS runner compatibility surface."""

    def __init__(
        self,
        env: Any,
        train_cfg: Any,
        log_dir: Optional[str],
        spec: Any,
        device: str,
    ) -> None:
        self.env = env
        self.train_cfg = train_cfg
        self.log_dir = log_dir
        self.device = torch.device(device)
        self.writer = None
        self.current_learning_iteration = 0
        self.total_updates = 0
        self.tot_timesteps = 0
        self.tot_time = 0.0
        algorithm_config = {
            key: value for key, value in spec.algorithm.items()
        }
        actor_hidden_sizes = tuple(spec.policy["actor_hidden_dims"])
        critic_hidden_sizes = tuple(spec.policy["critic_hidden_dims"])
        self.algorithm = SAC(
            env.num_obs,
            env.num_actions,
            actor_hidden_sizes,
            critic_hidden_sizes,
            algorithm_config,
            self.device,
        )
        self.replay = ReplayBuffer(
            int(algorithm_config["replay_capacity"]),
            env.num_obs,
            env.num_actions,
            str(algorithm_config["replay_device"]),
        )
        self.batch_size = int(algorithm_config["batch_size"])
        self.learning_starts = int(algorithm_config["learning_starts"])
        self.updates_per_step = int(algorithm_config["updates_per_step"])
        self.num_steps_per_env = int(train_cfg.runner.num_steps_per_env)
        self.save_interval = int(train_cfg.runner.save_interval)
        if self.batch_size > self.replay.capacity:
            raise ValueError("SAC batch_size cannot exceed replay_capacity")
        if self.batch_size < 1 or self.learning_starts < 0:
            raise ValueError("SAC batch_size must be positive and learning_starts nonnegative")
        if self.updates_per_step < 1:
            raise ValueError("SAC updates_per_step must be positive")
        self.env.reset()

    def _save_path(self, iteration: int) -> Optional[Path]:
        if self.log_dir is None:
            return None
        return Path(self.log_dir) / f"model_{iteration}.pt"

    def learn(
        self, num_learning_iterations: int, init_at_random_ep_len: bool = False
    ) -> None:
        if self.log_dir is not None and self.writer is None:
            self.writer = SummaryWriter(log_dir=self.log_dir, flush_secs=10)
        if init_at_random_ep_len:
            self.env.episode_length_buf = torch.randint_like(
                self.env.episode_length_buf,
                high=int(self.env.max_episode_length),
            )
        observations = self.env.get_observations().to(self.device)
        total_iterations = self.current_learning_iteration + num_learning_iterations
        for iteration in range(self.current_learning_iteration, total_iterations):
            started = time.monotonic()
            latest_metrics = None
            reward_total = 0.0
            for _ in range(self.num_steps_per_env):
                if self.replay.size < self.learning_starts:
                    actions = torch.empty(
                        self.env.num_envs,
                        self.env.num_actions,
                        device=self.device,
                    ).uniform_(-1.0, 1.0)
                else:
                    with torch.no_grad():
                        actions, _ = self.algorithm.actor.sample(observations)
                next_observations, _, rewards, dones, _ = self.env.step(actions)
                next_observations = next_observations.to(self.device)
                self.replay.add(
                    observations,
                    actions,
                    rewards,
                    next_observations,
                    (dones > 0).to(torch.float32),
                )
                observations = next_observations
                reward_total += float(rewards.mean().item())
                if self.replay.size >= max(self.learning_starts, self.batch_size):
                    for _ in range(self.updates_per_step):
                        latest_metrics = self.algorithm.update(
                            self.replay.sample(self.batch_size, self.device)
                        )
                        self.total_updates += 1

            self.current_learning_iteration = iteration + 1
            self.tot_timesteps += self.num_steps_per_env * self.env.num_envs
            self.tot_time += time.monotonic() - started
            if self.writer is not None:
                self.writer.add_scalar(
                    "Train/mean_reward_per_step",
                    reward_total / self.num_steps_per_env,
                    iteration,
                )
                self.writer.add_scalar("Replay/size", self.replay.size, iteration)
                if latest_metrics is not None:
                    for name, value in latest_metrics.items():
                        self.writer.add_scalar("Loss/" + name, value, iteration)
            if iteration % self.save_interval == 0:
                path = self._save_path(iteration)
                if path is not None:
                    self.save(str(path))

        final_path = self._save_path(self.current_learning_iteration)
        if final_path is not None:
            self.save(str(final_path))

    def save(self, path: str) -> None:
        payload = {
            "algorithm": "sac",
            "actor_state_dict": self.algorithm.actor.state_dict(),
            "critic_state_dict": self.algorithm.critic.state_dict(),
            "target_critic_state_dict": self.algorithm.target_critic.state_dict(),
            "actor_optimizer_state_dict": self.algorithm.actor_optimizer.state_dict(),
            "critic_optimizer_state_dict": self.algorithm.critic_optimizer.state_dict(),
            "log_alpha": self.algorithm.log_alpha.detach().cpu(),
            "iter": self.current_learning_iteration,
            "total_updates": self.total_updates,
        }
        if self.algorithm.alpha_optimizer is not None:
            payload["alpha_optimizer_state_dict"] = (
                self.algorithm.alpha_optimizer.state_dict()
            )
        torch.save(payload, path)

    def load(self, path: str, load_optimizer: bool = True):
        payload = torch.load(path, map_location=self.device)
        if payload.get("algorithm") != "sac":
            raise ValueError("checkpoint is not a QRS SAC checkpoint: " + path)
        self.algorithm.actor.load_state_dict(payload["actor_state_dict"])
        self.algorithm.critic.load_state_dict(payload["critic_state_dict"])
        self.algorithm.target_critic.load_state_dict(
            payload["target_critic_state_dict"]
        )
        self.algorithm.log_alpha.data.copy_(payload["log_alpha"].to(self.device))
        if load_optimizer:
            self.algorithm.actor_optimizer.load_state_dict(
                payload["actor_optimizer_state_dict"]
            )
            self.algorithm.critic_optimizer.load_state_dict(
                payload["critic_optimizer_state_dict"]
            )
            if (
                self.algorithm.alpha_optimizer is not None
                and "alpha_optimizer_state_dict" in payload
            ):
                self.algorithm.alpha_optimizer.load_state_dict(
                    payload["alpha_optimizer_state_dict"]
                )
        self.current_learning_iteration = int(payload.get("iter", 0))
        self.total_updates = int(payload.get("total_updates", 0))
        return None

    def get_inference_policy(self, device: Optional[str] = None):
        if device is not None:
            self.device = torch.device(device)
            self.algorithm.actor.to(self.device)
        self.algorithm.actor.eval()
        return self.algorithm.actor.deterministic

    @staticmethod
    def reset_policy(dones: Any) -> None:
        return None


class SACBackend(TrainingBackend):
    """Configure and construct the native SAC runner."""

    def configure(self, train_cfg: Any, spec: Any) -> Any:
        missing_policy = sorted(_REQUIRED_POLICY_FIELDS - set(spec.policy))
        missing_algorithm = sorted(_REQUIRED_ALGORITHM_FIELDS - set(spec.algorithm))
        if missing_policy or missing_algorithm:
            missing = ["policy." + name for name in missing_policy]
            missing.extend("algorithm." + name for name in missing_algorithm)
            raise ValueError("SAC configuration is missing: " + ", ".join(missing))
        configured = copy.deepcopy(train_cfg)
        configured.runner_class_name = spec.runner_class_name
        configured.runner.policy_class_name = spec.policy_class_name
        configured.runner.algorithm_class_name = spec.algorithm_class_name
        for key, value in spec.policy.items():
            setattr(configured.policy, key, value)
        for key, value in spec.algorithm.items():
            setattr(configured.algorithm, key, value)
        return configured

    def create_runner(
        self,
        task_registry: Any,
        env: Any,
        args: Any,
        train_cfg: Any,
        log_root: Optional[str],
        spec: Any,
    ):
        del task_registry
        if args.resume:
            raise ValueError(
                "SAC training resume is not supported because replay state is not checkpointed"
            )
        from legged_gym.utils.helpers import update_cfg_from_args

        _, train_cfg = update_cfg_from_args(None, train_cfg, args)
        log_dir = None
        if log_root is not None:
            run_name = str(train_cfg.runner.run_name)
            log_dir = str(
                Path(log_root)
                / (datetime.now().strftime("%b%d_%H-%M-%S") + "_" + run_name)
            )
        try:
            module_name, symbol_name = spec.provider.split(":", 1)
        except ValueError as exc:
            raise ValueError("SAC runner provider must use module:symbol syntax") from exc
        runner_class = getattr(importlib.import_module(module_name), symbol_name)
        runner = runner_class(env, train_cfg, log_dir, spec, args.rl_device)
        return runner, train_cfg
