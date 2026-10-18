"""Self-contained TorchScript policy module for P01 E08."""

from __future__ import annotations

import torch


class ExportedLocomotionPolicy(torch.nn.Module):
    """Apply raw-observation preprocessing, actor inference, and action scaling."""

    def __init__(
        self,
        actor,
        observation_offset,
        observation_scale,
        default_joint_position,
        observation_clip: float,
        action_clip: float,
        action_scale: float,
    ):
        super().__init__()
        self.actor = actor
        self.register_buffer("observation_offset", observation_offset)
        self.register_buffer("observation_scale", observation_scale)
        self.register_buffer("default_joint_position", default_joint_position)
        self.observation_clip = observation_clip
        self.action_clip = action_clip
        self.action_scale = action_scale

    @torch.jit.export
    def normalize_observations(self, raw_observations):
        normalized = (
            raw_observations - self.observation_offset
        ) * self.observation_scale
        return torch.clamp(
            normalized, -self.observation_clip, self.observation_clip
        )

    def forward(self, raw_observations):
        normalized = self.normalize_observations(raw_observations)
        actions = self.actor(normalized)
        return torch.clamp(actions, -self.action_clip, self.action_clip)

    @torch.jit.export
    def joint_targets(self, raw_observations):
        actions = self.forward(raw_observations)
        return actions * self.action_scale + self.default_joint_position
