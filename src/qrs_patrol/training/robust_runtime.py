"""Isaac Gym runtime adapter for P01 E07 actuation and COM randomization."""

from __future__ import annotations

from qrs_patrol.training.robustness import ROBUST_TASK, apply_robust_stage


def register_robust_task(stage_name: str) -> str:
    """Register a fresh E07 task in the pinned legged_gym global registry."""

    import isaacgym  # noqa: F401 - Preview 4 must load before torch
    import numpy as np
    import torch
    from legged_gym.envs.anymal_c.anymal import Anymal
    from legged_gym.envs.anymal_c.flat.anymal_c_flat_config import (
        AnymalCFlatCfg,
        AnymalCFlatCfgPPO,
    )
    from legged_gym.utils.task_registry import task_registry

    class QRSRobustAnymal(Anymal):
        """Anymal with per-environment delay, motor strength, and COM offsets."""

        def _process_rigid_body_props(self, props, env_id):
            props = super()._process_rigid_body_props(props, env_id)
            domain = self.cfg.domain_rand
            if domain.randomize_center_of_mass:
                ranges = domain.center_of_mass_range
                props[0].com.x += np.random.uniform(*ranges[0])
                props[0].com.y += np.random.uniform(*ranges[1])
                props[0].com.z += np.random.uniform(*ranges[2])
            return props

        def _init_buffers(self):
            super()._init_buffers()
            domain = self.cfg.domain_rand
            maximum_delay = int(domain.action_delay_steps[1])
            self.qrs_action_history = torch.zeros(
                maximum_delay + 1,
                self.num_envs,
                self.num_actions,
                dtype=torch.float,
                device=self.device,
                requires_grad=False,
            )
            self.qrs_action_delay = torch.zeros(
                self.num_envs, dtype=torch.long, device=self.device
            )
            self.qrs_motor_strength = torch.ones(
                self.num_envs,
                self.num_actions,
                dtype=torch.float,
                device=self.device,
                requires_grad=False,
            )

        def _sample_actuation_randomization(self, env_ids):
            if len(env_ids) == 0:
                return
            delay_min, delay_max = self.cfg.domain_rand.action_delay_steps
            self.qrs_action_delay[env_ids] = torch.randint(
                int(delay_min),
                int(delay_max) + 1,
                (len(env_ids),),
                device=self.device,
            )
            strength_min, strength_max = self.cfg.domain_rand.motor_strength_range
            self.qrs_motor_strength[env_ids] = torch.empty(
                len(env_ids), self.num_actions, device=self.device
            ).uniform_(float(strength_min), float(strength_max))
            self.qrs_action_history[:, env_ids] = 0.0

        def reset_idx(self, env_ids):
            super().reset_idx(env_ids)
            if hasattr(self, "qrs_action_delay"):
                self._sample_actuation_randomization(env_ids)

        def step(self, actions):
            if self.qrs_action_history.shape[0] > 1:
                self.qrs_action_history[1:] = self.qrs_action_history[:-1].clone()
            self.qrs_action_history[0] = actions
            env_ids = torch.arange(self.num_envs, device=self.device)
            delayed_actions = self.qrs_action_history[self.qrs_action_delay, env_ids]
            return super().step(delayed_actions)

        def _compute_torques(self, actions):
            torques = super()._compute_torques(actions).view(
                self.num_envs, self.num_actions
            )
            return torques * self.qrs_motor_strength

    env_cfg = AnymalCFlatCfg()
    train_cfg = AnymalCFlatCfgPPO()
    apply_robust_stage(env_cfg, stage_name)
    task_registry.register(
        ROBUST_TASK, QRSRobustAnymal, env_cfg, train_cfg
    )
    return ROBUST_TASK
