from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace
import tempfile
import unittest

from qrs_patrol.training.backends import apply_algorithm_spec, load_algorithm_spec

try:
    import torch
except ImportError:  # The repository's lightweight test interpreter has no Torch.
    torch = None


@unittest.skipIf(torch is None, "SAC tests require the robotics_rl PyTorch environment")
class SACBackendTest(unittest.TestCase):
    class FakeEnv:
        num_obs = 48
        num_actions = 12
        num_envs = 4
        device = "cpu"
        max_episode_length = 100

        def __init__(self):
            self.episode_length_buf = torch.zeros(self.num_envs, dtype=torch.long)
            self.observations = torch.zeros(self.num_envs, self.num_obs)

        def reset(self):
            self.observations.zero_()
            return self.observations, self.observations

        def get_observations(self):
            return self.observations

        def step(self, actions):
            self.observations = torch.randn_like(self.observations) * 0.05
            rewards = -actions.square().mean(dim=1)
            dones = torch.zeros(self.num_envs, dtype=torch.bool)
            return self.observations, None, rewards, dones, {}

    def test_runner_updates_saves_loads_and_returns_bounded_actions(self):
        from qrs_patrol.training.backends.sac import SACRunner

        base = load_algorithm_spec("sac")
        algorithm = dict(base.algorithm)
        algorithm.update(
            replay_capacity=128,
            batch_size=8,
            learning_starts=8,
            updates_per_step=1,
        )
        spec = replace(base, algorithm=algorithm)
        original_cfg = SimpleNamespace(
            runner_class_name="OnPolicyRunner",
            runner=SimpleNamespace(
                num_steps_per_env=4,
                save_interval=50,
                policy_class_name="ActorCritic",
                algorithm_class_name="PPO",
            ),
            policy=SimpleNamespace(),
            algorithm=SimpleNamespace(),
        )
        train_cfg = apply_algorithm_spec(original_cfg, spec)
        self.assertEqual(train_cfg.runner_class_name, "SACRunner")
        self.assertEqual(original_cfg.runner_class_name, "OnPolicyRunner")
        with tempfile.TemporaryDirectory() as temporary:
            runner = SACRunner(self.FakeEnv(), train_cfg, temporary, spec, "cpu")
            runner.learn(2, init_at_random_ep_len=True)
            checkpoint = Path(temporary) / "model_2.pt"

            self.assertTrue(checkpoint.is_file())
            self.assertGreater(runner.total_updates, 0)
            restored = SACRunner(self.FakeEnv(), train_cfg, None, spec, "cpu")
            restored.load(str(checkpoint), load_optimizer=False)
            actions = restored.get_inference_policy("cpu")(
                torch.zeros(4, 48)
            )
            self.assertEqual(tuple(actions.shape), (4, 12))
            self.assertTrue(bool(torch.isfinite(actions).all()))
            self.assertLessEqual(float(actions.abs().max()), 1.0)


if __name__ == "__main__":
    unittest.main()
