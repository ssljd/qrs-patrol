from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from qrs_patrol.training.ablation import ABLATIONS, apply_reward_ablation, protocol_record


class _Scales:
    orientation = -5.0
    tracking_lin_vel = 1.0
    action_rate = -0.01


class _Rewards:
    scales = _Scales()


class _Config:
    rewards = _Rewards()


class AblationTest(unittest.TestCase):
    def setUp(self):
        self.config = _Config()
        self.config.rewards = _Rewards()
        self.config.rewards.scales = _Scales()

    def test_each_variant_changes_exactly_one_scale(self):
        baseline = {
            "orientation": -5.0,
            "tracking_lin_vel": 1.0,
            "action_rate": -0.01,
        }
        for name, expected in (
            ("orientation_x2", -10.0),
            ("tracking_lin_vel_x2", 2.0),
            ("action_rate_x2", -0.02),
        ):
            with self.subTest(name=name):
                config = _Config()
                config.rewards = _Rewards()
                config.rewards.scales = _Scales()
                ablation = apply_reward_ablation(config, name)
                actual = {
                    key: getattr(config.rewards.scales, key) for key in baseline
                }
                changed = [key for key in baseline if actual[key] != baseline[key]]
                self.assertEqual(changed, [ablation.attribute])
                self.assertEqual(actual[ablation.attribute], expected)

    def test_refuses_mismatched_baseline(self):
        self.config.rewards.scales.orientation = -4.0
        with self.assertRaisesRegex(ValueError, "expected"):
            apply_reward_ablation(self.config, "orientation_x2")

    def test_protocol_declares_prediction_before_execution(self):
        record = protocol_record(ABLATIONS["action_rate_x2"], 2)
        self.assertTrue(record["single_variable"])
        self.assertTrue(record["prediction"])
        self.assertEqual(record["seed"], 2)
        self.assertEqual(record["num_envs"], 2048)
        self.assertEqual(record["learning_iterations"], 300)


if __name__ == "__main__":
    unittest.main()
