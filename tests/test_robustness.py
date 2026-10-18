from pathlib import Path
import json
from types import SimpleNamespace
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from qrs_patrol.training.robustness import (
    ROBUST_STAGES,
    apply_robust_stage,
    protocol_record,
)


def config():
    return SimpleNamespace(
        env=SimpleNamespace(num_observations=48),
        terrain=SimpleNamespace(),
        domain_rand=SimpleNamespace(),
        noise=SimpleNamespace(),
    )


class RobustnessTest(unittest.TestCase):
    def test_versioned_config_matches_frozen_stage_order_and_budget(self):
        path = Path(__file__).resolve().parents[1] / "configs/experiments/robustness_stages.json"
        data = json.loads(path.read_text(encoding="utf-8"))
        self.assertEqual(data["stages"], list(ROBUST_STAGES))
        self.assertEqual(data["training"]["environments"], 2048)
        self.assertEqual(data["training"]["learning_iterations"], 300)
        self.assertEqual(data["training"]["seeds"], [0, 1, 2])
        self.assertEqual(data["curriculum"]["height_observations_added"], False)

    def test_stages_add_difficulty_cumulatively(self):
        applied = {}
        for name in ROBUST_STAGES:
            cfg = config()
            applied[name] = apply_robust_stage(cfg, name)
            self.assertEqual(cfg.env.num_observations, 48)
            self.assertFalse(cfg.terrain.measure_heights)

        self.assertFalse(applied["dr0"].randomize_friction)
        self.assertTrue(applied["dr1"].randomize_friction)
        self.assertTrue(applied["dr1"].randomize_center_of_mass)
        self.assertTrue(applied["dr2"].terrain_curriculum)
        self.assertTrue(applied["dr2"].push_robots)
        self.assertTrue(applied["dr3"].observation_noise)
        self.assertEqual(applied["dr3"].action_delay_steps, (0, 2))
        self.assertEqual(applied["dr3"].motor_strength_range, (0.9, 1.1))

    def test_protocol_separates_debug_from_formal_budget(self):
        debug = protocol_record(ROBUST_STAGES["dr3"], 0, debug=True)
        formal = protocol_record(ROBUST_STAGES["dr3"], 0, debug=False)
        scale = protocol_record(
            ROBUST_STAGES["dr3"], 0, scale_environment_count=1024
        )
        self.assertEqual(debug["num_envs"], 64)
        self.assertEqual(debug["learning_iterations"], 5)
        self.assertEqual(formal["num_envs"], 2048)
        self.assertEqual(formal["learning_iterations"], 300)
        self.assertEqual(scale["experiment_id"], "P01-E07-scale")
        self.assertEqual(scale["num_envs"], 1024)
        self.assertEqual(scale["learning_iterations"], 5)
        self.assertEqual(formal["evaluation_protocol"], "P01-E05")
        self.assertFalse(formal["height_observations_added"])

    def test_rejects_observation_interface_drift(self):
        cfg = config()
        cfg.env.num_observations = 235
        with self.assertRaisesRegex(ValueError, "48-observation"):
            apply_robust_stage(cfg, "dr2")


if __name__ == "__main__":
    unittest.main()
