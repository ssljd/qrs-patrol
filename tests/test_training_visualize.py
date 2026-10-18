from pathlib import Path
import tempfile
import unittest

from qrs_patrol.training.evaluation import EVALUATION_SCENARIOS
from qrs_patrol.training.visualize import (
    format_scenario_list,
    resolve_default_checkpoint,
    split_visualization_arguments,
    visualization_plan,
)


PROJECT_ROOT = Path(__file__).resolve().parents[1]


class TrainingVisualizationTest(unittest.TestCase):
    def test_list_covers_every_frozen_reinforcement_learning_scene(self):
        output = format_scenario_list()
        for scenario in EVALUATION_SCENARIOS:
            with self.subTest(scenario=scenario):
                self.assertIn(scenario, output)

    def test_split_preserves_legged_gym_device_arguments(self):
        known, passthrough = split_visualization_arguments(
            [
                "--scenario",
                "stairs",
                "--steps",
                "120",
                "--sim_device",
                "cuda:0",
                "--rl_device",
                "cuda:0",
            ]
        )
        self.assertEqual(known.scenario, "stairs")
        self.assertEqual(known.steps, 120)
        self.assertEqual(
            passthrough,
            ["--sim_device", "cuda:0", "--rl_device", "cuda:0"],
        )

    def test_dry_run_plan_uses_the_checkpoint_behind_production_export(self):
        checkpoint = resolve_default_checkpoint(PROJECT_ROOT)
        plan = visualization_plan(PROJECT_ROOT, "random_terrain", 10)

        self.assertTrue(checkpoint.is_file())
        self.assertEqual(Path(plan["checkpoint"]), checkpoint)
        self.assertEqual(plan["backend"], "isaac_gym_preview_4")
        self.assertEqual(plan["task"], "anymal_c_flat")
        self.assertEqual(plan["scenario_settings"]["mesh_type"], "trimesh")

    def test_explicit_checkpoint_must_exist(self):
        with tempfile.TemporaryDirectory() as temporary:
            missing = Path(temporary) / "model_300.pt"
            with self.assertRaisesRegex(FileNotFoundError, "does not exist"):
                visualization_plan(
                    PROJECT_ROOT,
                    "flat_tracking",
                    10,
                    checkpoint_file=missing,
                )


if __name__ == "__main__":
    unittest.main()
