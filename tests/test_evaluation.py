from pathlib import Path
from types import SimpleNamespace
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from qrs_patrol.training.evaluation import (
    EVALUATION_SCENARIOS,
    EVALUATION_SCENARIO_INFO,
    FALL_MAXIMUM_BASE_HEIGHT_M,
    FALL_MINIMUM_DURATION_S,
    FALL_MINIMUM_TILT_DEG,
    configure_scenario_environment,
    fall_duration_steps,
    prepare_output_directory,
    scenario_settings,
    summarize_episodes,
    validate_evaluation_arguments,
)
from qrs_patrol.training.evaluate import split_evaluation_arguments


class EvaluationProtocolTest(unittest.TestCase):
    def test_protocol_arguments_are_frozen(self):
        for scenario in EVALUATION_SCENARIOS:
            validate_evaluation_arguments(
                "anymal_c_flat", scenario, 20, 20, 42, 300, True
            )
        invalid = (
            ("anymal_c_rough", "flat_tracking", 20, 20, 42, 300, True),
            ("anymal_c_flat", "unknown", 20, 20, 42, 300, True),
            ("anymal_c_flat", "slope", 19, 20, 42, 300, True),
            ("anymal_c_flat", "stairs", 20, 20, 41, 300, True),
            ("anymal_c_flat", "push", 20, 20, 42, 250, True),
            ("anymal_c_flat", "low_friction", 20, 20, 42, 300, False),
        )
        for arguments in invalid:
            with self.subTest(arguments=arguments):
                with self.assertRaises(ValueError):
                    validate_evaluation_arguments(*arguments)

    def test_scenarios_define_distinct_perturbations(self):
        self.assertEqual(set(EVALUATION_SCENARIO_INFO), set(EVALUATION_SCENARIOS))
        self.assertEqual(scenario_settings("flat_tracking")["mesh_type"], "plane")
        self.assertEqual(scenario_settings("slope")["mesh_type"], "trimesh")
        self.assertEqual(scenario_settings("stairs")["terrain_proportions"], [0.0, 0.0, 0.5, 0.5, 0.0])
        self.assertTrue(scenario_settings("push")["push_robots"])
        self.assertEqual(scenario_settings("low_friction")["friction_range"], [0.0, 0.0])

    def test_shared_scenario_configuration_supports_evaluation_and_viewer(self):
        config = SimpleNamespace(
            seed=0,
            env=SimpleNamespace(num_envs=20, episode_length_s=0.0),
            noise=SimpleNamespace(add_noise=True),
            commands=SimpleNamespace(curriculum=True),
            domain_rand=SimpleNamespace(
                randomize_base_mass=True,
                randomize_friction=False,
                friction_range=[],
                push_robots=False,
                push_interval_s=0.0,
                max_push_vel_xy=0.0,
            ),
            asset=SimpleNamespace(terminate_after_contacts_on=["base"]),
            terrain=SimpleNamespace(
                mesh_type="plane",
                measure_heights=True,
                curriculum=True,
                selected=True,
                num_rows=1,
                num_cols=1,
                max_init_terrain_level=0,
                terrain_proportions=[],
                static_friction=1.0,
                dynamic_friction=1.0,
            ),
        )

        settings = configure_scenario_environment(config, "push", 1, 42)

        self.assertEqual(config.env.num_envs, 1)
        self.assertEqual(config.seed, 42)
        self.assertTrue(config.domain_rand.push_robots)
        self.assertEqual(config.asset.terminate_after_contacts_on, [])
        self.assertEqual(settings, scenario_settings("push"))

    def test_fall_definition_combines_height_tilt_and_duration(self):
        self.assertEqual(FALL_MAXIMUM_BASE_HEIGHT_M, 0.30)
        self.assertEqual(FALL_MINIMUM_TILT_DEG, 45.0)
        self.assertEqual(FALL_MINIMUM_DURATION_S, 0.20)
        self.assertEqual(fall_duration_steps(0.019999999552965164), 10)
        with self.assertRaises(ValueError):
            fall_duration_steps(0.0)

    def test_summary_keeps_successes_and_falls(self):
        rows = []
        for index in range(20):
            rows.append(
                {
                    "success": index < 15,
                    "fall": index >= 15,
                    "linear_velocity_tracking_rmse_mps": 0.4,
                    "yaw_velocity_tracking_rmse_rad_s": 0.2,
                    "mean_posture_error_deg": 5.0,
                    "energy_proxy_j": 10.0,
                    "foot_slip_distance_m": 0.5,
                    "mean_contact_foot_slip_speed_mps": 0.1,
                    "episode_duration_s": 18.0,
                }
            )
        summary = summarize_episodes(rows)
        self.assertEqual(summary["successes"], 15)
        self.assertEqual(summary["falls"], 5)
        self.assertEqual(summary["success_rate"], 0.75)
        self.assertEqual(summary["fall_rate"], 0.25)

    def test_output_refuses_overwrite(self):
        with tempfile.TemporaryDirectory() as temp_dir:
            output = Path(temp_dir) / "eval"
            self.assertEqual(prepare_output_directory(output), output.resolve())
            (output / "summary.json").write_text("{}\n", encoding="utf-8")
            with self.assertRaisesRegex(FileExistsError, "not empty"):
                prepare_output_directory(output)

    def test_split_keeps_legged_gym_arguments(self):
        known, passthrough = split_evaluation_arguments(
            [
                "--training-log-root", "/tmp/training",
                "--output", "/tmp/eval",
                "--scenario", "flat_tracking",
                "--episodes", "20",
                "--task", "anymal_c_flat",
                "--headless",
            ]
        )
        self.assertEqual(known.scenario, "flat_tracking")
        self.assertEqual(known.episodes, 20)
        self.assertEqual(passthrough, ["--task", "anymal_c_flat", "--headless"])


if __name__ == "__main__":
    unittest.main()
