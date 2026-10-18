from pathlib import Path
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from qrs_patrol.training.runner import (
    _prepare_log_root,
    split_qrs_arguments,
    validate_ablation_arguments,
    validate_baseline_arguments,
    validate_robust_arguments,
    validate_scale_environment_count,
)


class LegacyEntrypointTest(unittest.TestCase):
    def test_splits_qrs_and_legged_gym_arguments(self):
        known, passthrough = split_qrs_arguments(
            [
                "train",
                "--log-root",
                "/tmp/qrs-run",
                "--task",
                "anymal_c_flat",
                "--headless",
            ]
        )
        self.assertEqual(known.mode, "train")
        self.assertEqual(known.log_root, Path("/tmp/qrs-run"))
        self.assertEqual(
            passthrough, ["--task", "anymal_c_flat", "--headless"]
        )

    def test_training_log_root_must_be_empty(self):
        with tempfile.TemporaryDirectory() as temp_dir:
            root = Path(temp_dir) / "training"
            self.assertEqual(_prepare_log_root(root), root.resolve())
            (root / "existing.txt").write_text("occupied\n", encoding="utf-8")
            with self.assertRaisesRegex(FileExistsError, "not empty"):
                _prepare_log_root(root)

    def test_scale_environment_count_is_strictly_limited(self):
        for count in (512, 1024, 2048):
            with self.subTest(count=count):
                self.assertEqual(validate_scale_environment_count(count), count)
        for count in (None, 64, 4096):
            with self.subTest(count=count):
                with self.assertRaisesRegex(ValueError, "512, 1024, 2048"):
                    validate_scale_environment_count(count)

    def test_baseline_arguments_are_frozen(self):
        for seed in (0, 1, 2):
            validate_baseline_arguments(seed, 2048, 300)
        for arguments in ((3, 2048, 300), (0, 1024, 300), (0, 2048, 299)):
            with self.subTest(arguments=arguments):
                with self.assertRaisesRegex(ValueError, "E04 baseline"):
                    validate_baseline_arguments(*arguments)

    def test_ablation_arguments_are_frozen(self):
        variants = ("orientation_x2", "tracking_lin_vel_x2", "action_rate_x2")
        for variant in variants:
            for seed in (0, 1, 2):
                validate_ablation_arguments(
                    variant, seed, 2048, 300, "anymal_c_flat"
                )
        invalid = (
            (None, 0, 2048, 300, "anymal_c_flat"),
            ("unknown", 0, 2048, 300, "anymal_c_flat"),
            ("orientation_x2", 3, 2048, 300, "anymal_c_flat"),
            ("orientation_x2", 0, 1024, 300, "anymal_c_flat"),
            ("orientation_x2", 0, 2048, 299, "anymal_c_flat"),
            ("orientation_x2", 0, 2048, 300, "anymal_c_rough"),
        )
        for arguments in invalid:
            with self.subTest(arguments=arguments):
                with self.assertRaisesRegex(ValueError, "E06"):
                    validate_ablation_arguments(*arguments)

    def test_robust_arguments_have_separate_debug_and_formal_budgets(self):
        for stage in ("dr0", "dr1", "dr2", "dr3"):
            validate_robust_arguments(
                stage, 0, 64, 5, "qrs_anymal_c_robust", debug=True
            )
            validate_robust_arguments(
                stage, 2, 2048, 300, "qrs_anymal_c_robust", debug=False
            )
            for count in (512, 1024, 2048):
                validate_robust_arguments(
                    stage,
                    0,
                    count,
                    5,
                    "qrs_anymal_c_robust",
                    debug=False,
                    scale_stage=True,
                )
        invalid = (
            ("unknown", 0, 2048, 300, "qrs_anymal_c_robust", False),
            ("dr0", 3, 2048, 300, "qrs_anymal_c_robust", False),
            ("dr0", 0, 64, 5, "anymal_c_flat", True),
            ("dr0", 0, 2048, 5, "qrs_anymal_c_robust", False),
            ("dr0", 0, 64, 300, "qrs_anymal_c_robust", True),
            ("dr3", 0, 64, 5, "qrs_anymal_c_robust", False, True),
            ("dr3", 0, 512, 300, "qrs_anymal_c_robust", False, True),
        )
        for arguments in invalid:
            with self.subTest(arguments=arguments):
                with self.assertRaisesRegex(ValueError, "E07"):
                    validate_robust_arguments(*arguments)


if __name__ == "__main__":
    unittest.main()
