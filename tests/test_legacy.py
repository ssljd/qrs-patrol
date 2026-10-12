from pathlib import Path
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from qrs_patrol.legacy import _prepare_log_root, split_qrs_arguments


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


if __name__ == "__main__":
    unittest.main()
