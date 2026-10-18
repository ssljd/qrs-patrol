from pathlib import Path
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from qrs_patrol.training.reports.robustness import select_valid_run


class RobustnessReportTest(unittest.TestCase):
    def test_selects_only_the_requested_batch(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            evidence = root / "dr3/20261013_s2/evidence"
            checkpoint = evidence / "training/run"
            checkpoint.mkdir(parents=True)
            (evidence / "training.status").write_text("0\n", encoding="utf-8")
            (checkpoint / "model_300.pt").touch()
            self.assertEqual(
                select_valid_run(root, "dr3", 2, "20261013"),
                root / "dr3/20261013_s2",
            )


if __name__ == "__main__":
    unittest.main()
