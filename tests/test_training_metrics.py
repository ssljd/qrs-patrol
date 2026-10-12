import json
from pathlib import Path
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from qrs_patrol.training_metrics import main, parse_training_log


COMPLETE_LOG = """
 Learning iteration 0/2
 Computation: 100 steps/s (collection: 1.0s, learning 1.0s)
 Mean reward: 1.25
 Mean episode length: 10.00
 Total timesteps: 24
 Total time: 2.00s
 Learning iteration 1/2
 Computation: 120 steps/s (collection: 1.0s, learning 1.0s)
 Mean reward: 1.10
 Mean episode length: 12.00
 Total timesteps: 48
 Total time: 4.00s
"""


class TrainingMetricsTest(unittest.TestCase):
    def test_parses_final_and_best_training_metrics(self):
        with tempfile.TemporaryDirectory() as temp_dir:
            log = Path(temp_dir) / "train.log"
            log.write_text(COMPLETE_LOG, encoding="utf-8")
            report = parse_training_log(log)
            self.assertEqual(report["status"], "complete")
            self.assertEqual(report["final_mean_reward"], 1.1)
            self.assertEqual(report["best_mean_reward"], 1.25)
            self.assertEqual(report["best_mean_reward_iteration"], 0)
            self.assertEqual(report["mean_fps"], 110.0)
            self.assertEqual(report["final_total_timesteps"], 48)

    def test_cli_refuses_to_overwrite_metrics(self):
        with tempfile.TemporaryDirectory() as temp_dir:
            root = Path(temp_dir)
            log = root / "train.log"
            output = root / "metrics.json"
            log.write_text(COMPLETE_LOG, encoding="utf-8")
            self.assertEqual(main(["--log", str(log), "--output", str(output)]), 0)
            self.assertEqual(json.loads(output.read_text())["status"], "complete")
            self.assertEqual(main(["--log", str(log), "--output", str(output)]), 1)


if __name__ == "__main__":
    unittest.main()
