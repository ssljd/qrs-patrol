from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from qrs_patrol.training.reports.ablation import (
    hypothesis_assessment,
    select_valid_run,
    weighted_mean,
)


class AblationReportTest(unittest.TestCase):
    def test_weighted_mean_uses_episode_count(self):
        records = [
            {"episodes": 10, "metric": 1.0},
            {"episodes": 30, "metric": 3.0},
        ]
        self.assertEqual(weighted_mean(records, "metric"), 2.5)

    def test_orientation_hypothesis_requires_both_primary_changes(self):
        mixed = hypothesis_assessment(
            "orientation_x2",
            {"mean_posture_error_deg_delta": -1.0, "fall_rate_delta": 0.1},
        )
        supported = hypothesis_assessment(
            "orientation_x2",
            {"mean_posture_error_deg_delta": -1.0, "fall_rate_delta": -0.1},
        )
        self.assertEqual(mixed["status"], "mixed")
        self.assertEqual(supported["status"], "supported")

    def test_tracking_and_action_hypotheses_use_declared_metrics(self):
        tracking = hypothesis_assessment(
            "tracking_lin_vel_x2",
            {"linear_velocity_tracking_rmse_mps_delta": -0.01},
        )
        action = hypothesis_assessment(
            "action_rate_x2",
            {
                "energy_proxy_j_per_episode_delta": -10.0,
                "mean_contact_foot_slip_speed_mps_delta": -0.1,
            },
        )
        self.assertEqual(tracking["status"], "supported")
        self.assertEqual(action["status"], "supported")

    def test_run_selection_accepts_an_explicit_batch_id(self):
        from tempfile import TemporaryDirectory

        with TemporaryDirectory() as directory:
            root = Path(directory)
            run = root / "orientation_x2/20261013_s0/evidence"
            checkpoint = run / "training/run"
            checkpoint.mkdir(parents=True)
            (run / "training.status").write_text("0\n", encoding="utf-8")
            (checkpoint / "model_300.pt").touch()
            selected = select_valid_run(
                root, "orientation_x2", 0, batch_id="20261013"
            )
            self.assertEqual(selected, root / "orientation_x2/20261013_s0")


if __name__ == "__main__":
    unittest.main()
