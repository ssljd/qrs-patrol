import copy
from pathlib import Path
import tempfile
import unittest

from qrs_patrol.benchmark import (
    REQUIRED_CONDITIONS,
    REQUIRED_SCENES,
    audit_campaign,
    build_episode_plan,
    load_benchmark_protocol,
    load_scene_catalog,
    main,
)


ROOT = Path(__file__).resolve().parents[1]


class BenchmarkProtocolTest(unittest.TestCase):
    def setUp(self):
        self.catalog = load_scene_catalog(ROOT / "configs/runtime/scenes.yaml", ROOT)
        self.protocol = load_benchmark_protocol(ROOT / "configs/runtime/benchmark.yaml")

    def passing_campaign(self):
        episodes = []
        for item in build_episode_plan(self.catalog, self.protocol, "M0"):
            condition = item["condition"]
            episodes.append(
                dict(
                    item,
                    applied_perturbations=list(
                        self.protocol["conditions"][condition]["requirements"]
                    ),
                    locomotion_success=True,
                    fell=False,
                    route_completed=True,
                    checkpoint_errors_m=[0.10, 0.12, 0.08, 0.11],
                    collision=False,
                    minimum_clearance_m=0.18,
                    replanning_latencies_seconds=[0.15, 0.22],
                    anomaly_counts={
                        label: {"tp": 1, "fp": 0, "fn": 0}
                        for label in self.protocol["metrics"]["anomaly_classes"]
                    },
                    inference_frequency_hz=50.0,
                    real_time_factor=0.9,
                    cpu_percent=55.0,
                    memory_percent=42.0,
                    gpu_percent=60.0,
                    fault_expected=condition != "C0",
                    fault_detected=condition != "C0",
                    fault_response_seconds=0.4 if condition != "C0" else None,
                    fault_recovered=condition != "C0",
                )
            )
        return {
            "schema_version": 1,
            "tier": "M0",
            "continuous_run_seconds": 1200.0,
            "unhandled_exceptions": 0,
            "episodes": episodes,
        }

    def test_m0_plan_has_ten_episodes_three_seeds_and_all_conditions_per_scene(self):
        plan = build_episode_plan(self.catalog, self.protocol, "M0")
        self.assertEqual(len(plan), 40)
        for scene in REQUIRED_SCENES:
            selected = [item for item in plan if item["scene"] == scene]
            self.assertEqual(len(selected), 10)
            self.assertGreaterEqual(len({item["seed"] for item in selected}), 3)
            self.assertEqual({item["condition"] for item in selected}, set(REQUIRED_CONDITIONS))

    def test_complete_campaign_passes_and_reports_every_metric_family(self):
        report = audit_campaign(self.catalog, self.protocol, self.passing_campaign())
        self.assertEqual(report["status"], "passed")
        self.assertEqual(report["failed_checks"], [])
        self.assertEqual(report["metrics"]["episode_count"], 40)
        self.assertEqual(report["metrics"]["anomaly_macro_f1"], 1.0)
        self.assertEqual(report["metrics"]["fault_detection_rate"], 1.0)

    def test_missing_condition_and_unsafe_metrics_fail_independently(self):
        campaign = self.passing_campaign()
        campaign["episodes"] = [
            item for item in campaign["episodes"] if item["condition"] != "C4"
        ]
        campaign["episodes"][0]["fell"] = True
        campaign["episodes"][0]["collision"] = True
        campaign["continuous_run_seconds"] = 1199.0
        report = audit_campaign(self.catalog, self.protocol, campaign)
        self.assertEqual(report["status"], "failed")
        self.assertIn("scene.substation_room.condition_coverage", report["failed_checks"])
        self.assertIn("metric.continuous_run", report["failed_checks"])

    def test_duplicate_episode_identity_is_rejected(self):
        campaign = self.passing_campaign()
        campaign["episodes"].append(copy.deepcopy(campaign["episodes"][0]))
        with self.assertRaisesRegex(ValueError, "duplicate episode"):
            audit_campaign(self.catalog, self.protocol, campaign)

    def test_condition_label_without_required_perturbations_is_rejected(self):
        campaign = self.passing_campaign()
        episode = next(item for item in campaign["episodes"] if item["condition"] == "C1")
        episode["applied_perturbations"] = ["terrain"]
        with self.assertRaisesRegex(ValueError, "missing perturbations"):
            audit_campaign(self.catalog, self.protocol, campaign)

    def test_cli_refuses_to_overwrite_a_plan(self):
        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory) / "plan.json"
            self.assertEqual(main(["plan", "--tier", "M0", "--output", str(output)]), 0)
            self.assertEqual(main(["plan", "--tier", "M0", "--output", str(output)]), 2)


if __name__ == "__main__":
    unittest.main()
