from pathlib import Path
import unittest

from qrs_patrol.navigation.obstacles import (
    audit_results,
    load_protocol,
    oriented_footprint_clearance,
    rectangle_clearance,
)


ROOT = Path(__file__).resolve().parents[1]


class ObstacleAvoidanceTest(unittest.TestCase):
    def setUp(self):
        self.protocol = load_protocol(ROOT / "configs/experiments/e13_obstacle_scenarios.yaml")

    def test_protocol_freezes_five_repeated_scenarios_and_required_records(self):
        self.assertEqual(len(self.protocol["scenarios"]), 5)
        self.assertEqual(self.protocol["repetitions"], 2)
        self.assertEqual(
            {item["record_class"] for item in self.protocol["scenarios"]},
            {"normal", "failure", "recovery"},
        )

    def test_rectangle_clearance_is_signed(self):
        self.assertAlmostEqual(rectangle_clearance(1.0, 0.0, 0.0, 0.0, 1.0, 1.0, 0.2), 0.3)
        self.assertLess(rectangle_clearance(0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 0.2), 0.0)

    def test_oriented_footprint_clearance_matches_planner_polygon(self):
        footprint = self.protocol["robot"]["footprint"]
        self.assertGreater(
            oriented_footprint_clearance(0.0, 0.0, 0.0, footprint, 1.0, 0.0, 0.2, 0.2),
            0.0,
        )
        self.assertLess(
            oriented_footprint_clearance(0.0, 0.0, 0.0, footprint, 0.3, 0.0, 0.2, 0.2),
            0.0,
        )

    def test_audit_enforces_completion_collision_latency_and_safe_stop(self):
        episodes = []
        for scenario in self.protocol["scenarios"]:
            for repetition in (1, 2):
                safe_stop = scenario["expected_outcome"] == "safe_stop"
                episodes.append(
                    {
                        "scenario_id": scenario["id"],
                        "repetition": repetition,
                        "outcome": "safe_stop" if safe_stop else "succeeded",
                        "collision": False,
                        "minimum_clearance_m": 0.1,
                        "stop_count": 1,
                        "replanning_latency_seconds": 0.4
                        if scenario["requires_replanning"]
                        else None,
                        "path_length_m": 2.8,
                        "detour_time_seconds": 1.0,
                        "final_command_speed_mps": 0.0,
                    }
                )
        report = audit_results(self.protocol, {"episodes": episodes})
        self.assertEqual(report["evaluator_status"], "passed")
        self.assertTrue(all(report["checks"].values()))


if __name__ == "__main__":
    unittest.main()
