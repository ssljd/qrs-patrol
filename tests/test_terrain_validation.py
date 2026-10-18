import copy
from pathlib import Path
import unittest

from qrs_patrol.locomotion.terrain import (
    TERRAIN_SCENARIOS,
    audit_terrain_results,
    audit_terrain_worlds,
    load_terrain_protocol,
)


ROOT = Path(__file__).resolve().parents[1]


class TerrainValidationTest(unittest.TestCase):
    def setUp(self):
        self.protocol = load_terrain_protocol(ROOT / "configs/experiments/terrain_validation.yaml")

    def test_protocol_freezes_three_distinct_physical_scenarios(self):
        self.assertEqual(tuple(self.protocol["scenarios"]), TERRAIN_SCENARIOS)
        self.assertEqual(self.protocol["lower_level_controller"], "position")
        self.assertEqual(self.protocol["scenarios"]["slope"]["slope_degrees"], 5.0)
        self.assertEqual(self.protocol["scenarios"]["stairs"]["step_count"], 3)
        self.assertEqual(
            self.protocol["scenarios"]["low_friction"]["friction_coefficient"],
            0.70,
        )

    def test_world_audit_checks_geometry_and_friction(self):
        checks = audit_terrain_worlds(ROOT, self.protocol)
        self.assertTrue(checks)
        self.assertTrue(all(checks.values()), checks)

    def test_result_audit_recomputes_progress_and_safety(self):
        results = {}
        for name in TERRAIN_SCENARIOS:
            results[name] = {
                "experiment_id": "P01-E15-M1-TERRAIN",
                "scenario": name,
                "sample_count": 20,
                "safe_stop_seen": False,
                "safety_reason": "",
                "steady_state_policy_frequency_hz": 50.0,
                "maximum_policy_p95_latency_ms": 2.0,
                "minimum_contact_feet": 2,
                "maximum_tilt_rad": 0.2,
                "maximum_joint_velocity_radps": 8.0,
                "local_displacement_x_m": 0.30,
                "local_displacement_y_m": 0.02,
                "maximum_height_gain_m": 0.02,
                "terrain_elevation_gain_m": 0.02,
                "maximum_foot_lift_m": 0.02,
                "yaw_change_rad": 0.1,
                "final_status": {"lower_level_controller": "position"},
            }
        audit = audit_terrain_results(ROOT, self.protocol, results)
        self.assertEqual(audit["status"], "passed")

        failed_results = copy.deepcopy(results)
        failed_results["stairs"]["maximum_foot_lift_m"] = 0.0
        failed_results["low_friction"]["safe_stop_seen"] = True
        failed = audit_terrain_results(ROOT, self.protocol, failed_results)
        self.assertEqual(failed["status"], "failed")
        self.assertIn("stairs.foot_lift", failed["failed_checks"])
        self.assertIn("low_friction.safe", failed["failed_checks"])

    def test_missing_scenario_is_rejected(self):
        with self.assertRaisesRegex(ValueError, "missing terrain results"):
            audit_terrain_results(ROOT, self.protocol, {})


if __name__ == "__main__":
    unittest.main()
