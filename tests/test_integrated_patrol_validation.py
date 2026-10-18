import unittest

from qrs_patrol.navigation.validation.integrated_patrol import audit_integrated_patrol


class IntegratedPatrolValidationTest(unittest.TestCase):
    def test_complete_move_base_ppo_route_passes(self):
        route = {
            "route_id": "route",
            "waypoints": [{"id": "a"}, {"id": "b"}, {"id": "c"}, {"id": "d"}],
        }
        summary = {
            "experiment_id": "P01-E15-M2-PATROL",
            "final_state": "FINISHED",
            "route_completion_rate": 1.0,
            "waypoint_records": [
                {"outcome": "succeeded", "arrival_error_m": 0.1, "arrival_heading_error_deg": 5.0}
                for _ in range(4)
            ],
        }
        probe = {
            "experiment_id": "P01-E15-M2-PATROL",
            "safe_stop_seen": False,
            "safety_reasons": [],
            "policy_sha256_values": ["abc"],
            "locomotion_seen": True,
            "move_base_active_seen": True,
            "navigation_nonzero_count": 20,
            "limited_nonzero_count": 20,
            "odometry_count": 100,
            "amcl_count": 10,
            "maximum_localization_position_error_m": 0.2,
            "maximum_truth_displacement_m": 0.4,
            "final_truth_distance_from_start_m": 0.2,
            "minimum_estimated_base_height_m": 0.3,
        }
        audit = audit_integrated_patrol(route, summary, probe, "abc")
        self.assertEqual(audit["status"], "passed")

    def test_safe_stop_is_not_hidden_by_completed_summary(self):
        route = {"route_id": "route", "waypoints": [{"id": "a"}]}
        summary = {
            "experiment_id": "P01-E15-M2-PATROL",
            "final_state": "FINISHED",
            "route_completion_rate": 1.0,
            "waypoint_records": [
                {"outcome": "succeeded", "arrival_error_m": 0.1, "arrival_heading_error_deg": 5.0}
            ],
        }
        probe = {
            "experiment_id": "P01-E15-M2-PATROL",
            "safe_stop_seen": True,
            "safety_reasons": ["tilt_limit"],
            "policy_sha256_values": ["abc"],
            "locomotion_seen": True,
            "move_base_active_seen": True,
            "navigation_nonzero_count": 20,
            "limited_nonzero_count": 20,
            "odometry_count": 100,
            "amcl_count": 10,
            "maximum_localization_position_error_m": 0.2,
            "maximum_truth_displacement_m": 0.4,
            "final_truth_distance_from_start_m": 0.2,
            "minimum_estimated_base_height_m": 0.3,
        }
        audit = audit_integrated_patrol(route, summary, probe, "abc")
        self.assertEqual(audit["status"], "failed")
        self.assertIn("safe", audit["failed_checks"])

    def test_localization_divergence_fails_even_when_route_summary_passes(self):
        route = {"route_id": "route", "waypoints": [{"id": "a"}]}
        summary = {
            "experiment_id": "P01-E15-M2-PATROL",
            "final_state": "FINISHED",
            "route_completion_rate": 1.0,
            "waypoint_records": [
                {"outcome": "succeeded", "arrival_error_m": 0.1, "arrival_heading_error_deg": 5.0}
            ],
        }
        probe = {
            "experiment_id": "P01-E15-M2-PATROL",
            "safe_stop_seen": False,
            "safety_reasons": [],
            "policy_sha256_values": ["abc"],
            "locomotion_seen": True,
            "move_base_active_seen": True,
            "navigation_nonzero_count": 20,
            "limited_nonzero_count": 20,
            "odometry_count": 100,
            "amcl_count": 10,
            "maximum_localization_position_error_m": 0.8,
            "maximum_truth_displacement_m": 0.4,
            "final_truth_distance_from_start_m": 0.2,
            "minimum_estimated_base_height_m": 0.3,
        }
        audit = audit_integrated_patrol(route, summary, probe, "abc")
        self.assertIn("localization_bound", audit["failed_checks"])

    def test_arrival_allows_one_status_cycle_of_pose_sampling_drift(self):
        route = {
            "route_id": "route",
            "control": {"position_tolerance_m": 0.25},
            "waypoints": [{"id": "a"}],
        }
        summary = {
            "experiment_id": "P01-E15-M2-PATROL",
            "final_state": "FINISHED",
            "route_completion_rate": 1.0,
            "waypoint_records": [
                {"outcome": "succeeded", "arrival_error_m": 0.269, "arrival_heading_error_deg": 5.0}
            ],
        }
        probe = {
            "experiment_id": "P01-E15-M2-PATROL",
            "safe_stop_seen": False,
            "safety_reasons": [],
            "policy_sha256_values": ["abc"],
            "locomotion_seen": True,
            "move_base_active_seen": True,
            "navigation_nonzero_count": 20,
            "limited_nonzero_count": 20,
            "odometry_count": 100,
            "amcl_count": 10,
            "maximum_localization_position_error_m": 0.2,
            "maximum_truth_displacement_m": 0.4,
            "final_truth_distance_from_start_m": 0.2,
            "minimum_estimated_base_height_m": 0.3,
        }
        self.assertTrue(
            audit_integrated_patrol(route, summary, probe, "abc")["checks"]["arrival_position_errors"]
        )
        summary["waypoint_records"][0]["arrival_error_m"] = 0.271
        self.assertFalse(
            audit_integrated_patrol(route, summary, probe, "abc")["checks"]["arrival_position_errors"]
        )

    def test_route_can_declare_transient_height_separately_from_safe_stop(self):
        route = {
            "route_id": "route",
            "control": {"minimum_transient_base_height_m": 0.22},
            "waypoints": [{"id": "a"}],
        }
        summary = {
            "experiment_id": "P01-E15-M2-PATROL",
            "final_state": "FINISHED",
            "route_completion_rate": 1.0,
            "waypoint_records": [
                {"outcome": "succeeded", "arrival_error_m": 0.1, "arrival_heading_error_deg": 5.0}
            ],
        }
        probe = {
            "experiment_id": "P01-E15-M2-PATROL",
            "safe_stop_seen": False,
            "safety_reasons": [],
            "policy_sha256_values": ["abc"],
            "locomotion_seen": True,
            "move_base_active_seen": True,
            "navigation_nonzero_count": 20,
            "limited_nonzero_count": 20,
            "odometry_count": 100,
            "amcl_count": 10,
            "maximum_localization_position_error_m": 0.2,
            "maximum_truth_displacement_m": 0.4,
            "final_truth_distance_from_start_m": 0.2,
            "minimum_estimated_base_height_m": 0.234,
        }
        audit = audit_integrated_patrol(route, summary, probe, "abc")
        self.assertTrue(audit["checks"]["height_margin"])
        self.assertTrue(audit["checks"]["safe"])


if __name__ == "__main__":
    unittest.main()
