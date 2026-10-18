import unittest

from qrs_patrol.benchmarking.episode import (
    assemble_episode_result,
    is_fall_sample,
    observe_until,
    quaternion_tilt,
    resource_maxima,
)


class BenchmarkEpisodeTest(unittest.TestCase):
    def test_bounded_observation_returns_false_instead_of_raising(self):
        clock = {"now": 0.0}

        def monotonic():
            return clock["now"]

        def sleep(seconds):
            clock["now"] += seconds

        observed = observe_until(
            lambda: False,
            0.2,
            monotonic=monotonic,
            sleep=sleep,
            interval_seconds=0.05,
        )

        self.assertFalse(observed)
        self.assertAlmostEqual(clock["now"], 0.2)

    def test_bounded_observation_returns_true_when_outcome_arrives(self):
        clock = {"now": 0.0}

        def monotonic():
            return clock["now"]

        def sleep(seconds):
            clock["now"] += seconds

        self.assertTrue(
            observe_until(
                lambda: clock["now"] >= 0.1,
                0.2,
                monotonic=monotonic,
                sleep=sleep,
                interval_seconds=0.05,
            )
        )

    def test_quaternion_tilt_distinguishes_upright_from_fallen(self):
        self.assertAlmostEqual(quaternion_tilt(0.0, 0.0, 0.0, 1.0), 0.0)
        self.assertGreater(quaternion_tilt(0.8, 0.0, 0.0, 0.6), 1.0)

    def test_fall_sample_requires_low_height_and_excessive_tilt(self):
        self.assertFalse(is_fall_sample(0.264, 0.23))
        self.assertFalse(is_fall_sample(0.40, 1.0))
        self.assertTrue(is_fall_sample(0.10, 1.0))

    def test_resource_maxima_handles_nested_health_samples(self):
        result = resource_maxima(
            [
                {
                    "cpu": {"available": True, "percent": 45.0},
                    "memory": {"available": True, "percent": 31.0},
                    "gpu": {
                        "available": True,
                        "devices": [{"utilization_percent": 62.0}],
                    },
                },
                {"cpu": {"available": True, "percent": 70.0}},
            ]
        )
        self.assertEqual(result["cpu_percent"], 70.0)
        self.assertEqual(result["gpu_percent"], 62.0)

    def test_episode_assembly_uses_raw_summary_and_observations(self):
        identity = {
            "scene": "warehouse_park",
            "condition": "C0",
            "profile": "nominal_a",
            "seed": 0,
            "episode": 1,
        }
        summary = {
            "required_waypoints_completed": True,
            "route_completion_rate": 1.0,
            "waypoint_records": [{"arrival_error_m": 0.1}],
        }
        observation = {
            "applied_perturbations": ["nominal"],
            "perturbation_evidence": {"nominal": {"observed": True}},
            "fell": False,
            "policy_safe_stop_seen": False,
            "collision": False,
            "minimum_clearance_m": 0.2,
            "replanning_latencies_seconds": [0.1],
            "anomaly_counts": {
                label: {"tp": 1, "fp": 0, "fn": 0}
                for label in (
                    "foreign_object",
                    "status_change",
                    "gauge_out_of_range",
                    "smoke_fire_proxy",
                )
            },
            "inference_frequencies_hz": [1.0, 50.0, 51.0],
            "real_time_factor": 0.9,
            "resource_samples": [],
            "fault_expected": False,
            "fault_detected": False,
            "fault_response_seconds": None,
            "fault_recovered": False,
        }
        result = assemble_episode_result(identity, summary, observation)
        self.assertTrue(result["locomotion_success"])
        self.assertEqual(result["inference_frequency_hz"], 50.0)
        self.assertEqual(result["checkpoint_errors_m"], [0.1])

    def test_assembly_rejects_unmeasured_required_metrics(self):
        with self.assertRaisesRegex(ValueError, "checkpoint error"):
            assemble_episode_result(
                {
                    "scene": "warehouse_park",
                    "condition": "C0",
                    "profile": "nominal_a",
                    "seed": 0,
                    "episode": 1,
                },
                {"waypoint_records": []},
                {},
            )

    def test_timed_out_episode_uses_measured_unfinished_checkpoint_error(self):
        identity = {
            "scene": "warehouse_park", "condition": "C0",
            "profile": "nominal_a", "seed": 0, "episode": 1,
        }
        summary = {
            "required_waypoints_completed": False,
            "route_completion_rate": 0.0,
            "waypoint_records": [],
        }
        observation = {
            "applied_perturbations": ["nominal"],
            "perturbation_evidence": {"nominal": {"observed": True}},
            "fell": False, "policy_safe_stop_seen": False, "collision": False,
            "minimum_clearance_m": 1.0, "replanning_latencies_seconds": [0.0],
            "anomaly_counts": {label: {"tp": 1, "fp": 0, "fn": 0} for label in (
                "foreign_object", "status_change", "gauge_out_of_range", "smoke_fire_proxy"
            )},
            "inference_frequencies_hz": [50.0], "real_time_factor": 1.0,
            "resource_samples": [], "fault_expected": False, "fault_detected": False,
            "fault_response_seconds": None, "fault_recovered": False,
            "unfinished_checkpoint_error_m": 0.73,
        }
        result = assemble_episode_result(identity, summary, observation)
        self.assertFalse(result["route_completed"])
        self.assertEqual(result["checkpoint_errors_m"], [0.73])

    def test_expected_recovered_safe_stop_preserves_locomotion_success(self):
        identity = {
            "scene": "warehouse_park", "condition": "C3",
            "profile": "sensor_interruption", "seed": 2, "episode": 9,
        }
        summary = {
            "required_waypoints_completed": True,
            "route_completion_rate": 1.0,
            "waypoint_records": [{"arrival_error_m": 0.1}],
        }
        observation = {
            "applied_perturbations": ["interruption"],
            "perturbation_evidence": {"interruption": {"observed": True}},
            "fell": False, "policy_safe_stop_seen": True, "collision": False,
            "minimum_clearance_m": 0.2, "replanning_latencies_seconds": [0.0],
            "anomaly_counts": {label: {"tp": 1, "fp": 0, "fn": 0} for label in (
                "foreign_object", "status_change", "gauge_out_of_range", "smoke_fire_proxy"
            )},
            "inference_frequencies_hz": [50.0], "real_time_factor": 1.0,
            "resource_samples": [], "fault_expected": True, "fault_detected": True,
            "fault_response_seconds": 0.1, "fault_recovered": True,
        }
        self.assertTrue(assemble_episode_result(identity, summary, observation)["locomotion_success"])


if __name__ == "__main__":
    unittest.main()
