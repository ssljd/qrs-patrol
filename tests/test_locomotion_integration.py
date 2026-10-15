import math
from pathlib import Path
import unittest

from qrs_patrol.locomotion_integration import (
    CommandLimits,
    JOINT_NAMES,
    LegVelocityEstimator,
    VelocityLimiter,
    adapt_in_place_turn,
    clamp_joint_targets,
    command_is_in_place_turn,
    load_policy_contract,
    ordered_joint_state,
    projected_gravity,
    quaternion_rotate,
    raw_observation,
)
from qrs_patrol.locomotion_validation import (
    REQUIRED_SCENARIOS,
    audit_locomotion_results,
)


ROOT = Path(__file__).resolve().parents[1]


class LocomotionIntegrationTest(unittest.TestCase):
    def test_frozen_e08_artifact_is_the_e15_contract(self):
        artifact = ROOT / "runs" / "P01" / "e08_policy" / "20261013" / "artifact"
        manifest = load_policy_contract(artifact / "manifest.json", artifact / "policy.pt")
        self.assertEqual(tuple(manifest["interface"]["joint_order"]), JOINT_NAMES)

    def test_observation_reorders_joints_and_has_exact_48_values(self):
        names = list(reversed(JOINT_NAMES))
        positions, velocities = ordered_joint_state(names, range(12), range(12, 24))
        self.assertEqual(positions[0], 11.0)
        self.assertEqual(velocities[-1], 12.0)
        observation = raw_observation(
            (0, 0, 0), (0, 0, 0), (0, 0, -1), (0.1, 0, 0),
            positions, velocities, (0,) * 12,
        )
        self.assertEqual(len(observation), 48)
        with self.assertRaisesRegex(ValueError, "NaN"):
            raw_observation((math.nan, 0, 0), (0, 0, 0), (0, 0, -1), (0, 0, 0), positions, velocities, (0,) * 12)

    def test_projected_gravity_uses_body_orientation(self):
        self.assertEqual(projected_gravity((0, 0, 0, 1)), (0.0, 0.0, -1.0))
        half = math.sqrt(0.5)
        gravity = projected_gravity((half, 0, 0, half))
        self.assertAlmostEqual(gravity[1], -1.0, places=7)
        self.assertAlmostEqual(gravity[2], 0.0, places=7)

    def test_imu_vector_can_be_rotated_from_sensor_to_base(self):
        half = math.sqrt(0.5)
        vector = quaternion_rotate((0, 0, half, half), (1, 0, 0))
        self.assertAlmostEqual(vector[0], 0.0, places=7)
        self.assertAlmostEqual(vector[1], 1.0, places=7)
        self.assertAlmostEqual(vector[2], 0.0, places=7)

    def test_limiter_clamps_acceleration_and_times_out(self):
        limiter = VelocityLimiter(CommandLimits((0.25, 0.15, 0.5), (0.5, 0.5, 1.0), 0.3))
        value, reason = limiter.step((1.0, -1.0, 2.0), 0.0, 0.1)
        self.assertEqual(reason, "active")
        self.assertEqual(value, (0.05, -0.05, 0.1))
        value, reason = limiter.step((0.2, 0.0, 0.0), 1.0, 0.1)
        self.assertEqual(reason, "command_timeout")
        self.assertEqual(value, (0.0, 0.0, 0.0))

    def test_leg_odometry_uses_only_contacted_feet(self):
        estimator = LegVelocityEstimator(1.0, 2)
        start = {"LF": (0.3, 0.2, -0.5), "RF": (0.3, -0.2, -0.5)}
        estimator.update(1.0, start, {"LF": True, "RF": True}, (0, 0, 0))
        moved = {"LF": (0.29, 0.2, -0.5), "RF": (0.29, -0.2, -0.5)}
        velocity, count = estimator.update(1.1, moved, {"LF": True, "RF": True}, (0, 0, 0))
        self.assertEqual(count, 2)
        self.assertAlmostEqual(velocity[0], 0.1, places=7)

    def test_joint_target_safety_bounds_are_explicit(self):
        targets, count = clamp_joint_targets([2.0] * 12, [-1.0] * 12, [1.0] * 12)
        self.assertEqual(targets, (1.0,) * 12)
        self.assertEqual(count, 12)

    def test_in_place_turn_is_adapted_to_small_forward_arc(self):
        self.assertTrue(command_is_in_place_turn((0.0, 0.0, 0.3), 0.03))
        self.assertFalse(command_is_in_place_turn((0.2, 0.0, 0.3), 0.03))
        adapted, active = adapt_in_place_turn((0.0, 0.0, 0.3), 0.03, 0.04)
        self.assertTrue(active)
        self.assertEqual(adapted, (0.04, 0.0, 0.3))
        unchanged, active = adapt_in_place_turn((0.2, 0.0, 0.3), 0.03, 0.04)
        self.assertFalse(active)
        self.assertEqual(unchanged, (0.2, 0.0, 0.3))
        with self.assertRaisesRegex(ValueError, "must be finite and positive"):
            adapt_in_place_turn((0.0, 0.0, 0.3), 0.03, 0.0)

    def test_e15_audit_recomputes_all_acceptance_checks(self):
        import yaml

        config = yaml.safe_load((ROOT / "configs" / "e15_locomotion.yaml").read_text())
        results = {}
        for scenario in REQUIRED_SCENARIOS:
            results[scenario] = {
                "experiment_id": "P01-E15-M0",
                "scenario": scenario,
                "sample_count": 20,
                "safe_stop_seen": False,
                "safety_reason": "",
                "minimum_policy_frequency_hz": 49.8,
                "steady_state_policy_frequency_hz": 49.8,
                "maximum_policy_p95_latency_ms": 1.0,
                "minimum_contact_feet": 4,
                "maximum_tilt_rad": 0.1,
            }
        results["suspended"].update(
            mean_joint_target_error_rad=0.02,
            joint_targets_within_limits=True,
        )
        results["stand"]["maximum_xy_drift_m"] = 0.01
        results["forward"]["local_displacement_x_m"] = 0.10
        results["reverse"]["local_displacement_x_m"] = -0.10
        results["lateral"]["local_displacement_y_m"] = 0.05
        results["yaw"]["yaw_change_rad"] = 0.12
        audit = audit_locomotion_results(config, results)
        self.assertEqual(audit["status"], "passed")
        results["forward"]["local_displacement_x_m"] = 0.01
        failed = audit_locomotion_results(config, results)
        self.assertEqual(failed["status"], "failed")
        self.assertIn("forward.displacement", failed["failed_checks"])

    def test_e15_audit_rejects_missing_scenario(self):
        import yaml

        config = yaml.safe_load((ROOT / "configs" / "e15_locomotion.yaml").read_text())
        with self.assertRaisesRegex(ValueError, "missing E15 probe results"):
            audit_locomotion_results(config, {})


if __name__ == "__main__":
    unittest.main()
