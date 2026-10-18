from pathlib import Path
import math
import sys
import tempfile
import unittest

import yaml


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from qrs_patrol.patrol_state_machine import (
    audit_mission_summary,
    build_mission_summary,
    compute_guidance,
    load_route,
    new_progress,
    restore_progress,
    validate_route_document,
)


class PatrolStateMachineTest(unittest.TestCase):
    def setUp(self):
        self.route = load_route(ROOT / "configs/experiments/e12_warehouse_route.yaml")

    def test_route_has_four_required_unique_checkpoints(self):
        self.assertEqual(len(self.route["waypoints"]), 4)
        self.assertEqual(
            {item["id"] for item in self.route["waypoints"]},
            {"checkpoint_01", "checkpoint_02", "checkpoint_03", "checkpoint_04"},
        )
        self.assertTrue(all(item["required"] for item in self.route["waypoints"]))

    def test_dwa_uses_holonomic_tracking_without_aggressive_body_turning(self):
        path = (
            ROOT
            / "ros_ws/src/qrs_patrol_navigation/config/dwa_local_planner.yaml"
        )
        planner = yaml.safe_load(path.read_text())["DWAPlannerROS"]
        self.assertTrue(planner["holonomic_robot"])
        self.assertEqual(planner["forward_point_distance"], 0.0)
        self.assertLessEqual(planner["max_vel_theta"], 0.10)

    def test_required_checkpoint_cannot_silently_skip(self):
        document = {
            "route_id": "invalid",
            "frame_id": "map",
            "waypoints": [
                {
                    "id": "required",
                    "x": 0,
                    "y": 0,
                    "yaw": 0,
                    "required": True,
                    "on_failure": "skip",
                }
            ],
        }
        with self.assertRaisesRegex(ValueError, "required waypoint cannot use skip"):
            validate_route_document(document)

    def test_guidance_stops_only_inside_position_and_heading_tolerances(self):
        waypoint = self.route["waypoints"][0]
        control = self.route["control"]
        moving = compute_guidance({"x": 0, "y": 0, "yaw": 0}, waypoint, control)
        self.assertGreater(moving["linear_x"], 0)
        self.assertFalse(moving["arrived"])
        rotating = compute_guidance(
            {"x": waypoint["x"], "y": waypoint["y"], "yaw": math.pi / 2},
            waypoint,
            control,
        )
        self.assertEqual(rotating["linear_x"], 0)
        self.assertNotEqual(rotating["angular_z"], 0)
        arrived = compute_guidance(
            {"x": waypoint["x"], "y": waypoint["y"], "yaw": waypoint["yaw"]},
            waypoint,
            control,
        )
        self.assertTrue(arrived["arrived"])

    def test_checkpoint_resume_rejects_route_drift_and_keeps_progress(self):
        progress = new_progress(self.route)
        progress["state"] = "INSPECT"
        progress["current_index"] = 2
        restored = restore_progress(self.route, progress)
        self.assertEqual(restored["state"], "NAVIGATE")
        self.assertEqual(restored["resume_index"], 2)
        self.assertTrue(restored["resumed_from_checkpoint"])
        progress["route_sha256"] = "changed"
        with self.assertRaisesRegex(ValueError, "route hash"):
            restore_progress(self.route, progress)

    def test_summary_recomputes_completion_and_acceptance(self):
        progress = new_progress(self.route)
        progress.update(
            {
                "state": "FINISHED",
                "pause_count": 1,
                "resume_count": 1,
                "resumed_from_checkpoint": True,
                "resume_index": 1,
            }
        )
        for waypoint in self.route["waypoints"]:
            progress["records"].append(
                {
                    "waypoint_id": waypoint["id"],
                    "goal_pose": {"x": waypoint["x"], "y": waypoint["y"], "yaw": waypoint["yaw"]},
                    "actual_arrival_pose": {"x": waypoint["x"], "y": waypoint["y"], "yaw": waypoint["yaw"]},
                    "arrival_error_m": 0.0,
                    "arrival_heading_error_deg": 0.0,
                    "elapsed_seconds": 1.0,
                    "retry_count": 0,
                    "inspection_result": "passed",
                    "failure_reason": None,
                    "required": waypoint["required"],
                    "outcome": "succeeded",
                }
            )
        summary = build_mission_summary(self.route, progress)
        audit = audit_mission_summary(self.route, summary)
        self.assertEqual(summary["route_completion_rate"], 1.0)
        self.assertEqual(audit["evaluator_status"], "passed")
        self.assertTrue(all(audit["checks"].values()))


if __name__ == "__main__":
    unittest.main()
