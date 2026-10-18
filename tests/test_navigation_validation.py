from pathlib import Path
import json
import math
import sys
import tempfile
import unittest


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from qrs_patrol.navigation.validation.localization import (
    audit_saved_map,
    normalize_angle,
    quaternion_to_yaw,
    summarize_pose_errors,
    yaw_to_quaternion,
)


class NavigationValidationTest(unittest.TestCase):
    def setUp(self):
        self.config = json.loads(
            (ROOT / "configs/experiments/e11_navigation_m0.json").read_text(encoding="utf-8")
        )

    def test_angle_and_quaternion_round_trip(self):
        for yaw in (-math.pi, -1.0, 0.0, 1.0, math.pi):
            qx, qy, qz, qw = yaw_to_quaternion(yaw)
            recovered = quaternion_to_yaw(qx, qy, qz, qw)
            self.assertAlmostEqual(normalize_angle(recovered - yaw), 0.0)

    def test_pose_error_summary_uses_position_and_wrapped_heading(self):
        samples = [
            {
                "truth_x": 0.0,
                "truth_y": 0.0,
                "truth_yaw": math.radians(179.0),
                "estimated_x": 0.1,
                "estimated_y": 0.0,
                "estimated_yaw": math.radians(-179.0),
            },
            {
                "truth_x": 1.0,
                "truth_y": 1.0,
                "truth_yaw": 0.0,
                "estimated_x": 1.0,
                "estimated_y": 1.2,
                "estimated_yaw": math.radians(4.0),
            },
        ]
        summary = summarize_pose_errors(samples)
        self.assertAlmostEqual(summary["mean_position_error_m"], 0.15)
        self.assertAlmostEqual(summary["mean_heading_error_deg"], 3.0)

    def test_saved_map_audit_counts_known_structure(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            pixels = [0] * 20 + [254] * 60 + [205] * 20
            (root / "map.pgm").write_text(
                "P2\n10 10\n255\n" + " ".join(str(value) for value in pixels),
                encoding="ascii",
            )
            (root / "map.yaml").write_text(
                "image: map.pgm\nresolution: 0.05\norigin: [0, 0, 0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n",
                encoding="utf-8",
            )
            report = audit_saved_map(
                root / "map.yaml",
                {"minimum_known_map_cells": 80, "minimum_occupied_map_cells": 20},
            )
        self.assertEqual(report["evaluator_status"], "passed")
        self.assertEqual(report["occupied_cells"], 20)
        self.assertEqual(report["free_cells"], 60)
        self.assertEqual(report["unknown_cells"], 20)

    def test_protocol_includes_four_routes_and_m0_thresholds(self):
        self.assertEqual(
            set(self.config["routes"]),
            {"straight", "rectangle", "out_and_back", "closed_loop"},
        )
        thresholds = self.config["thresholds"]
        self.assertEqual(thresholds["maximum_mean_position_error_m"], 0.25)
        self.assertEqual(thresholds["maximum_mean_heading_error_deg"], 10.0)
        self.assertEqual(thresholds["minimum_relocalization_success_rate"], 0.8)

    def test_m0_adapter_declares_capability_boundary(self):
        adapter = (
            ROOT
            / "ros_ws/src/qrs_patrol_navigation/scripts/experiments/e11_m0_motion_adapter.py"
        ).read_text(encoding="utf-8")
        metadata = (
            ROOT
            / "scripts/experiments/p01_e11_validate_navigation.sh"
        ).read_text(encoding="utf-8")
        self.assertIn("bypasses legged locomotion", adapter)
        self.assertIn("M1 legged state estimation and PPO control are not claimed", metadata)
        self.assertIn("/qrs_anymal/ground_truth_odom", adapter)
        self.assertIn("odom.child_frame_id = \"base_footprint\"", adapter)


if __name__ == "__main__":
    unittest.main()
