from pathlib import Path
import json
import math
import sys
import unittest


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from qrs_patrol.simulation.sensors import (
    analyze_tf_graph,
    rotate_vector,
    summarize_timestamps,
)


class SensorValidationTest(unittest.TestCase):
    def setUp(self):
        self.config = json.loads(
            (ROOT / "configs/experiments/e10_sensor_validation.json").read_text(encoding="utf-8")
        )

    def test_timestamp_summary_reports_rate_regression_and_delay_growth(self):
        summary = summarize_timestamps(
            [0.0, 0.1, 0.2, 0.19, 0.4],
            [0.01, 0.01, 0.02, 0.02, 0.03],
        )
        self.assertAlmostEqual(summary["frequency_hz"], 10.0)
        self.assertEqual(summary["timestamp_regressions"], 1)
        self.assertAlmostEqual(summary["delay_growth_seconds"], 0.02)

    def test_tf_graph_requires_one_parent_and_detects_cycles(self):
        tree = analyze_tf_graph(
            [("base_footprint", "base_link"), ("base_link", "imu_link")]
        )
        self.assertEqual(tree["roots"], ["base_footprint"])
        self.assertFalse(tree["duplicate_parents"])
        self.assertFalse(tree["cycle_frames"])

        invalid = analyze_tf_graph(
            [("a", "b"), ("b", "a"), ("other", "b")]
        )
        self.assertTrue(invalid["cycle_frames"])
        self.assertEqual(invalid["duplicate_parents"]["b"], ["a", "other"])

    def test_optical_z_axis_maps_to_robot_x_axis(self):
        half = math.sqrt(0.5)
        # URDF rpy=(-pi/2, 0, -pi/2), represented in xyzw order.
        quaternion = (-0.5, 0.5, -0.5, 0.5)
        forward = rotate_vector(quaternion, (0.0, 0.0, 1.0))
        self.assertAlmostEqual(forward[0], 1.0)
        self.assertAlmostEqual(forward[1], 0.0)
        self.assertAlmostEqual(forward[2], 0.0)
        self.assertAlmostEqual(sum(value * value for value in quaternion), 1.0)
        self.assertAlmostEqual(half * half, 0.5)

    def test_config_covers_all_e10_sensor_classes(self):
        kinds = {specification["kind"] for specification in self.config["topics"].values()}
        self.assertTrue(
            {"clock", "joint_state", "imu", "scan", "rgb", "depth", "point_cloud", "path"}.issubset(kinds)
        )
        self.assertEqual(self.config["expected_tf_root"], "base_footprint")
        path = self.config["topics"]["/qrs_anymal/e10_reference_path"]
        self.assertGreater(path["maximum_delay_p95_seconds"], 1.0)

    def test_rviz_and_world_expose_direction_checks(self):
        rviz = (ROOT / "ros_ws/src/qrs_patrol_bringup/rviz/experiments/e10_sensors.rviz").read_text(encoding="utf-8")
        world = (ROOT / "ros_ws/src/qrs_patrol_bringup/worlds/experiments/e10_sensor_landmarks.world").read_text(encoding="utf-8")
        for display in ("rviz/RobotModel", "rviz/TF", "rviz/LaserScan", "rviz/PointCloud2", "rviz/Image", "rviz/Path"):
            with self.subTest(display=display):
                self.assertIn(display, rviz)
        self.assertIn("forward_red_landmark", world)
        self.assertIn("<pose>2.0 0 0.7", world)


if __name__ == "__main__":
    unittest.main()
