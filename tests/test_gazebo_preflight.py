from pathlib import Path
import json
import math
import sys
import unittest


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from qrs_patrol.simulation.gazebo import quaternion_to_roll_pitch, summarize_samples


JOINTS = (
    "LF_HAA",
    "LF_HFE",
    "LF_KFE",
    "LH_HAA",
    "LH_HFE",
    "LH_KFE",
    "RF_HAA",
    "RF_HFE",
    "RF_KFE",
    "RH_HAA",
    "RH_HFE",
    "RH_KFE",
)


class GazeboPreflightTest(unittest.TestCase):
    def setUp(self):
        config_path = ROOT / "configs/experiments/e09_gazebo_preflight.json"
        self.config = json.loads(config_path.read_text(encoding="utf-8"))

    def test_stable_runtime_passes_frozen_thresholds(self):
        samples = [
            {
                "x": 0.001 * index,
                "y": 0.0,
                "z": 0.63 + 0.001 * (index % 2),
                "roll": 0.01,
                "pitch": -0.01,
                "linear_speed": 0.002,
                "angular_speed": 0.003,
            }
            for index in range(10)
        ]
        report = summarize_samples(samples, 1.0, 0.95, self.config["thresholds"])
        self.assertTrue(all(report["checks"].values()))
        self.assertAlmostEqual(report["metrics"]["real_time_factor"], 0.95)

    def test_sliding_robot_fails_without_hiding_other_metrics(self):
        samples = [
            {
                "x": float(index) * 0.01,
                "y": 0.0,
                "z": 0.51,
                "roll": 0.0,
                "pitch": 0.0,
                "linear_speed": 0.1,
                "angular_speed": 0.0,
            }
            for index in range(5)
        ]
        report = summarize_samples(samples, 1.0, 1.0, self.config["thresholds"])
        self.assertFalse(report["checks"]["xy_drift"])
        self.assertTrue(report["checks"]["real_time_factor"])

    def test_quaternion_conversion_reports_roll_and_pitch(self):
        half = math.sqrt(0.5)
        roll, pitch = quaternion_to_roll_pitch(half, 0.0, 0.0, half)
        self.assertAlmostEqual(roll, math.pi / 2.0)
        self.assertAlmostEqual(pitch, 0.0)

    def test_default_model_is_pinned_anymal_c_and_uses_policy_joint_names(self):
        wrapper = (
            ROOT
            / "ros_ws/src/qrs_patrol_description/urdf/qrs_anymal_c.urdf.xacro"
        ).read_text(encoding="utf-8")
        upstream = (
            ROOT
            / "ros_ws/src/qrs_patrol_description/models/anymal_c/urdf/anymal_c.urdf"
        ).read_text(encoding="utf-8")
        provenance = (
            ROOT
            / "ros_ws/src/qrs_patrol_description/models/anymal_c/UPSTREAM.md"
        ).read_text(encoding="utf-8")
        controllers = (
            ROOT / "ros_ws/src/qrs_patrol_control/config/experiments/e09_controllers.yaml"
        ).read_text(encoding="utf-8")
        launch = (
            ROOT / "ros_ws/src/qrs_patrol_bringup/launch/simulation.launch"
        ).read_text(encoding="utf-8")
        self.assertIn("qrs_anymal_c.urdf.xacro", launch)
        self.assertIn("models/anymal_c/urdf/anymal_c.urdf", wrapper)
        self.assertIn("package://qrs_patrol_description/models/anymal_c/meshes/", upstream)
        self.assertIn("8fa29acc6fd1910c3d9659eef6310bdd301cde0a", provenance)
        self.assertIn("ANYmal_c_license.txt", provenance)
        self.assertEqual(self.config["robot_description_variant"], "anymal_c")
        self.assertEqual(self.config["thresholds"]["minimum_base_height_m"], 0.55)
        self.assertEqual(self.config["thresholds"]["maximum_base_height_m"], 0.70)
        for joint in JOINTS:
            with self.subTest(joint=joint):
                self.assertIn(joint + "_position_controller", controllers)
                self.assertIn("-J " + joint, launch)
                self.assertIn('joint name="' + joint + '"', upstream)
                self.assertIn('link name="' + joint + '_DRIVE"', upstream)
                self.assertIn('joint_name="' + joint + '"', wrapper)

    def test_target_sensors_are_enabled_for_realtime_check(self):
        topics = set(self.config["required_topics"])
        self.assertIn("/qrs_anymal/imu/data", topics)
        self.assertIn("/qrs_anymal/scan", topics)
        self.assertIn("/qrs_anymal/front_camera/depth/image_raw", topics)
        self.assertEqual(self.config["thresholds"]["minimum_real_time_factor"], 0.8)


if __name__ == "__main__":
    unittest.main()
