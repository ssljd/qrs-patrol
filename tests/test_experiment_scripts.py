from pathlib import Path
import subprocess
import sys
import unittest


ROOT = Path(__file__).resolve().parents[1]
SCRIPTS = ROOT / "scripts/experiments"


class ExperimentScriptTest(unittest.TestCase):
    def run_help(self, name: str) -> subprocess.CompletedProcess:
        path = SCRIPTS / name
        command = [sys.executable, str(path), "--help"] if path.suffix == ".py" else ["bash", str(path), "--help"]
        return subprocess.run(command, cwd=ROOT, text=True, capture_output=True, check=False)

    def test_public_scripts_have_offline_help(self):
        names = (
            "p01_e04_monitor_training_temperature.sh",
            "p01_e06_train_reward_ablations.sh",
            "p01_e06_evaluate_reward_ablations.sh",
            "p01_e06_audit_reward_ablations.py",
            "p01_e07_train_robustness_stages.sh",
            "p01_e07_evaluate_robustness_stages.sh",
            "p01_e08_export_and_verify_policy.sh",
            "p01_e09_validate_ros_gazebo.sh",
            "p01_e10_validate_tf_sensors.sh",
            "p01_e11_validate_navigation.sh",
            "p01_e12_validate_patrol_mission.sh",
            "p01_e13_validate_obstacle_avoidance.sh",
            "p01_e14_validate_anomaly_detection.sh",
            "p01_e15_select_and_export_policy.sh",
            "p01_e15_validate_policy_integration.sh",
            "p01_e15_validate_terrain.sh",
            "p01_e17_compute_load.py",
            "p01_e17_validate_four_scenes.sh",
        )
        for name in names:
            with self.subTest(name=name):
                result = self.run_help(name)
                self.assertEqual(result.returncode, 0, result.stderr)
                self.assertIn("usage", result.stdout.lower())

    def test_gpu_entrypoints_support_side_effect_free_dry_run(self):
        for name in (
            "p01_e06_train_reward_ablations.sh",
            "p01_e06_evaluate_reward_ablations.sh",
            "p01_e07_train_robustness_stages.sh",
            "p01_e07_evaluate_robustness_stages.sh",
            "p01_e08_export_and_verify_policy.sh",
            "p01_e09_validate_ros_gazebo.sh",
            "p01_e10_validate_tf_sensors.sh",
            "p01_e11_validate_navigation.sh",
            "p01_e12_validate_patrol_mission.sh",
            "p01_e13_validate_obstacle_avoidance.sh",
            "p01_e14_validate_anomaly_detection.sh",
            "p01_e15_select_and_export_policy.sh",
            "p01_e15_validate_policy_integration.sh",
            "p01_e15_validate_terrain.sh",
        ):
            with self.subTest(name=name):
                result = subprocess.run(
                    ["bash", str(SCRIPTS / name), "--dry-run"],
                    cwd=ROOT,
                    text=True,
                    capture_output=True,
                    check=False,
                )
                self.assertEqual(result.returncode, 0, result.stderr)
                self.assertIn("Dry run", result.stdout)

    def test_e16_fault_probe_timeout_is_independent_of_simulation_clock(self):
        probe = (
            ROOT
            / "ros_ws/src/qrs_patrol_system/scripts/experiments/fault_probe.py"
        ).read_text(encoding="utf-8")
        self.assertNotIn("rospy.Rate(", probe)
        self.assertIn("time.monotonic()", probe)
        self.assertIn("time.sleep(0.05)", probe)

    def test_e17_formal_campaign_has_strict_resume_support(self):
        result = self.run_help("p01_e17_validate_four_scenes.sh")
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn("--resume", result.stdout)
        script = (SCRIPTS / "p01_e17_validate_four_scenes.sh").read_text(
            encoding="utf-8"
        )
        self.assertIn("resume plan differs from frozen evidence", script)
        self.assertIn("episode_is_complete", script)
        self.assertIn("resume-quarantine", script)
        self.assertIn("catkin-resume-build-", script)


if __name__ == "__main__":
    unittest.main()
