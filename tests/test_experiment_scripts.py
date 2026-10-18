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
            "monitor_training_temperature.sh",
            "train_reward_ablations.sh",
            "evaluate_reward_ablations.sh",
            "audit_reward_ablations.py",
            "train_robustness_stages.sh",
            "evaluate_robustness_stages.sh",
            "export_and_verify_policy.sh",
            "validate_ros_gazebo.sh",
            "validate_tf_sensors.sh",
            "validate_navigation.sh",
            "validate_patrol_mission.sh",
            "validate_obstacle_avoidance.sh",
            "validate_anomaly_detection.sh",
            "select_and_export_policy.sh",
            "validate_policy_integration.sh",
            "validate_terrain.sh",
            "compute_benchmark_load.py",
            "validate_four_scenes.sh",
        )
        for name in names:
            with self.subTest(name=name):
                result = self.run_help(name)
                self.assertEqual(result.returncode, 0, result.stderr)
                self.assertIn("usage", result.stdout.lower())

    def test_gpu_entrypoints_support_side_effect_free_dry_run(self):
        for name in (
            "train_reward_ablations.sh",
            "evaluate_reward_ablations.sh",
            "train_robustness_stages.sh",
            "evaluate_robustness_stages.sh",
            "export_and_verify_policy.sh",
            "validate_ros_gazebo.sh",
            "validate_tf_sensors.sh",
            "validate_navigation.sh",
            "validate_patrol_mission.sh",
            "validate_obstacle_avoidance.sh",
            "validate_anomaly_detection.sh",
            "select_and_export_policy.sh",
            "validate_policy_integration.sh",
            "validate_terrain.sh",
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

    def test_fault_probe_timeout_is_independent_of_simulation_clock(self):
        probe = (
            ROOT
            / "ros_ws/src/qrs_patrol_system/scripts/experiments/fault_probe.py"
        ).read_text(encoding="utf-8")
        self.assertNotIn("rospy.Rate(", probe)
        self.assertIn("time.monotonic()", probe)
        self.assertIn("time.sleep(0.05)", probe)

    def test_formal_benchmark_campaign_has_strict_resume_support(self):
        result = self.run_help("validate_four_scenes.sh")
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn("--resume", result.stdout)
        script = (SCRIPTS / "validate_four_scenes.sh").read_text(
            encoding="utf-8"
        )
        self.assertIn("resume plan differs from frozen evidence", script)
        self.assertIn("episode_is_complete", script)
        self.assertIn("resume-quarantine", script)
        self.assertIn("catkin-resume-build-", script)


if __name__ == "__main__":
    unittest.main()
