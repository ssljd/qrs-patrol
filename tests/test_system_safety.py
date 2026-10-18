import copy
import json
from pathlib import Path
import tempfile
import unittest

from qrs_patrol.system_safety import (
    HealthSupervisor,
    REQUIRED_FAULTS,
    audit_fault_campaign,
    command_guard_delay_exceeded,
    load_system_config,
    system_config_fingerprint,
    update_pending_command,
)


ROOT = Path(__file__).resolve().parents[1]


class UnifiedSystemConfigTest(unittest.TestCase):
    def test_final_composition_references_all_required_components(self):
        config = load_system_config(ROOT / "configs/runtime/system.yaml", ROOT)
        self.assertEqual(config["stack"]["isaac_gym_preview"], 4)
        self.assertEqual(set(item["id"] for item in config["faults"]), set(REQUIRED_FAULTS))
        self.assertEqual(len(system_config_fingerprint(config)), 64)
        for path in config["_component_paths"].values():
            self.assertTrue(Path(path).is_file())
        self.assertEqual(
            config["health"]["signals"]["navigation_command"]["severity"],
            "degraded",
        )
        self.assertLess(
            config["health"]["rules"]["maximum_navigation_command_guard_delay_seconds"],
            config["health"]["signals"]["navigation_command"]["timeout_seconds"],
        )

    def test_raw_and_guarded_topics_cannot_alias(self):
        source = (ROOT / "configs/runtime/system.yaml").read_text(encoding="utf-8")
        source = source.replace("/p01/io/imu", "/qrs_anymal/imu/data")
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "system.yaml"
            path.write_text(source, encoding="utf-8")
            with self.assertRaisesRegex(ValueError, "must be distinct"):
                load_system_config(path, ROOT)


class HealthSupervisorTest(unittest.TestCase):
    def test_command_guard_delay_tracks_pending_raw_command_not_callback_order(self):
        self.assertFalse(command_guard_delay_exceeded(None, 20.0, 0.35))
        self.assertFalse(command_guard_delay_exceeded(10.0, 10.35, 0.35))
        self.assertTrue(command_guard_delay_exceeded(10.0, 10.351, 0.35))

    def test_zero_raw_command_cancels_an_outstanding_motion_command(self):
        pending = update_pending_command(None, 0.2, 10.0)
        self.assertEqual(pending, 10.0)
        self.assertEqual(update_pending_command(pending, 0.3, 10.1), 10.0)
        self.assertIsNone(update_pending_command(pending, 0.0, 10.2))

    def test_critical_fault_requires_explicit_bounded_recovery(self):
        supervisor = HealthSupervisor(stable_seconds=1.0, maximum_attempts=2)
        supervisor.update(1.0, [{"id": "imu_timeout", "severity": "safe_stop"}])
        self.assertEqual(supervisor.state, "SAFE_STOP")
        self.assertTrue(supervisor.safe_stop_requested)
        supervisor.update(2.0, [])
        self.assertEqual(supervisor.state, "SAFE_STOP")
        accepted, _ = supervisor.request_recovery(2.1)
        self.assertTrue(accepted)
        self.assertEqual(supervisor.state, "RECOVERY")
        supervisor.update(2.9, [])
        self.assertEqual(supervisor.state, "RECOVERY")
        supervisor.update(3.2, [])
        self.assertEqual(supervisor.state, "NORMAL")

    def test_fault_during_recovery_returns_to_safe_stop(self):
        supervisor = HealthSupervisor(stable_seconds=0.5, maximum_attempts=1)
        supervisor.update(0.0, [{"id": "policy_timeout", "severity": "safe_stop"}])
        supervisor.update(1.0, [])
        self.assertTrue(supervisor.request_recovery(1.0)[0])
        supervisor.update(1.1, [{"id": "camera_timeout", "severity": "degraded"}])
        self.assertEqual(supervisor.state, "SAFE_STOP")
        supervisor.update(2.0, [])
        self.assertFalse(supervisor.request_recovery(2.0)[0])
        self.assertEqual(supervisor.state, "ABORTED")

    def test_safe_stop_cannot_be_downgraded_by_a_warning(self):
        supervisor = HealthSupervisor(stable_seconds=0.5, maximum_attempts=1)
        supervisor.update(0.0, [{"id": "command_timeout", "severity": "safe_stop"}])
        supervisor.update(0.1, [{"id": "external_disturbance", "severity": "warning"}])
        self.assertEqual(supervisor.state, "SAFE_STOP")
        self.assertFalse(supervisor.request_recovery(0.2)[0])
        supervisor.update(1.0, [])
        self.assertEqual(supervisor.state, "SAFE_STOP")
        self.assertTrue(supervisor.request_recovery(1.1)[0])

    def test_noncritical_fault_recovers_automatically(self):
        supervisor = HealthSupervisor(stable_seconds=0.5, maximum_attempts=1)
        supervisor.update(0.0, [{"id": "scan_timeout", "severity": "degraded"}])
        self.assertEqual(supervisor.state, "DEGRADED")
        supervisor.update(1.0, [])
        self.assertEqual(supervisor.state, "RECOVERY")
        supervisor.update(1.6, [])
        self.assertEqual(supervisor.state, "NORMAL")


class FaultCampaignAuditTest(unittest.TestCase):
    def test_complete_campaign_passes_and_missing_detection_fails(self):
        config = load_system_config(ROOT / "configs/runtime/system.yaml", ROOT)
        results = []
        for protocol in config["faults"]:
            safe = protocol["expected_state"] == "SAFE_STOP"
            results.append(
                {
                    "fault_id": protocol["id"],
                    "detected": True,
                    "maximum_state": protocol["expected_state"],
                    "detection_latency_seconds": 0.2,
                    "safe_stop_seen": safe,
                    "safe_stop_response_seconds": 0.3 if safe else None,
                    "recovered": True,
                    "recovery_attempts": 1 if safe else 0,
                }
            )
        report = audit_fault_campaign(config, results, ["cpu", "memory", "gpu", "disk"])
        self.assertEqual(report["status"], "passed")
        broken = copy.deepcopy(results)
        broken[0]["detected"] = False
        report = audit_fault_campaign(config, broken, ["cpu", "memory", "gpu", "disk"])
        self.assertEqual(report["status"], "failed")
        self.assertIn("fault.sensor_interruption.detected", report["failed_checks"])


if __name__ == "__main__":
    unittest.main()
