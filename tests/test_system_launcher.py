from pathlib import Path
import unittest

from qrs_patrol.system_launcher import build_system_launch
from qrs_patrol.system_safety import load_system_config


ROOT = Path(__file__).resolve().parents[1]


class SystemLauncherTest(unittest.TestCase):
    def test_unified_launcher_uses_only_composition_selected_inputs(self):
        config = load_system_config(ROOT / "configs/runtime/system.yaml", ROOT)
        prepared = build_system_launch(
            config,
            ROOT.parents[1] / "tmp/system/test-preview",
            headless=True,
            allow_fault_injection=True,
        )
        command = prepared["command"]
        self.assertEqual(command[:3], ["roslaunch", "qrs_patrol_system", "system.launch"])
        self.assertIn("gui:=false", command)
        self.assertIn("rviz:=false", command)
        self.assertIn("allow_fault_injection:=true", command)
        self.assertTrue(any(item.endswith("configs/runtime/locomotion.yaml") for item in command))
        self.assertTrue(any(item.endswith("configs/runtime/patrol_route.yaml") for item in command))
        self.assertTrue(any(item.endswith("configs/runtime/perception.yaml") for item in command))


if __name__ == "__main__":
    unittest.main()
