from pathlib import Path
import unittest

from qrs_patrol.system.launcher import build_system_launch
from qrs_patrol.system.safety import load_system_config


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
        self.assertIn("benchmark_enabled:=false", command)
        self.assertTrue(any(item.endswith("configs/runtime/benchmark.yaml") for item in command))
        self.assertEqual(prepared["scene"], "warehouse_park")
        self.assertTrue(
            any(item.endswith("scenes/industrial/warehouse_park/world.world") for item in command)
        )
        self.assertTrue(any(item.endswith("configs/runtime/locomotion.yaml") for item in command))
        self.assertTrue(
            any(item.endswith("scenes/industrial/warehouse_park/patrol_route.yaml") for item in command)
        )
        self.assertTrue(any(item.endswith("configs/runtime/perception.yaml") for item in command))

    def test_scene_selection_changes_only_scene_owned_inputs(self):
        config = load_system_config(ROOT / "configs/runtime/system.yaml", ROOT)
        prepared = build_system_launch(
            config,
            ROOT.parents[1] / "tmp/system/substation-preview",
            headless=True,
            scene_id="substation_room",
        )
        self.assertEqual(prepared["scene"], "substation_room")
        bundle = "scenes/industrial/substation_room/"
        self.assertTrue(prepared["required"]["world"].endswith(bundle + "world.world"))
        self.assertTrue(prepared["required"]["map"].endswith(bundle + "map.yaml"))
        self.assertTrue(prepared["required"]["route"].endswith(bundle + "patrol_route.yaml"))


if __name__ == "__main__":
    unittest.main()
