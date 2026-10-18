import tempfile
import unittest
from pathlib import Path

from qrs_patrol.visualization.launcher import (
    expansion_context,
    policy_artifact_root,
    load_registry,
    parse_overrides,
    prepare_scenario,
)


PROJECT_ROOT = Path(__file__).resolve().parents[1]


class VisualDemoTest(unittest.TestCase):
    def test_policy_resolver_uses_the_production_release(self):
        policy_root = policy_artifact_root(PROJECT_ROOT)
        self.assertTrue((policy_root / "policy.pt").is_file())
        self.assertTrue((policy_root / "manifest.json").is_file())

    def test_ros_wrapper_pins_system_python_path_for_noetic_tools(self):
        wrapper = (PROJECT_ROOT / "scripts" / "visualize.sh").read_text(
            encoding="utf-8"
        )

        self.assertIn(
            'export PATH="/opt/ros/noetic/bin:/usr/bin:/bin:/usr/sbin:/sbin"',
            wrapper,
        )
        self.assertIn("source_ros_noetic()", wrapper)
        self.assertIn("exec /usr/bin/python3", wrapper)

    def test_versioned_registry_exposes_all_visual_stages(self):
        registry = load_registry(PROJECT_ROOT / "configs" / "visual_scenarios.yaml")

        self.assertEqual(
            set(registry["scenarios"]),
            {
                "model",
                "sensors",
                "mapping",
                "localization",
                "patrol",
                "integrated_patrol",
                "obstacle",
                "anomaly",
                "locomotion",
                "terrain_slope",
                "terrain_stairs",
                "terrain_low_friction",
            },
        )
        self.assertTrue(
            all(item["arguments"].get("gui") == "true" for item in registry["scenarios"].values())
        )

    def test_integrated_patrol_wires_move_base_to_ppo_launch(self):
        registry = load_registry(PROJECT_ROOT / "configs" / "visual_scenarios.yaml")
        with tempfile.TemporaryDirectory() as temporary:
            temporary_path = Path(temporary)
            context = expansion_context(PROJECT_ROOT, temporary_path, temporary_path / "session")
            scenario = prepare_scenario(registry, "integrated_patrol", context)

        self.assertEqual(
            scenario["command"][:3],
            ["roslaunch", "qrs_patrol_navigation", "integrated_patrol.launch"],
        )
        self.assertIn("gui:=true", scenario["command"])
        self.assertIn("rviz:=true", scenario["command"])
        self.assertTrue(
            any(
                item.endswith("scenes/industrial/warehouse_park/patrol_route.yaml")
                for item in scenario["required_paths"]
            )
        )

    def test_terrain_scenes_pin_world_and_spawn_pose(self):
        registry = load_registry(PROJECT_ROOT / "configs" / "visual_scenarios.yaml")
        with tempfile.TemporaryDirectory() as temporary:
            temporary_path = Path(temporary)
            context = expansion_context(PROJECT_ROOT, temporary_path, temporary_path / "session")
            slope = prepare_scenario(registry, "terrain_slope", context)
            stairs = prepare_scenario(registry, "terrain_stairs", context)

        self.assertIn("spawn_pitch:=-0.0872664626", slope["command"])
        self.assertIn("spawn_x:=-0.2", stairs["command"])
        self.assertTrue(any("slope.world" in item for item in slope["command"]))

    def test_obstacle_scenario_expands_paths_and_builds_roslaunch_command(self):
        registry = load_registry(PROJECT_ROOT / "configs" / "visual_scenarios.yaml")
        with tempfile.TemporaryDirectory() as temporary:
            temporary_path = Path(temporary)
            context = expansion_context(PROJECT_ROOT, temporary_path, temporary_path / "session")
            scenario = prepare_scenario(registry, "obstacle", context)

        self.assertEqual(scenario["command"][:3], ["roslaunch", "qrs_patrol_navigation", "obstacle_validation.launch"])
        self.assertIn("gui:=true", scenario["command"])
        self.assertIn("rviz:=true", scenario["command"])
        self.assertTrue(
            any(item.startswith("results_file=") or item.startswith("results_file:=") for item in scenario["command"])
        )

    def test_headless_and_declared_overrides_are_safe(self):
        registry = load_registry(PROJECT_ROOT / "configs" / "visual_scenarios.yaml")
        with tempfile.TemporaryDirectory() as temporary:
            temporary_path = Path(temporary)
            context = expansion_context(PROJECT_ROOT, temporary_path, temporary_path / "session")
            scenario = prepare_scenario(
                registry,
                "sensors",
                context,
                parse_overrides(["paused=true"]),
                headless=True,
            )

        self.assertIn("gui:=false", scenario["command"])
        self.assertIn("rviz:=false", scenario["command"])
        self.assertIn("paused:=true", scenario["command"])
        with self.assertRaisesRegex(ValueError, "no declared launch argument"):
            prepare_scenario(registry, "sensors", context, {"unknown": "value"})

    def test_custom_registry_adds_a_scenario_without_python_changes(self):
        with tempfile.TemporaryDirectory() as temporary:
            registry_path = Path(temporary) / "custom.yaml"
            registry_path.write_text(
                """schema_version: 1
scenarios:
  my_detector:
    package: my_robot_package
    launch: detector_demo.launch
    arguments:
      gui: true
    required_paths: []
""",
                encoding="utf-8",
            )
            registry = load_registry(registry_path)
            scenario = prepare_scenario(registry, "my_detector", {})

        self.assertEqual(
            scenario["command"],
            ["roslaunch", "my_robot_package", "detector_demo.launch", "gui:=true"],
        )


if __name__ == "__main__":
    unittest.main()
