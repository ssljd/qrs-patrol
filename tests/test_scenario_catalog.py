from pathlib import Path
import unittest
import xml.etree.ElementTree as ET

import yaml

from qrs_patrol.training.evaluation import EVALUATION_SCENARIOS
from qrs_patrol.training.robustness import ROBUST_STAGES


ROOT = Path(__file__).resolve().parents[1]


class ScenarioCatalogTest(unittest.TestCase):
    def test_catalog_names_every_configured_scene_condition_and_stage(self):
        catalog = (ROOT / "docs/SCENARIOS.md").read_text(encoding="utf-8")
        production = yaml.safe_load(
            (ROOT / "configs/runtime/scenes.yaml").read_text(encoding="utf-8")
        )
        visual = yaml.safe_load(
            (ROOT / "configs/visual_scenarios.yaml").read_text(encoding="utf-8")
        )
        obstacles = yaml.safe_load(
            (ROOT / "configs/experiments/obstacle_scenarios.yaml").read_text(
                encoding="utf-8"
            )
        )
        perception = yaml.safe_load(
            (ROOT / "configs/runtime/perception.yaml").read_text(encoding="utf-8")
        )
        system = yaml.safe_load(
            (ROOT / "configs/runtime/system.yaml").read_text(encoding="utf-8")
        )
        benchmark = yaml.safe_load(
            (ROOT / "configs/runtime/benchmark.yaml").read_text(encoding="utf-8")
        )
        identifiers = set(production["scenes"])
        identifiers.update(visual["scenarios"])
        identifiers.update(EVALUATION_SCENARIOS)
        identifiers.update(ROBUST_STAGES)
        identifiers.update(item["id"] for item in obstacles["scenarios"])
        identifiers.update(perception["classes"])
        identifiers.update(item["id"] for item in system["faults"])
        identifiers.update(benchmark["conditions"])
        identifiers.update(
            ("ppo_base", "suspended", "stand", "forward", "reverse", "lateral", "yaw")
        )

        for identifier in sorted(identifiers):
            with self.subTest(identifier=identifier):
                self.assertIn("`" + identifier + "`", catalog)

    def test_related_guides_link_to_the_authoritative_catalog(self):
        related = (
            "README.md",
            "configs/README.md",
            "docs/ACCEPTANCE.md",
            "docs/ARCHITECTURE.md",
            "docs/CONFIGURATION.md",
            "docs/DEVELOPMENT.md",
            "docs/EXPERIMENTS.md",
            "docs/USER_MANUAL.md",
            "interfaces/anomaly_detection.md",
            "interfaces/obstacle_avoidance.md",
            "interfaces/system_safety.md",
            "interfaces/visualization.md",
            "ros_ws/src/README.md",
            "scripts/README.md",
        )
        for relative in related:
            with self.subTest(path=relative):
                content = (ROOT / relative).read_text(encoding="utf-8")
                self.assertIn("SCENARIOS.md", content)

    def test_makefile_exposes_both_visualization_backends(self):
        makefile = (ROOT / "Makefile").read_text(encoding="utf-8")
        for target in (
            "visualize-list:",
            "visualize-dry-run:",
            "visualize:",
            "rl-visualize-list:",
            "rl-visualize-dry-run:",
            "rl-visualize:",
        ):
            with self.subTest(target=target):
                self.assertIn(target, makefile)

    def test_authoritative_catalog_has_every_complete_scene_command_and_explanation(self):
        catalog = (ROOT / "docs/SCENARIOS.md").read_text(encoding="utf-8")
        production = yaml.safe_load(
            (ROOT / "configs/runtime/scenes.yaml").read_text(encoding="utf-8")
        )
        visual = yaml.safe_load(
            (ROOT / "configs/visual_scenarios.yaml").read_text(encoding="utf-8")
        )
        commands = [
            *("make system SCENE=" + scene for scene in production["scenes"]),
            *("make visualize SCENARIO=" + scene for scene in visual["scenarios"]),
            *("make rl-visualize SCENARIO=" + scene for scene in EVALUATION_SCENARIOS),
        ]
        lines = catalog.splitlines()
        for command in commands:
            with self.subTest(command=command):
                matching = [line for line in lines if "`" + command + "`" in line]
                self.assertTrue(matching, "missing complete scene command: " + command)
                self.assertTrue(
                    any(line.count("|") >= 3 for line in matching),
                    "scene command has no table explanation: " + command,
                )

    def test_complete_scene_commands_are_not_duplicated_across_guides(self):
        production = yaml.safe_load(
            (ROOT / "configs/runtime/scenes.yaml").read_text(encoding="utf-8")
        )
        visual = yaml.safe_load(
            (ROOT / "configs/visual_scenarios.yaml").read_text(encoding="utf-8")
        )
        commands = [
            *("make system SCENE=" + scene for scene in production["scenes"]),
            *("make visualize SCENARIO=" + scene for scene in visual["scenarios"]),
            *("make rl-visualize SCENARIO=" + scene for scene in EVALUATION_SCENARIOS),
        ]
        related = (
            "README.md",
            "docs/ACCEPTANCE.md",
            "docs/ARCHITECTURE.md",
            "docs/CONFIGURATION.md",
            "docs/DEVELOPMENT.md",
            "docs/EXPERIMENTS.md",
            "docs/USER_MANUAL.md",
            "scripts/README.md",
            "ros_ws/src/README.md",
            "interfaces/visualization.md",
        )
        for relative in related:
            content = (ROOT / relative).read_text(encoding="utf-8")
            for command in commands:
                with self.subTest(path=relative, command=command):
                    self.assertNotIn(command, content)

    def test_industrial_scenes_are_self_contained_bundles(self):
        production = yaml.safe_load(
            (ROOT / "configs/runtime/scenes.yaml").read_text(encoding="utf-8")
        )
        expected_root = ROOT / "ros_ws/src/qrs_patrol_bringup/scenes/industrial"
        for scene, entry in production["scenes"].items():
            with self.subTest(scene=scene):
                world = ROOT / entry["world"]
                map_yaml = ROOT / entry["map"]
                route = ROOT / entry["route"]
                scene_root = expected_root / scene
                self.assertEqual(world, scene_root / "world.world")
                self.assertEqual(map_yaml, scene_root / "map.yaml")
                self.assertEqual(route, scene_root / "patrol_route.yaml")
                self.assertTrue((scene_root / "map.pgm").is_file())
                self.assertNotIn("runs", world.parts + map_yaml.parts + route.parts)

                parsed = ET.parse(str(world))
                self.assertEqual(parsed.getroot().find("world").attrib["name"], scene)

                map_config = yaml.safe_load(map_yaml.read_text(encoding="utf-8"))
                self.assertEqual(map_config["image"], "map.pgm")
                self.assertEqual(
                    (map_yaml.parent / map_config["image"]).resolve(),
                    (scene_root / "map.pgm").resolve(),
                )
                route_config = yaml.safe_load(route.read_text(encoding="utf-8"))
                self.assertEqual(route_config["route_id"], scene + "_patrol")

    def test_bringup_installs_scene_assets(self):
        cmake = (
            ROOT / "ros_ws/src/qrs_patrol_bringup/CMakeLists.txt"
        ).read_text(encoding="utf-8")
        self.assertIn("launch rviz scenes worlds", cmake)


if __name__ == "__main__":
    unittest.main()
