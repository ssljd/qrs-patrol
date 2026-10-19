from pathlib import Path
import re
import unittest

from qrs_patrol.system.safety import load_system_config


ROOT = Path(__file__).resolve().parents[1]
STAGE_NAME = re.compile(
    r"(?:^|[_-])e(?:0?[1-9]|1[0-7])(?:[_-]|\.|$)", re.IGNORECASE
)
STAGE_REFERENCE = re.compile(r"\bE(?:0[1-9]|1[0-7])\b")


class ProductionLayoutTest(unittest.TestCase):
    def test_python_source_is_grouped_by_domain(self):
        package_root = ROOT / "src/qrs_patrol"
        self.assertEqual(
            {path.name for path in package_root.glob("*.py")},
            {"__init__.py", "__main__.py", "cli.py"},
        )
        expected_domains = {
            "benchmarking",
            "environment",
            "locomotion",
            "navigation",
            "perception",
            "simulation",
            "system",
            "training",
            "visualization",
        }
        actual_domains = {
            path.name
            for path in package_root.iterdir()
            if path.is_dir() and (path / "__init__.py").is_file()
        }
        self.assertEqual(actual_domains, expected_domains)
        for domain in expected_domains:
            with self.subTest(domain=domain):
                self.assertTrue((package_root / domain / "__init__.py").is_file())

    def test_current_release_docs_do_not_reference_superseded_e16_batch(self):
        current_docs = (
            ROOT / "README.md",
            ROOT / "release/README.md",
            ROOT / "interfaces/system_safety.md",
            ROOT / "scripts/README.md",
            ROOT / "ros_ws/src/README.md",
        )
        documents = "\n".join(path.read_text(encoding="utf-8") for path in current_docs)

        self.assertNotIn("20261016-r3", documents)
        self.assertNotIn("20261016-r1", documents)
        self.assertIn("20261018-r1", documents)

    def test_stage_named_files_are_limited_to_immutable_evidence(self):
        allowed_roots = {"runs"}
        leaks = []
        for path in ROOT.rglob("*"):
            if not path.is_file() or "__pycache__" in path.parts or ".git" in path.parts:
                continue
            relative = path.relative_to(ROOT)
            if not STAGE_NAME.search(path.name):
                continue
            if relative.parts[0] in allowed_roots:
                continue
            leaks.append(str(relative))
        self.assertEqual(leaks, [])

    def test_composition_root_uses_only_neutral_component_paths(self):
        config = load_system_config(ROOT / "configs/runtime/system.yaml", ROOT)
        for name, path in config["components"].items():
            with self.subTest(component=name):
                self.assertFalse(STAGE_NAME.search(path), path)

    def test_production_entrypoints_have_neutral_names(self):
        expected = (
            "configs/runtime/system.yaml",
            "scripts/run_system.sh",
            "scripts/inject_fault.sh",
            "ros_ws/src/qrs_patrol_system/launch/system.launch",
            "ros_ws/src/qrs_patrol_navigation/launch/integrated_patrol.launch",
            "ros_ws/src/qrs_patrol_control/launch/locomotion.launch",
            "ros_ws/src/qrs_patrol_bringup/launch/simulation.launch",
        )
        for relative in expected:
            with self.subTest(path=relative):
                self.assertTrue((ROOT / relative).is_file())
                self.assertFalse(STAGE_NAME.search(Path(relative).name))

    def test_make_targets_use_function_names(self):
        target = re.compile(r"^([A-Za-z0-9_.-]+):(?:\s|$)")
        stage_targets = []
        for line in (ROOT / "Makefile").read_text(encoding="utf-8").splitlines():
            match = target.match(line)
            if match and STAGE_NAME.search(match.group(1)):
                stage_targets.append(match.group(1))
        self.assertEqual(stage_targets, [])

    def test_maintained_markdown_has_no_stage_numbering(self):
        leaks = []
        for path in ROOT.rglob("*.md"):
            relative = path.relative_to(ROOT)
            if relative.parts[0] == "runs":
                continue
            if STAGE_REFERENCE.search(path.read_text(encoding="utf-8")):
                leaks.append(str(relative))
        self.assertEqual(leaks, [])


if __name__ == "__main__":
    unittest.main()
