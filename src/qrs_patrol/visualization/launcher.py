"""Extensible Gazebo/RViz scenario launcher for the QRS patrol project."""

from __future__ import annotations

import argparse
import os
from pathlib import Path
import re
import shlex
import shutil
import signal
import subprocess
import sys
import tempfile
from typing import Any, Dict, Mapping, Optional, Sequence


SCENARIO_ID = re.compile(r"^[a-z][a-z0-9_-]*$")
TOKEN = re.compile(r"\$\{([A-Z0-9_]+)\}")


def repository_root() -> Path:
    return Path(__file__).resolve().parents[3]


def default_registry() -> Path:
    return repository_root() / "configs" / "visual_scenarios.yaml"


def default_workspace_tmp(project_root: Path) -> Path:
    return project_root.parents[1] / "tmp"


def load_registry(path: Path) -> Dict[str, Any]:
    import yaml

    document = yaml.safe_load(path.read_text(encoding="utf-8"))
    if not isinstance(document, Mapping):
        raise ValueError("visual scenario registry root must be a mapping")
    if int(document.get("schema_version", 0)) != 1:
        raise ValueError("visual scenario registry schema_version must be 1")
    raw_scenarios = document.get("scenarios")
    if not isinstance(raw_scenarios, Mapping) or not raw_scenarios:
        raise ValueError("visual scenario registry requires scenarios")

    scenarios: Dict[str, Dict[str, Any]] = {}
    for raw_id, raw_scenario in raw_scenarios.items():
        scenario_id = str(raw_id)
        if not SCENARIO_ID.fullmatch(scenario_id):
            raise ValueError("invalid visual scenario id: " + scenario_id)
        if not isinstance(raw_scenario, Mapping):
            raise ValueError("visual scenario must be a mapping: " + scenario_id)
        package = str(raw_scenario.get("package", "")).strip()
        launch = str(raw_scenario.get("launch", "")).strip()
        if not package or not launch.endswith(".launch"):
            raise ValueError(
                "visual scenario requires package and a .launch file: " + scenario_id
            )
        raw_arguments = raw_scenario.get("arguments", {})
        if not isinstance(raw_arguments, Mapping):
            raise ValueError("scenario arguments must be a mapping: " + scenario_id)
        arguments = {}
        for name, value in raw_arguments.items():
            if not re.fullmatch(r"[A-Za-z][A-Za-z0-9_]*", str(name)):
                raise ValueError("invalid launch argument in " + scenario_id + ": " + str(name))
            if isinstance(value, (dict, list, tuple, set)) or value is None:
                raise ValueError("launch argument values must be scalar: " + str(name))
            arguments[str(name)] = str(value).lower() if isinstance(value, bool) else str(value)
        raw_required = raw_scenario.get("required_paths", [])
        if not isinstance(raw_required, list) or not all(
            isinstance(item, str) for item in raw_required
        ):
            raise ValueError("required_paths must be a string list: " + scenario_id)
        scenarios[scenario_id] = {
            "title": str(raw_scenario.get("title", scenario_id)),
            "description": str(raw_scenario.get("description", "")),
            "package": package,
            "launch": launch,
            "arguments": arguments,
            "required_paths": list(raw_required),
        }
    return {"schema_version": 1, "scenarios": scenarios, "source": str(path)}


def production_map(project_root: Path) -> Path:
    path = (
        project_root
        / "ros_ws/src/qrs_patrol_bringup/scenes/industrial/warehouse_park/map.yaml"
    )
    if not path.is_file():
        raise FileNotFoundError("production map configuration is missing: " + str(path))
    return path


def policy_artifact_root(project_root: Path) -> Path:
    import yaml

    release_path = project_root / "release/production.yaml"
    release = yaml.safe_load(release_path.read_text(encoding="utf-8"))
    if not isinstance(release, Mapping) or release.get("release_id") != "p01-production":
        raise ValueError("invalid production release manifest: " + str(release_path))
    artifacts = release.get("artifacts")
    if not isinstance(artifacts, Mapping):
        raise ValueError("production release artifacts must be a mapping")
    policy = (project_root / str(artifacts.get("policy", ""))).resolve()
    manifest = (project_root / str(artifacts.get("policy_manifest", ""))).resolve()
    if not policy.is_file() or not manifest.is_file() or policy.parent != manifest.parent:
        raise FileNotFoundError("production policy artifact is incomplete")
    return policy.parent


def expansion_context(
    project_root: Path, workspace_tmp: Path, session_dir: Path
) -> Dict[str, str]:
    context = {
        "PROJECT_ROOT": str(project_root),
        "WORKSPACE_ROOT": str(project_root.parents[1]),
        "WORKSPACE_TMP": str(workspace_tmp),
        "SESSION_DIR": str(session_dir),
    }
    try:
        context["PRODUCTION_MAP"] = str(production_map(project_root))
    except FileNotFoundError:
        pass
    try:
        context["POLICY_ARTIFACT_ROOT"] = str(policy_artifact_root(project_root))
    except FileNotFoundError:
        pass
    return context


def expand(value: str, context: Mapping[str, str]) -> str:
    missing = []

    def replace(match: re.Match) -> str:
        name = match.group(1)
        if name not in context:
            missing.append(name)
            return match.group(0)
        return context[name]

    result = TOKEN.sub(replace, value)
    if missing:
        raise ValueError("unknown visual scenario token(s): " + ", ".join(sorted(set(missing))))
    return result


def parse_overrides(values: Sequence[str]) -> Dict[str, str]:
    overrides = {}
    for item in values:
        if "=" not in item:
            raise ValueError("--set requires NAME=VALUE: " + item)
        name, value = item.split("=", 1)
        if not name or not value:
            raise ValueError("--set requires non-empty NAME and VALUE: " + item)
        overrides[name] = value
    return overrides


def prepare_scenario(
    registry: Mapping[str, Any],
    scenario_id: str,
    context: Mapping[str, str],
    overrides: Optional[Mapping[str, str]] = None,
    headless: bool = False,
) -> Dict[str, Any]:
    try:
        scenario = dict(registry["scenarios"][scenario_id])
    except KeyError as exc:
        raise ValueError("unknown visual scenario: " + scenario_id) from exc
    arguments = dict(scenario["arguments"])
    for name, value in (overrides or {}).items():
        if name not in arguments:
            raise ValueError(
                "scenario " + scenario_id + " has no declared launch argument: " + name
            )
        arguments[name] = str(value)
    if headless:
        for name in ("gui", "rviz"):
            if name in arguments:
                arguments[name] = "false"

    expanded_arguments = {
        name: expand(value, context) for name, value in arguments.items()
    }
    required_paths = [expand(value, context) for value in scenario["required_paths"]]
    missing = [value for value in required_paths if not Path(value).is_file()]
    if missing:
        raise FileNotFoundError("required visual scenario file(s) missing: " + ", ".join(missing))
    command = ["roslaunch", scenario["package"], scenario["launch"]]
    command.extend(name + ":=" + value for name, value in expanded_arguments.items())
    scenario["arguments"] = expanded_arguments
    scenario["required_paths"] = required_paths
    scenario["command"] = command
    return scenario


def print_scenarios(registry: Mapping[str, Any]) -> None:
    for scenario_id, scenario in registry["scenarios"].items():
        print("{:<14} {:<22} {}".format(scenario_id, scenario["title"], scenario["description"]))


def launch_scenario(scenario: Mapping[str, Any], session_dir: Path) -> int:
    if shutil.which("roslaunch") is None:
        raise RuntimeError("roslaunch is unavailable; source ROS Noetic before starting the demo")
    ros_home = session_dir / "ros-home"
    ros_log = session_dir / "ros-log"
    gazebo_log = session_dir / "gazebo-log"
    pycache = session_dir / "pycache"
    for path in (ros_home, ros_log, gazebo_log, pycache):
        path.mkdir(parents=True, exist_ok=True)
    environment = os.environ.copy()
    environment.update(
        {
            "ROS_HOME": str(ros_home),
            "ROS_LOG_DIR": str(ros_log),
            "GAZEBO_LOG_PATH": str(gazebo_log),
            "GAZEBO_MODEL_DATABASE_URI": "",
            "PYTHONPYCACHEPREFIX": str(pycache),
        }
    )
    process = subprocess.Popen(scenario["command"], env=environment)
    try:
        return process.wait()
    except KeyboardInterrupt:
        process.send_signal(signal.SIGINT)
        try:
            return process.wait(timeout=15.0)
        except subprocess.TimeoutExpired:
            process.terminate()
            return process.wait(timeout=5.0)


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="List or launch extensible QRS Gazebo/RViz visual scenarios"
    )
    parser.add_argument("scenario", nargs="?", help="scenario id from the registry")
    parser.add_argument("--registry", type=Path, default=default_registry())
    parser.add_argument("--list", action="store_true", help="list available scenarios")
    parser.add_argument("--dry-run", action="store_true", help="print the roslaunch command")
    parser.add_argument("--headless", action="store_true", help="disable Gazebo GUI and RViz")
    parser.add_argument(
        "--set", dest="overrides", action="append", default=[], metavar="NAME=VALUE"
    )
    parser.add_argument(
        "--workspace-tmp",
        type=Path,
        help="temporary root; defaults to the robotics workspace tmp directory",
    )
    return parser


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = build_parser()
    arguments = parser.parse_args(argv)
    try:
        registry = load_registry(arguments.registry.resolve())
        if arguments.list:
            print_scenarios(registry)
            return 0
        if not arguments.scenario:
            parser.error("scenario is required unless --list is used")
        project_root = repository_root()
        workspace_tmp = (
            arguments.workspace_tmp.resolve()
            if arguments.workspace_tmp
            else Path(os.environ.get("WORKSPACE_TMP", default_workspace_tmp(project_root))).resolve()
        )
        if arguments.dry_run:
            session_dir = workspace_tmp / "visual-demo" / (arguments.scenario + "-preview")
        else:
            visual_root = workspace_tmp / "visual-demo"
            visual_root.mkdir(parents=True, exist_ok=True)
            session_dir = Path(
                tempfile.mkdtemp(prefix=arguments.scenario + "-", dir=str(visual_root))
            )
        context = expansion_context(project_root, workspace_tmp, session_dir)
        scenario = prepare_scenario(
            registry,
            arguments.scenario,
            context,
            parse_overrides(arguments.overrides),
            arguments.headless,
        )
        print("scenario={}".format(arguments.scenario))
        print("session_dir={}".format(session_dir))
        print("command={}".format(shlex.join(scenario["command"])))
        if arguments.dry_run:
            return 0
        return launch_scenario(scenario, session_dir)
    except (FileNotFoundError, RuntimeError, ValueError) as exc:
        print("ERROR: " + str(exc), file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
