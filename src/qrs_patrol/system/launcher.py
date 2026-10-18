"""One-command launcher for the unified P01 runtime."""

from __future__ import annotations

import argparse
import os
from pathlib import Path
import shlex
import shutil
import signal
import subprocess
import sys
import tempfile
from typing import Any, Dict, Mapping, Optional, Sequence

import yaml

from qrs_patrol.benchmarking.campaign import load_scene_catalog
from qrs_patrol.system.safety import load_system_config, system_config_fingerprint


def repository_root() -> Path:
    return Path(__file__).resolve().parents[3]


def default_workspace_tmp(project_root: Path) -> Path:
    return project_root.parents[1] / "tmp"


def _resolve(project_root: Path, raw_path: str) -> Path:
    return (project_root / raw_path).resolve()


def build_system_launch(
    config: Mapping[str, Any],
    output_dir: Path,
    headless: bool = False,
    allow_fault_injection: bool = False,
    mission_enabled: bool = True,
    perception_enabled: bool = True,
    route_override: Optional[Path] = None,
    scene_id: Optional[str] = None,
    benchmark_enabled: bool = False,
) -> Dict[str, Any]:
    project_root = Path(str(config["_project_root"]))
    components = {name: Path(value) for name, value in config["_component_paths"].items()}
    release = yaml.safe_load(components["release"].read_text(encoding="utf-8"))
    if not isinstance(release, Mapping) or release.get("release_id") != "p01-production":
        raise ValueError("release manifest must identify p01-production")
    declared_artifacts = release.get("artifacts")
    if not isinstance(declared_artifacts, Mapping):
        raise ValueError("release manifest artifacts must be a mapping")
    artifacts = {
        name: _resolve(project_root, str(value))
        for name, value in declared_artifacts.items()
    }
    declared_provenance = release.get("provenance")
    if not isinstance(declared_provenance, Mapping):
        raise ValueError("release manifest provenance must be a mapping")
    provenance = {
        "provenance_" + str(name): _resolve(project_root, str(value))
        for name, value in declared_provenance.items()
    }
    catalog = load_scene_catalog(components["scenes"], project_root)
    selected_scene_id = scene_id or str(config["runtime"].get("default_scene", ""))
    if selected_scene_id not in catalog["scenes"]:
        raise ValueError("unknown production scene: " + selected_scene_id)
    scene = catalog["scenes"][selected_scene_id]
    required = {
        "policy": artifacts["policy"],
        "policy_manifest": artifacts["policy_manifest"],
        "actuator_model": artifacts["actuator_model"],
        "locomotion": components["locomotion"],
        "map": Path(scene["map"]),
        "route": route_override.resolve() if route_override else Path(scene["route"]),
        "world": Path(scene["world"]),
        "anomaly_detection": components["anomaly_detection"],
        "benchmark": components["benchmark"],
        **provenance,
    }
    missing = [str(path) for path in required.values() if not path.is_file()]
    if missing:
        raise FileNotFoundError("unified system input is missing: " + ", ".join(missing))
    gui = False if headless else bool(config["runtime"]["gui"])
    rviz = False if headless else bool(config["runtime"]["rviz"])
    command = [
        "roslaunch",
        "qrs_patrol_system",
        "system.launch",
        "system_config:=" + str(config["_config_path"]),
        "policy:=" + str(required["policy"]),
        "manifest:=" + str(required["policy_manifest"]),
        "actuator_model:=" + str(required["actuator_model"]),
        "locomotion_config:=" + str(required["locomotion"]),
        "map_file:=" + str(required["map"]),
        "route:=" + str(required["route"]),
        "world_name:=" + str(required["world"]),
        "anomaly_config:=" + str(required["anomaly_detection"]),
        "benchmark_config:=" + str(required["benchmark"]),
        "output_dir:=" + str(output_dir.resolve()),
        "gui:=" + str(gui).lower(),
        "rviz:=" + str(rviz).lower(),
        "mission_enabled:=" + str(bool(mission_enabled)).lower(),
        "perception_enabled:=" + str(bool(perception_enabled)).lower(),
        "allow_fault_injection:=" + str(bool(allow_fault_injection)).lower(),
        "benchmark_enabled:=" + str(bool(benchmark_enabled)).lower(),
    ]
    return {
        "command": command,
        "required": {name: str(path) for name, path in required.items()},
        "output_dir": str(output_dir.resolve()),
        "scene": selected_scene_id,
        "config_sha256": system_config_fingerprint(config),
    }


def launch(prepared: Mapping[str, Any], session_dir: Path) -> int:
    if shutil.which("roslaunch") is None:
        raise RuntimeError("roslaunch is unavailable; source ROS Noetic before starting P01")
    environment = os.environ.copy()
    runtime_paths = {
        "ROS_HOME": session_dir / "ros-home",
        "ROS_LOG_DIR": session_dir / "ros-log",
        "GAZEBO_LOG_PATH": session_dir / "gazebo-log",
        "PYTHONPYCACHEPREFIX": session_dir / "pycache",
    }
    for path in runtime_paths.values():
        path.mkdir(parents=True, exist_ok=True)
    environment.update({name: str(path) for name, path in runtime_paths.items()})
    environment["GAZEBO_MODEL_DATABASE_URI"] = ""
    # roslaunch creates a process tree (rosmaster, Gazebo and nodes).  Give the
    # tree its own session so Ctrl-C can stop the whole runtime without leaving
    # a stale Gazebo master that contaminates the next scene.
    process = subprocess.Popen(prepared["command"], env=environment, start_new_session=True)
    try:
        return process.wait()
    except KeyboardInterrupt:
        os.killpg(process.pid, signal.SIGINT)
        try:
            return process.wait(timeout=15.0)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGTERM)
            try:
                return process.wait(timeout=5.0)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                return process.wait(timeout=5.0)


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = argparse.ArgumentParser(description="Launch the unified P01 patrol system")
    parser.add_argument(
        "--config", type=Path, default=repository_root() / "configs/runtime/system.yaml"
    )
    parser.add_argument("--workspace-tmp", type=Path)
    parser.add_argument("--route", type=Path)
    parser.add_argument("--scene", help="scene id from configs/runtime/scenes.yaml")
    parser.add_argument("--dry-run", action="store_true")
    parser.add_argument("--headless", action="store_true")
    parser.add_argument("--allow-fault-injection", action="store_true")
    parser.add_argument("--benchmark", action="store_true")
    parser.add_argument("--no-mission", action="store_true")
    parser.add_argument("--no-perception", action="store_true")
    arguments = parser.parse_args(argv)
    try:
        project_root = repository_root()
        config = load_system_config(arguments.config, project_root)
        workspace_tmp = (
            arguments.workspace_tmp.resolve()
            if arguments.workspace_tmp
            else Path(os.environ.get("WORKSPACE_TMP", default_workspace_tmp(project_root))).resolve()
        )
        if arguments.dry_run:
            session_dir = workspace_tmp / "system" / "preview"
        else:
            system_root = workspace_tmp / "system"
            system_root.mkdir(parents=True, exist_ok=True)
            session_dir = Path(tempfile.mkdtemp(prefix="p01-", dir=str(system_root)))
        prepared = build_system_launch(
            config,
            session_dir,
            headless=arguments.headless,
            allow_fault_injection=arguments.allow_fault_injection,
            mission_enabled=not arguments.no_mission,
            perception_enabled=not arguments.no_perception,
            route_override=arguments.route,
            scene_id=arguments.scene,
            benchmark_enabled=arguments.benchmark,
        )
        print("system_config={}".format(config["_config_path"]))
        print("config_sha256={}".format(prepared["config_sha256"]))
        print("session_dir={}".format(session_dir))
        print("scene={}".format(prepared["scene"]))
        print("command={}".format(shlex.join(prepared["command"])))
        if arguments.dry_run:
            return 0
        return launch(prepared, session_dir)
    except (FileNotFoundError, OSError, RuntimeError, TypeError, ValueError) as exc:
        print("ERROR: " + str(exc), file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
