"""Load algorithm profiles and adapt them to the pinned legged_gym runner."""

from __future__ import annotations

from dataclasses import dataclass
import importlib
from pathlib import Path
import re
from typing import Any, Dict, Mapping, Optional, Tuple

import yaml

from qrs_patrol.training.backends.base import TrainingBackend


_ALGORITHM_NAME = re.compile(r"^[a-z][a-z0-9_]*$")
_REQUIRED_FIELDS = {
    "schema_version",
    "name",
    "title",
    "family",
    "description",
    "backend",
    "runner_class_name",
    "policy_class_name",
    "algorithm_class_name",
    "provider",
    "runtime_interface",
    "export_supported",
    "policy",
    "algorithm",
}


@dataclass(frozen=True)
class AlgorithmSpec:
    name: str
    title: str
    family: str
    description: str
    backend: str
    runner_class_name: str
    policy_class_name: str
    algorithm_class_name: str
    provider: str
    runtime_interface: str
    export_supported: bool
    policy: Mapping[str, Any]
    algorithm: Mapping[str, Any]
    config_path: Path

    def record(self) -> Dict[str, Any]:
        return {
            "schema_version": 1,
            "name": self.name,
            "title": self.title,
            "family": self.family,
            "description": self.description,
            "backend": self.backend,
            "runner_class_name": self.runner_class_name,
            "policy_class_name": self.policy_class_name,
            "algorithm_class_name": self.algorithm_class_name,
            "provider": self.provider,
            "runtime_interface": self.runtime_interface,
            "export_supported": self.export_supported,
            "config_path": str(self.config_path),
            "policy": dict(self.policy),
            "algorithm": dict(self.algorithm),
        }


def repository_root() -> Path:
    return Path(__file__).resolve().parents[4]


def algorithm_config_root(project_root: Optional[Path] = None) -> Path:
    root = repository_root() if project_root is None else project_root.resolve()
    return root / "configs/algorithms"


def available_algorithms(project_root: Optional[Path] = None) -> Tuple[str, ...]:
    root = algorithm_config_root(project_root)
    if not root.is_dir():
        return ()
    return tuple(sorted(path.stem for path in root.glob("*.yaml")))


def _mapping(value: Any, field: str, path: Path) -> Mapping[str, Any]:
    if not isinstance(value, dict):
        raise ValueError(f"algorithm field {field} must be a mapping: {path}")
    return value


def load_algorithm_spec(
    name: str, project_root: Optional[Path] = None
) -> AlgorithmSpec:
    if not _ALGORITHM_NAME.fullmatch(name):
        raise ValueError("invalid algorithm name: " + name)
    root = algorithm_config_root(project_root)
    path = root / (name + ".yaml")
    if not path.is_file():
        choices = ", ".join(available_algorithms(project_root)) or "none"
        raise ValueError(f"unknown algorithm {name}; available: {choices}")
    raw = yaml.safe_load(path.read_text(encoding="utf-8"))
    if not isinstance(raw, dict):
        raise ValueError("algorithm config must contain a mapping: " + str(path))
    missing = sorted(_REQUIRED_FIELDS - set(raw))
    if missing:
        raise ValueError(
            "algorithm config is missing fields " + ", ".join(missing) + ": " + str(path)
        )
    if raw["schema_version"] != 1:
        raise ValueError("unsupported algorithm schema: " + str(raw["schema_version"]))
    if raw["name"] != name:
        raise ValueError(f"algorithm name {raw['name']} does not match file {path.name}")
    for field in (
        "title",
        "family",
        "description",
        "backend",
        "runner_class_name",
        "policy_class_name",
        "algorithm_class_name",
        "provider",
        "runtime_interface",
    ):
        if not isinstance(raw[field], str) or not raw[field].strip():
            raise ValueError(f"algorithm field {field} must be a non-empty string: {path}")
    if not isinstance(raw["export_supported"], bool):
        raise ValueError("algorithm field export_supported must be boolean: " + str(path))
    return AlgorithmSpec(
        name=name,
        title=raw["title"],
        family=raw["family"],
        description=raw["description"],
        backend=raw["backend"],
        runner_class_name=raw["runner_class_name"],
        policy_class_name=raw["policy_class_name"],
        algorithm_class_name=raw["algorithm_class_name"],
        provider=raw["provider"],
        runtime_interface=raw["runtime_interface"],
        export_supported=raw["export_supported"],
        policy=_mapping(raw["policy"], "policy", path),
        algorithm=_mapping(raw["algorithm"], "algorithm", path),
        config_path=path.resolve(),
    )


def _backend(spec: AlgorithmSpec):
    try:
        module_name, symbol_name = spec.backend.split(":", 1)
    except ValueError as exc:
        raise ValueError("backend must use module:symbol syntax") from exc
    backend_class = getattr(importlib.import_module(module_name), symbol_name)
    if not isinstance(backend_class, type) or not issubclass(
        backend_class, TrainingBackend
    ):
        raise ValueError("backend provider does not implement TrainingBackend")
    return backend_class()


def apply_algorithm_spec(train_cfg: Any, spec: AlgorithmSpec) -> Any:
    """Return an isolated training config with one algorithm profile applied."""

    return _backend(spec).configure(train_cfg, spec)


def create_algorithm_runner(
    task_registry: Any,
    env: Any,
    args: Any,
    train_cfg: Any,
    log_root: Optional[str],
    spec: AlgorithmSpec,
):
    """Construct the selected runner without modifying external source trees."""

    return _backend(spec).create_runner(
        task_registry,
        env,
        args,
        train_cfg,
        log_root,
        spec,
    )
