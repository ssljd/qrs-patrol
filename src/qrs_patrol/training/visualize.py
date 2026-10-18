"""Interactive Isaac Gym Preview 4 viewer for the frozen evaluation scenes."""

from __future__ import annotations

import argparse
import copy
import json
from pathlib import Path
import sys
from typing import Any, Dict, Optional, Sequence, Tuple

import yaml

from qrs_patrol.training.evaluation import (
    EVALUATION_SCENARIOS,
    EVALUATION_SCENARIO_INFO,
    configure_scenario_environment,
    scenario_settings,
    sha256_file,
)


DEFAULT_STEPS = 600
DEFAULT_TASK = "anymal_c_flat"
DEFAULT_SEED = 42


def repository_root() -> Path:
    return Path(__file__).resolve().parents[3]


def split_visualization_arguments(
    argv: Sequence[str],
) -> Tuple[argparse.Namespace, Sequence[str]]:
    """Parse viewer options while preserving supported legged_gym options."""

    parser = argparse.ArgumentParser(
        description="Display one frozen QRS reinforcement-learning scene."
    )
    parser.add_argument("--list", action="store_true", dest="list_scenarios")
    parser.add_argument("--dry-run", action="store_true")
    parser.add_argument("--scenario", choices=EVALUATION_SCENARIOS)
    parser.add_argument("--steps", type=int, default=DEFAULT_STEPS)
    parser.add_argument("--checkpoint-file", type=Path)
    known, passthrough = parser.parse_known_args(list(argv))
    if not known.list_scenarios and known.scenario is None:
        parser.error("--scenario is required unless --list is used")
    if known.steps < 1:
        parser.error("--steps must be at least 1")
    return known, passthrough


def format_scenario_list() -> str:
    rows = []
    for scenario in EVALUATION_SCENARIOS:
        info = EVALUATION_SCENARIO_INFO[scenario]
        rows.append(
            "{:<16} {:<12} {}".format(
                scenario, info["title"], info["description"]
            ).rstrip()
        )
    return "\n".join(rows)


def _release_manifest(project_root: Path) -> Path:
    release_path = project_root / "release/production.yaml"
    release = yaml.safe_load(release_path.read_text(encoding="utf-8"))
    raw_manifest = release.get("artifacts", {}).get("policy_manifest")
    if not raw_manifest:
        raise ValueError("production release does not declare policy_manifest")
    manifest = (project_root / str(raw_manifest)).resolve()
    if not manifest.is_file():
        raise FileNotFoundError("production policy manifest does not exist: " + str(manifest))
    return manifest


def resolve_default_checkpoint(project_root: Path) -> Path:
    """Resolve the rsl_rl checkpoint used to export the production policy."""

    manifest_path = _release_manifest(project_root)
    manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
    raw_checkpoint = manifest.get("checkpoint")
    expected_hash = manifest.get("checkpoint_sha256")
    if not raw_checkpoint or not expected_hash:
        raise ValueError("production policy manifest has no source checkpoint contract")
    candidate = Path(str(raw_checkpoint)).expanduser()
    if not candidate.is_absolute():
        candidate = (project_root / candidate).resolve()
    if candidate.is_file() and sha256_file(candidate) == expected_hash:
        return candidate

    for path in sorted((project_root / "runs/P01").glob("**/model_*.pt")):
        if sha256_file(path) == expected_hash:
            return path.resolve()
    raise FileNotFoundError(
        "cannot locate the checkpoint recorded by the production policy manifest"
    )


def resolve_checkpoint(project_root: Path, explicit: Optional[Path]) -> Path:
    checkpoint = (
        explicit.expanduser().resolve()
        if explicit is not None
        else resolve_default_checkpoint(project_root)
    )
    if not checkpoint.is_file():
        raise FileNotFoundError("viewer checkpoint does not exist: " + str(checkpoint))
    return checkpoint


def visualization_plan(
    project_root: Path,
    scenario: str,
    steps: int,
    checkpoint_file: Optional[Path] = None,
) -> Dict[str, Any]:
    checkpoint = resolve_checkpoint(project_root, checkpoint_file)
    return {
        "backend": "isaac_gym_preview_4",
        "task": DEFAULT_TASK,
        "scenario": scenario,
        "title": EVALUATION_SCENARIO_INFO[scenario]["title"],
        "steps": steps,
        "seed": DEFAULT_SEED,
        "checkpoint": str(checkpoint),
        "scenario_settings": scenario_settings(scenario),
    }


def _has_option(argv: Sequence[str], name: str) -> bool:
    return any(item == name or item.startswith(name + "=") for item in argv)


def _legged_gym_arguments(argv: Sequence[str]):
    import isaacgym  # noqa: F401 - Preview 4 must load before torch
    import legged_gym.envs  # noqa: F401 - registers tasks
    from legged_gym.utils import get_args

    forwarded = list(argv)
    for name, value in (
        ("--task", DEFAULT_TASK),
        ("--num_envs", "1"),
        ("--seed", str(DEFAULT_SEED)),
    ):
        if not _has_option(forwarded, name):
            forwarded.extend((name, value))
    original = sys.argv
    try:
        sys.argv = [original[0], *forwarded]
        return get_args()
    finally:
        sys.argv = original


def run_viewer(plan: Dict[str, Any], passthrough: Sequence[str]) -> Dict[str, Any]:
    """Load one accepted checkpoint into an interactive, bounded viewer."""

    import isaacgym  # noqa: F401 - Preview 4 must load before torch
    import legged_gym.envs  # noqa: F401 - registers tasks
    import torch
    from legged_gym.utils import task_registry

    gym_args = _legged_gym_arguments(passthrough)
    if gym_args.headless:
        raise ValueError("RL visualization cannot be invoked with --headless")
    if gym_args.task != DEFAULT_TASK:
        raise ValueError("RL visualization requires task " + DEFAULT_TASK)
    if gym_args.num_envs not in (None, 1):
        raise ValueError("RL visualization requires exactly one environment")

    registered_env_cfg, registered_train_cfg = task_registry.get_cfgs(
        name=gym_args.task
    )
    env_cfg = copy.deepcopy(registered_env_cfg)
    train_cfg = copy.deepcopy(registered_train_cfg)
    configure_scenario_environment(
        env_cfg,
        str(plan["scenario"]),
        1,
        int(plan["seed"]),
    )

    env = None
    completed = 0
    try:
        env, _ = task_registry.make_env(
            name=gym_args.task, args=gym_args, env_cfg=env_cfg
        )
        train_cfg.runner.resume = False
        runner, _ = task_registry.make_alg_runner(
            env=env,
            args=gym_args,
            train_cfg=train_cfg,
            log_root=None,
        )
        runner.load(str(plan["checkpoint"]), load_optimizer=False)
        policy = runner.get_inference_policy(device=env.device)
        observations = env.get_observations()
        with torch.inference_mode():
            for _ in range(int(plan["steps"])):
                if env.viewer is not None and env.gym.query_viewer_has_closed(env.viewer):
                    break
                actions = policy(observations.detach())
                observations, _, _, _, _ = env.step(actions.detach())
                completed += 1
    finally:
        if env is not None:
            if env.viewer is not None:
                env.gym.destroy_viewer(env.viewer)
            env.gym.destroy_sim(env.sim)

    result = dict(plan)
    result.update(status="passed", completed_steps=completed)
    return result


def main(argv: Optional[Sequence[str]] = None) -> int:
    try:
        arguments, passthrough = split_visualization_arguments(
            list(sys.argv[1:] if argv is None else argv)
        )
        if arguments.list_scenarios:
            print(format_scenario_list())
            return 0
        plan = visualization_plan(
            repository_root(),
            arguments.scenario,
            arguments.steps,
            arguments.checkpoint_file,
        )
        if arguments.dry_run:
            print(json.dumps(plan, indent=2, sort_keys=True))
            return 0
        result = run_viewer(plan, passthrough)
    except (FileNotFoundError, OSError, RuntimeError, ValueError) as exc:
        print(json.dumps({"status": "error", "error": str(exc)}), file=sys.stderr)
        return 1
    print(json.dumps(result, sort_keys=True))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
