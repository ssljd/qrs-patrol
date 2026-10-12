"""Bounded Isaac Gym Preview 4 training and viewer entry points for P01."""

import argparse
import json
from pathlib import Path
import sys
from typing import Optional, Sequence, Tuple

from qrs_patrol.ablation import apply_reward_ablation, get_ablation, protocol_record


SCALE_ENVIRONMENT_COUNTS = (512, 1024, 2048)
BASELINE_SEEDS = (0, 1, 2)
BASELINE_ENVIRONMENT_COUNT = 2048
BASELINE_ITERATIONS = 300


def split_qrs_arguments(argv: Sequence[str]) -> Tuple[argparse.Namespace, Sequence[str]]:
    """Parse QRS-only options and leave NVIDIA/legged_gym options untouched."""

    parser = argparse.ArgumentParser(add_help=False)
    parser.add_argument("mode", choices=("train", "viewer"))
    parser.add_argument("--log-root", required=True, type=Path)
    parser.add_argument("--viewer-steps", type=int, default=600)
    parser.add_argument("--scale-stage", action="store_true")
    parser.add_argument("--baseline-stage", action="store_true")
    parser.add_argument("--ablation-stage", action="store_true")
    parser.add_argument("--ablation")
    known, passthrough = parser.parse_known_args(list(argv))
    if known.viewer_steps < 1:
        parser.error("--viewer-steps must be at least 1")
    return known, passthrough


def validate_scale_environment_count(value: Optional[int]) -> int:
    """Return a valid E03 scale count or reject an out-of-order stage size."""

    if value not in SCALE_ENVIRONMENT_COUNTS:
        allowed = ", ".join(str(item) for item in SCALE_ENVIRONMENT_COUNTS)
        raise ValueError(f"E03 scale environment count must be one of: {allowed}")
    return value


def validate_baseline_arguments(seed: Optional[int], num_envs: Optional[int], iterations: Optional[int]) -> None:
    """Reject E04 invocations that diverge from the frozen unified baseline."""

    if seed not in BASELINE_SEEDS:
        raise ValueError("E04 baseline seed must be one of: 0, 1, 2")
    if num_envs != BASELINE_ENVIRONMENT_COUNT:
        raise ValueError("E04 baseline requires exactly 2048 environments")
    if iterations != BASELINE_ITERATIONS:
        raise ValueError("E04 baseline requires exactly 300 learning iterations")


def validate_ablation_arguments(
    name: Optional[str],
    seed: Optional[int],
    num_envs: Optional[int],
    iterations: Optional[int],
    task: str,
) -> None:
    """Reject E06 invocations that confound the frozen single-variable study."""

    if name is None:
        raise ValueError("E06 ablation requires --ablation")
    get_ablation(name)
    if task != "anymal_c_flat":
        raise ValueError("E06 ablation requires task anymal_c_flat")
    if seed not in BASELINE_SEEDS:
        raise ValueError("E06 ablation seed must be one of: 0, 1, 2")
    if num_envs != BASELINE_ENVIRONMENT_COUNT:
        raise ValueError("E06 ablation requires exactly 2048 environments")
    if iterations != BASELINE_ITERATIONS:
        raise ValueError("E06 ablation requires exactly 300 learning iterations")


def _legged_gym_arguments(argv: Sequence[str]):
    """Use the pinned legged_gym parser without leaking QRS-only arguments."""

    import isaacgym  # noqa: F401 - Isaac Gym must be imported before torch
    import legged_gym.envs  # noqa: F401 - establish upstream import order
    from legged_gym.utils import get_args

    original = sys.argv
    try:
        sys.argv = [original[0], *argv]
        return get_args()
    finally:
        sys.argv = original


def _prepare_log_root(path: Path) -> Path:
    path = path.resolve()
    path.mkdir(parents=True, exist_ok=True)
    if any(path.iterdir()):
        raise FileExistsError(f"training log root is not empty: {path}")
    return path


def train(log_root: Path, args, ablation_name: Optional[str] = None) -> dict:
    """Train through the pinned registry while keeping outputs in the QRS run."""

    import isaacgym  # noqa: F401 - must load before torch through legged_gym
    import legged_gym.envs  # noqa: F401 - registers tasks
    from legged_gym.utils import task_registry

    if not args.headless:
        raise ValueError("legacy training must be invoked with --headless")
    log_root = _prepare_log_root(log_root)
    env_cfg, train_cfg = task_registry.get_cfgs(name=args.task)
    if args.seed is not None:
        env_cfg.seed = args.seed
        train_cfg.seed = args.seed
    ablation = None
    if ablation_name is not None:
        ablation = apply_reward_ablation(env_cfg, ablation_name)
        protocol = protocol_record(ablation, train_cfg.seed)
        with (log_root / "e06-protocol.json").open("w", encoding="utf-8") as stream:
            json.dump(protocol, stream, indent=2, sort_keys=True)
            stream.write("\n")
    env, _ = task_registry.make_env(name=args.task, args=args, env_cfg=env_cfg)
    runner, train_cfg = task_registry.make_alg_runner(
        env=env,
        args=args,
        train_cfg=train_cfg,
        log_root=str(log_root),
    )
    runner.learn(
        num_learning_iterations=train_cfg.runner.max_iterations,
        init_at_random_ep_len=True,
    )
    if runner.writer is not None:
        runner.writer.flush()
        runner.writer.close()
    checkpoint = Path(runner.log_dir) / f"model_{runner.current_learning_iteration}.pt"
    result = {
        "mode": "train",
        "status": "passed" if checkpoint.is_file() else "failed",
        "task": args.task,
        "seed": train_cfg.seed,
        "num_envs": env.num_envs,
        "iterations": runner.current_learning_iteration,
        "timesteps": runner.tot_timesteps,
        "reported_training_seconds": round(runner.tot_time, 2),
        "log_dir": str(Path(runner.log_dir).resolve()),
        "checkpoint": str(checkpoint.resolve()),
    }
    if ablation is not None:
        result.update(
            {
                "experiment_id": "P01-E06",
                "ablation": ablation.name,
                "parameter": ablation.parameter,
                "baseline_value": ablation.baseline_value,
                "value": ablation.value,
            }
        )
    print(json.dumps(result, sort_keys=True))
    return result


def viewer(log_root: Path, args, steps: int) -> dict:
    """Open a bounded viewer and load a checkpoint from a QRS run directory."""

    import isaacgym  # noqa: F401 - must load before torch through legged_gym
    import legged_gym.envs  # noqa: F401 - registers tasks
    from legged_gym.utils import task_registry

    log_root = log_root.resolve()
    if not log_root.is_dir():
        raise ValueError(f"training log root does not exist: {log_root}")
    if args.headless:
        raise ValueError("viewer mode cannot be invoked with --headless")

    env_cfg, train_cfg = task_registry.get_cfgs(name=args.task)
    env_cfg.env.num_envs = args.num_envs or 1
    env_cfg.terrain.num_rows = 1
    env_cfg.terrain.num_cols = 1
    env_cfg.terrain.curriculum = False
    env_cfg.noise.add_noise = False
    env_cfg.domain_rand.randomize_friction = False
    env_cfg.domain_rand.push_robots = False
    env, _ = task_registry.make_env(name=args.task, args=args, env_cfg=env_cfg)
    observations = env.get_observations()
    train_cfg.runner.resume = True
    runner, _ = task_registry.make_alg_runner(
        env=env,
        name=args.task,
        args=args,
        train_cfg=train_cfg,
        log_root=str(log_root),
    )
    policy = runner.get_inference_policy(device=env.device)
    completed = 0
    for _ in range(steps):
        actions = policy(observations.detach())
        observations, _, _, _, _ = env.step(actions.detach())
        completed += 1
    result = {
        "mode": "viewer",
        "status": "passed",
        "task": args.task,
        "num_envs": env.num_envs,
        "steps": completed,
        "log_root": str(log_root),
    }
    print(json.dumps(result, sort_keys=True))
    return result


def main(argv: Optional[Sequence[str]] = None) -> int:
    raw = list(sys.argv[1:] if argv is None else argv)
    try:
        qrs_args, passthrough = split_qrs_arguments(raw)
        gym_args = _legged_gym_arguments(passthrough)
        selected_stages = sum(
            (qrs_args.scale_stage, qrs_args.baseline_stage, qrs_args.ablation_stage)
        )
        if selected_stages > 1:
            raise ValueError("stage flags are mutually exclusive")
        if qrs_args.scale_stage:
            if qrs_args.mode != "train":
                raise ValueError("--scale-stage is valid only in train mode")
            validate_scale_environment_count(gym_args.num_envs)
        if qrs_args.baseline_stage:
            if qrs_args.mode != "train":
                raise ValueError("--baseline-stage is valid only in train mode")
            validate_baseline_arguments(
                gym_args.seed, gym_args.num_envs, gym_args.max_iterations
            )
        if qrs_args.ablation_stage:
            if qrs_args.mode != "train":
                raise ValueError("--ablation-stage is valid only in train mode")
            validate_ablation_arguments(
                qrs_args.ablation,
                gym_args.seed,
                gym_args.num_envs,
                gym_args.max_iterations,
                gym_args.task,
            )
        if qrs_args.mode == "train":
            report = train(
                qrs_args.log_root,
                gym_args,
                qrs_args.ablation if qrs_args.ablation_stage else None,
            )
        else:
            report = viewer(qrs_args.log_root, gym_args, qrs_args.viewer_steps)
    except (FileExistsError, OSError, RuntimeError, ValueError) as exc:
        print(json.dumps({"status": "error", "error": str(exc)}), file=sys.stderr)
        return 1
    return 0 if report["status"] == "passed" else 1


if __name__ == "__main__":
    raise SystemExit(main())
