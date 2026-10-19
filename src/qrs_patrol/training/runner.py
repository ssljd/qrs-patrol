"""Bounded Isaac Gym Preview 4 training and viewer entry points for P01."""

import argparse
import copy
import json
from pathlib import Path
import sys
from typing import Optional, Sequence, Tuple

from qrs_patrol.training.ablation import apply_reward_ablation, get_ablation, protocol_record
from qrs_patrol.training.backends import (
    AlgorithmSpec,
    apply_algorithm_spec,
    create_algorithm_runner,
    load_algorithm_spec,
    reset_runner_state,
)
from qrs_patrol.training.robustness import (
    ROBUST_ENVIRONMENT_COUNT,
    ROBUST_ITERATIONS,
    ROBUST_SEEDS,
    ROBUST_TASK,
    get_robust_stage,
    protocol_record as robust_protocol_record,
)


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
    parser.add_argument("--algorithm", default="ppo")
    parser.add_argument("--scale-stage", action="store_true")
    parser.add_argument("--baseline-stage", action="store_true")
    parser.add_argument("--ablation-stage", action="store_true")
    parser.add_argument("--ablation")
    parser.add_argument("--robust-stage")
    parser.add_argument("--robust-debug", action="store_true")
    parser.add_argument("--robust-scale-stage", action="store_true")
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


def validate_robust_arguments(
    name: Optional[str],
    seed: Optional[int],
    num_envs: Optional[int],
    iterations: Optional[int],
    task: str,
    debug: bool,
    scale_stage: bool = False,
) -> None:
    """Reject E07 invocations that drift from debug or formal budgets."""

    if name is None:
        raise ValueError("E07 robust training requires --robust-stage")
    get_robust_stage(name)
    if task != ROBUST_TASK:
        raise ValueError(f"E07 robust training requires task {ROBUST_TASK}")
    if seed not in ROBUST_SEEDS:
        raise ValueError("E07 robust seed must be one of: 0, 1, 2")
    if debug and scale_stage:
        raise ValueError("E07 debug and scale modes are mutually exclusive")
    if debug:
        allowed_envs = (64,)
        expected_iterations = 5
        label = "debug"
    elif scale_stage:
        allowed_envs = SCALE_ENVIRONMENT_COUNTS
        expected_iterations = 5
        label = "scale"
    else:
        allowed_envs = (ROBUST_ENVIRONMENT_COUNT,)
        expected_iterations = ROBUST_ITERATIONS
        label = "formal"
    if num_envs not in allowed_envs:
        raise ValueError(
            f"E07 {label} training requires environment count in "
            + ", ".join(str(item) for item in allowed_envs)
        )
    if iterations != expected_iterations:
        raise ValueError(
            f"E07 {label} training requires exactly "
            f"{expected_iterations} learning iterations"
        )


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


def _write_json(path: Path, value: dict) -> None:
    path.write_text(
        json.dumps(value, indent=2, sort_keys=True) + "\n", encoding="utf-8"
    )


def train(
    log_root: Path,
    args,
    algorithm_spec: AlgorithmSpec,
    ablation_name: Optional[str] = None,
    robust_stage_name: Optional[str] = None,
    robust_debug: bool = False,
    robust_scale_stage: bool = False,
) -> dict:
    """Train through the pinned registry while keeping outputs in the QRS run."""

    import isaacgym  # noqa: F401 - must load before torch through legged_gym
    import legged_gym.envs  # noqa: F401 - registers tasks
    from legged_gym.utils import task_registry

    if not args.headless:
        raise ValueError("legacy training must be invoked with --headless")
    log_root = _prepare_log_root(log_root)
    registered_env_cfg, registered_train_cfg = task_registry.get_cfgs(name=args.task)
    env_cfg = copy.deepcopy(registered_env_cfg)
    train_cfg = apply_algorithm_spec(registered_train_cfg, algorithm_spec)
    if args.seed is not None:
        env_cfg.seed = args.seed
        train_cfg.seed = args.seed
    _write_json(log_root / "algorithm.json", algorithm_spec.record())
    ablation = None
    if ablation_name is not None:
        ablation = apply_reward_ablation(env_cfg, ablation_name)
        protocol = protocol_record(ablation, train_cfg.seed)
        with (log_root / "e06-protocol.json").open("w", encoding="utf-8") as stream:
            json.dump(protocol, stream, indent=2, sort_keys=True)
            stream.write("\n")
    robust_stage = None
    if robust_stage_name is not None:
        robust_stage = get_robust_stage(robust_stage_name)
        protocol = robust_protocol_record(
            robust_stage,
            train_cfg.seed,
            robust_debug,
            args.num_envs if robust_scale_stage else 0,
        )
        with (log_root / "e07-protocol.json").open("w", encoding="utf-8") as stream:
            json.dump(protocol, stream, indent=2, sort_keys=True)
            stream.write("\n")
    env, _ = task_registry.make_env(name=args.task, args=args, env_cfg=env_cfg)
    runner, train_cfg = create_algorithm_runner(
        task_registry,
        env,
        args,
        train_cfg,
        str(log_root),
        algorithm_spec,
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
        "algorithm": algorithm_spec.name,
        "algorithm_family": algorithm_spec.family,
        "runtime_interface": algorithm_spec.runtime_interface,
        "task": args.task,
        "seed": train_cfg.seed,
        "num_envs": env.num_envs,
        "iterations": runner.current_learning_iteration,
        "timesteps": runner.tot_timesteps,
        "reported_training_seconds": round(runner.tot_time, 2),
        "log_dir": str(Path(runner.log_dir).resolve()),
        "checkpoint": str(checkpoint.resolve()),
    }
    if hasattr(runner, "total_updates"):
        result["gradient_updates"] = runner.total_updates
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
    if robust_stage is not None:
        result.update(
            {
                "experiment_id": (
                    "P01-E07-debug"
                    if robust_debug
                    else "P01-E07-scale"
                    if robust_scale_stage
                    else "P01-E07"
                ),
                "robust_stage": robust_stage.name,
                "terrain_curriculum": robust_stage.terrain_curriculum,
                "observation_noise": robust_stage.observation_noise,
                "action_delay_steps": list(robust_stage.action_delay_steps),
                "motor_strength_range": list(robust_stage.motor_strength_range),
            }
        )
    _write_json(log_root / "training-result.json", result)
    print(json.dumps(result, sort_keys=True))
    return result


def viewer(
    log_root: Path, args, steps: int, algorithm_spec: AlgorithmSpec
) -> dict:
    """Open a bounded viewer and load a checkpoint from a QRS run directory."""

    import isaacgym  # noqa: F401 - must load before torch through legged_gym
    import legged_gym.envs  # noqa: F401 - registers tasks
    from legged_gym.utils import task_registry

    log_root = log_root.resolve()
    if not log_root.is_dir():
        raise ValueError(f"training log root does not exist: {log_root}")
    if args.headless:
        raise ValueError("viewer mode cannot be invoked with --headless")

    registered_env_cfg, registered_train_cfg = task_registry.get_cfgs(name=args.task)
    env_cfg = copy.deepcopy(registered_env_cfg)
    train_cfg = apply_algorithm_spec(registered_train_cfg, algorithm_spec)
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
    runner, _ = create_algorithm_runner(
        task_registry,
        env,
        args,
        train_cfg,
        str(log_root),
        algorithm_spec,
    )
    policy = runner.get_inference_policy(device=env.device)
    completed = 0
    for _ in range(steps):
        actions = policy(observations.detach())
        observations, _, _, dones, _ = env.step(actions.detach())
        reset_runner_state(runner, dones)
        completed += 1
    result = {
        "mode": "viewer",
        "status": "passed",
        "algorithm": algorithm_spec.name,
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
        algorithm_spec = load_algorithm_spec(qrs_args.algorithm)
        if (
            qrs_args.robust_debug or qrs_args.robust_scale_stage
        ) and qrs_args.robust_stage is None:
            raise ValueError(
                "--robust-debug and --robust-scale-stage require --robust-stage"
            )
        if qrs_args.robust_stage is not None:
            from qrs_patrol.training.robust_runtime import register_robust_task

            register_robust_task(qrs_args.robust_stage)
        gym_args = _legged_gym_arguments(passthrough)
        selected_stages = sum(
            (
                qrs_args.scale_stage,
                qrs_args.baseline_stage,
                qrs_args.ablation_stage,
                qrs_args.robust_stage is not None,
            )
        )
        if selected_stages > 1:
            raise ValueError("stage flags are mutually exclusive")
        if selected_stages and algorithm_spec.name != "ppo":
            raise ValueError(
                "frozen scale, baseline, ablation, and robustness protocols "
                "require algorithm ppo; use the generic rl-train entry for comparisons"
            )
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
        if qrs_args.robust_stage is not None:
            if qrs_args.mode != "train":
                raise ValueError("--robust-stage is valid only in train mode")
            validate_robust_arguments(
                qrs_args.robust_stage,
                gym_args.seed,
                gym_args.num_envs,
                gym_args.max_iterations,
                gym_args.task,
                qrs_args.robust_debug,
                qrs_args.robust_scale_stage,
            )
        if qrs_args.mode == "train":
            report = train(
                qrs_args.log_root,
                gym_args,
                algorithm_spec,
                qrs_args.ablation if qrs_args.ablation_stage else None,
                qrs_args.robust_stage,
                qrs_args.robust_debug,
                qrs_args.robust_scale_stage,
            )
        else:
            report = viewer(
                qrs_args.log_root,
                gym_args,
                qrs_args.viewer_steps,
                algorithm_spec,
            )
    except (FileExistsError, OSError, RuntimeError, ValueError) as exc:
        print(json.dumps({"status": "error", "error": str(exc)}), file=sys.stderr)
        return 1
    return 0 if report["status"] == "passed" else 1


if __name__ == "__main__":
    raise SystemExit(main())
