"""Isaac Gym Preview 4 exporter for the frozen P01 E08 policy."""

from __future__ import annotations

import argparse
import copy
import json
from pathlib import Path
import subprocess
import sys
from typing import Any, Dict, Optional, Sequence, Tuple

from qrs_patrol.training.evaluation import write_json
from qrs_patrol.locomotion.contract import (
    ACTION_CLIP,
    ACTION_SCALE,
    BENCHMARK_CPU_THREADS,
    BENCHMARK_TIMED_ITERATIONS,
    BENCHMARK_WARMUP_ITERATIONS,
    MAXIMUM_BATCH1_P95_LATENCY_MS,
    MAXIMUM_ACTION_ERROR,
    MAXIMUM_OBSERVATION_ERROR,
    MINIMUM_BATCH1_FREQUENCY_HZ,
    TARGET_BATCH1_FREQUENCY_HZ,
    OBSERVATION_CLIP,
    contract_record,
    observation_scale_vector,
    sha256_file,
    validate_export_arguments,
)


def split_export_arguments(argv: Sequence[str]) -> Tuple[argparse.Namespace, Sequence[str]]:
    parser = argparse.ArgumentParser(add_help=False)
    parser.add_argument("--training-log-root", required=True, type=Path)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--fixed-samples", required=True, type=Path)
    parser.add_argument("--source-phase", required=True)
    parser.add_argument("--source-seed", required=True, type=int)
    parser.add_argument("--sample-count", required=True, type=int)
    parser.add_argument("--e15-candidate", action="store_true")
    known, passthrough = parser.parse_known_args(list(argv))
    return known, passthrough


def _legged_gym_arguments(argv: Sequence[str]):
    import isaacgym  # noqa: F401 - Preview 4 must load before torch
    import legged_gym.envs  # noqa: F401 - registers tasks
    from legged_gym.utils import get_args

    original = sys.argv
    try:
        sys.argv = [original[0], *argv]
        return get_args()
    finally:
        sys.argv = original


def _prepare_output(path: Path) -> Path:
    resolved = path.resolve()
    resolved.mkdir(parents=True, exist_ok=True)
    if any(resolved.iterdir()):
        raise FileExistsError("E08 export output is not empty: " + str(resolved))
    return resolved


def _configure_environment(env_cfg, environments: int) -> None:
    env_cfg.env.num_envs = environments
    env_cfg.noise.add_noise = False
    env_cfg.commands.curriculum = False
    env_cfg.domain_rand.randomize_base_mass = False
    env_cfg.domain_rand.randomize_friction = False
    env_cfg.domain_rand.push_robots = False
    env_cfg.terrain.mesh_type = "plane"
    env_cfg.terrain.measure_heights = False
    env_cfg.terrain.curriculum = False


def _raw_observations(env):
    import torch

    return torch.cat(
        (
            env.base_lin_vel,
            env.base_ang_vel,
            env.projected_gravity,
            env.commands[:, :3],
            env.dof_pos,
            env.dof_vel,
            env.actions,
        ),
        dim=-1,
    )


def _git_head(path: Path) -> str:
    return subprocess.check_output(
        ["git", "-C", str(path), "rev-parse", "HEAD"], text=True
    ).strip()


def run(argv: Sequence[str]) -> Dict[str, Any]:
    import isaacgym  # noqa: F401 - must precede torch
    import torch
    import legged_gym.envs  # noqa: F401 - registers tasks
    from legged_gym.utils import task_registry

    from qrs_patrol.locomotion.policy import ExportedLocomotionPolicy

    qrs_args, passthrough = split_export_arguments(argv)
    gym_args = _legged_gym_arguments(passthrough)
    if qrs_args.e15_candidate:
        candidate_arguments_valid = (
            gym_args.task == "anymal_c_flat"
            and qrs_args.source_phase == "dr2"
            and qrs_args.source_seed in (0, 1, 2)
            and gym_args.checkpoint == 300
            and gym_args.seed == 42
            and gym_args.num_envs == 4
            and qrs_args.sample_count == 64
            and gym_args.headless
        )
        if not candidate_arguments_valid:
            raise ValueError(
                "E15 candidate export requires anymal_c_flat, DR2 seed 0/1/2 "
                "model_300.pt, capture seed 42, 4 headless environments, and 64 samples"
            )
    else:
        validate_export_arguments(
            gym_args.task,
            qrs_args.source_phase,
            qrs_args.source_seed,
            gym_args.checkpoint,
            gym_args.seed,
            gym_args.num_envs,
            qrs_args.sample_count,
            gym_args.headless,
        )
    if gym_args.load_run is None:
        raise ValueError("E08 requires --load_run")
    checkpoint = (
        qrs_args.training_log_root.resolve()
        / gym_args.load_run
        / f"model_{gym_args.checkpoint}.pt"
    )
    if not checkpoint.is_file():
        raise FileNotFoundError("E08 checkpoint does not exist: " + str(checkpoint))
    if qrs_args.fixed_samples.exists():
        raise FileExistsError(
            "E08 fixed sample output already exists: " + str(qrs_args.fixed_samples)
        )
    output = _prepare_output(qrs_args.output)
    protocol = {
        "experiment_id": "P01-E08",
        "source_phase": qrs_args.source_phase,
        "source_seed": qrs_args.source_seed,
        "capture_seed": gym_args.seed,
        "sample_count": qrs_args.sample_count,
        "num_envs": gym_args.num_envs,
        "task": gym_args.task,
        "checkpoint": str(checkpoint),
        "checkpoint_sha256": sha256_file(checkpoint),
        "training_updates": False,
        "optimizer_state_loaded": False,
        "headless": gym_args.headless,
        "e15_candidate": qrs_args.e15_candidate,
    }
    write_json(output / "protocol.json", protocol)

    env = None
    try:
        registered_env_cfg, registered_train_cfg = task_registry.get_cfgs(
            name=gym_args.task
        )
        env_cfg = copy.deepcopy(registered_env_cfg)
        train_cfg = copy.deepcopy(registered_train_cfg)
        _configure_environment(env_cfg, gym_args.num_envs)
        # legged_gym v1 does not propagate args.seed into the environment config.
        # Freeze it explicitly so the recorded capture seed is the seed used by
        # Python, NumPy, Torch, and Isaac Gym.
        env_cfg.seed = gym_args.seed
        env, _ = task_registry.make_env(
            name=gym_args.task, args=gym_args, env_cfg=env_cfg
        )
        train_cfg.runner.resume = False
        runner, _ = task_registry.make_alg_runner(
            env=env, args=gym_args, train_cfg=train_cfg, log_root=None
        )
        runner.load(str(checkpoint), load_optimizer=False)
        runner.alg.actor_critic.eval()
        actor = copy.deepcopy(runner.alg.actor_critic.actor).to("cpu").eval()
        default_positions = env.default_dof_pos[0].detach().cpu().to(torch.float32)
        observation_offset = torch.zeros(48, dtype=torch.float32)
        observation_offset[12:24] = default_positions
        observation_scale = torch.tensor(
            observation_scale_vector(), dtype=torch.float32
        )
        module = ExportedLocomotionPolicy(
            actor,
            observation_offset,
            observation_scale,
            default_positions,
            OBSERVATION_CLIP,
            ACTION_CLIP,
            ACTION_SCALE,
        ).eval()
        scripted = torch.jit.script(module)
        policy_path = output / "policy.pt"
        scripted.save(str(policy_path))
        scripted = torch.jit.load(str(policy_path), map_location="cpu").eval()

        observations = env.get_observations()
        samples = []
        maximum_action_error = 0.0
        action_error_sum = 0.0
        action_value_count = 0
        maximum_runtime_device_action_delta = 0.0
        runtime_device_action_delta_sum = 0.0
        maximum_observation_error = 0.0
        with torch.inference_mode():
            while len(samples) < qrs_args.sample_count:
                raw = _raw_observations(env)
                runtime_actions = runner.alg.actor_critic.act_inference(
                    observations
                )
                raw_cpu = raw.detach().cpu().to(torch.float32)
                normalized_cpu = observations.detach().cpu().to(torch.float32)
                reference_actions = actor(normalized_cpu)
                exported_actions = scripted(raw_cpu)
                exported_observations = scripted.normalize_observations(raw_cpu)
                observation_error = torch.abs(
                    exported_observations
                    - observations.detach().cpu().to(torch.float32)
                )
                action_error = torch.abs(
                    exported_actions
                    - reference_actions
                )
                runtime_device_action_delta = torch.abs(
                    reference_actions
                    - runtime_actions.detach().cpu().to(torch.float32)
                )
                maximum_observation_error = max(
                    maximum_observation_error,
                    float(torch.max(observation_error).item()),
                )
                maximum_action_error = max(
                    maximum_action_error, float(torch.max(action_error).item())
                )
                action_error_sum += float(torch.sum(action_error).item())
                action_value_count += int(action_error.numel())
                maximum_runtime_device_action_delta = max(
                    maximum_runtime_device_action_delta,
                    float(torch.max(runtime_device_action_delta).item()),
                )
                runtime_device_action_delta_sum += float(
                    torch.sum(runtime_device_action_delta).item()
                )
                joint_targets = scripted.joint_targets(raw_cpu)
                for index in range(raw_cpu.shape[0]):
                    if len(samples) >= qrs_args.sample_count:
                        break
                    samples.append(
                        {
                            "sample_id": len(samples),
                            "raw_observation": raw_cpu[index].tolist(),
                            "reference_action": reference_actions[index].tolist(),
                            "reference_joint_target_rad": joint_targets[index].tolist(),
                        }
                    )
                observations, _, _, _, _ = env.step(runtime_actions.detach())

        if maximum_observation_error > MAXIMUM_OBSERVATION_ERROR:
            raise RuntimeError(
                f"E08 observation preprocessing error {maximum_observation_error} exceeds {MAXIMUM_OBSERVATION_ERROR}"
            )
        if maximum_action_error > MAXIMUM_ACTION_ERROR:
            raise RuntimeError(
                f"E08 action error {maximum_action_error} exceeds {MAXIMUM_ACTION_ERROR}"
            )

        policy_sha256 = sha256_file(policy_path)
        fixed_sample_record = {
            "schema_version": 1,
            "experiment_id": "P01-E08",
            "source_phase": qrs_args.source_phase,
            "source_seed": qrs_args.source_seed,
            "checkpoint_sha256": sha256_file(checkpoint),
            "policy_sha256": policy_sha256,
            "sample_count": len(samples),
            "samples": samples,
        }
        fixed_content = (
            json.dumps(fixed_sample_record, indent=2, sort_keys=True) + "\n"
        )
        artifact_samples = output / "fixed_samples.json"
        artifact_samples.write_text(fixed_content, encoding="utf-8")
        qrs_args.fixed_samples.parent.mkdir(parents=True, exist_ok=True)
        qrs_args.fixed_samples.write_text(fixed_content, encoding="utf-8")

        project_root = Path(__file__).resolve().parents[3]
        manifest = {
            "schema_version": 1,
            "experiment_id": "P01-E08",
            "format": "torchscript_fp32",
            "policy_file": "policy.pt",
            "policy_sha256": policy_sha256,
            "fixed_samples_file": "fixed_samples.json",
            "fixed_samples_sha256": sha256_file(artifact_samples),
            "checkpoint": str(checkpoint),
            "checkpoint_sha256": sha256_file(checkpoint),
            "project_commit": _git_head(project_root),
            "torch_version": torch.__version__,
            "source_phase": qrs_args.source_phase,
            "source_seed": qrs_args.source_seed,
            "checkpoint_selection": (
                "E15 downstream terrain candidate; not the frozen E08 selection"
                if qrs_args.e15_candidate
                else "median frozen E07 overall success rate"
            ),
            "interface": contract_record(
                env.dof_names, default_positions.tolist()
            ),
            "methods": {
                "forward": "raw observation -> clipped normalized action",
                "normalize_observations": "raw observation -> actor input",
                "joint_targets": "raw observation -> ordered joint target radians",
            },
            "training_stack_required_for_inference": False,
            "acceptance": {
                "maximum_action_error": MAXIMUM_ACTION_ERROR,
                "maximum_observation_preprocessing_error": MAXIMUM_OBSERVATION_ERROR,
                "minimum_batch1_frequency_hz": MINIMUM_BATCH1_FREQUENCY_HZ,
                "target_batch1_frequency_hz": TARGET_BATCH1_FREQUENCY_HZ,
                "maximum_batch1_p95_latency_ms": MAXIMUM_BATCH1_P95_LATENCY_MS,
                "warmup_iterations": BENCHMARK_WARMUP_ITERATIONS,
                "timed_iterations": BENCHMARK_TIMED_ITERATIONS,
                "cpu_threads": BENCHMARK_CPU_THREADS,
            },
        }
        write_json(output / "manifest.json", manifest)
        summary = {
            "execution_status": "succeeded",
            "evaluator_status": "passed",
            "paper_metrics_status": "not-evaluated",
            "samples": len(samples),
            "maximum_observation_preprocessing_error": maximum_observation_error,
            "maximum_action_error": maximum_action_error,
            "mean_action_error": action_error_sum / action_value_count,
            "maximum_runtime_device_action_delta": maximum_runtime_device_action_delta,
            "mean_runtime_device_action_delta": (
                runtime_device_action_delta_sum / action_value_count
            ),
            "policy": str(policy_path),
            "manifest": str(output / "manifest.json"),
            "fixed_samples": str(qrs_args.fixed_samples.resolve()),
        }
        write_json(output / "export-summary.json", summary)
        return summary
    finally:
        if env is not None:
            if env.viewer is not None:
                env.gym.destroy_viewer(env.viewer)
            env.gym.destroy_sim(env.sim)


def main(argv: Optional[Sequence[str]] = None) -> int:
    try:
        result = run(list(sys.argv[1:] if argv is None else argv))
    except (
        FileExistsError,
        FileNotFoundError,
        OSError,
        RuntimeError,
        ValueError,
    ) as exc:
        print(json.dumps({"status": "error", "error": str(exc)}), file=sys.stderr)
        return 1
    print(json.dumps(result, sort_keys=True))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
