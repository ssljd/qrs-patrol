"""Independent Isaac Gym Preview 4 evaluator for frozen E04 checkpoints."""

from __future__ import annotations

import argparse
from collections import deque
import copy
import json
import math
from pathlib import Path
import sys
import time
from typing import Any, Deque, Dict, List, Optional, Sequence, Tuple

from qrs_patrol.training.evaluation import (
    FAILURE_TRACE_STEPS,
    FALL_MAXIMUM_BASE_HEIGHT_M,
    FALL_MINIMUM_DURATION_S,
    FALL_MINIMUM_TILT_DEG,
    fall_duration_steps,
    prepare_output_directory,
    scenario_settings,
    sha256_file,
    summarize_episodes,
    validate_evaluation_arguments,
    write_json,
    write_jsonl,
)


def split_evaluation_arguments(argv: Sequence[str]) -> Tuple[argparse.Namespace, Sequence[str]]:
    parser = argparse.ArgumentParser(add_help=False)
    parser.add_argument("--training-log-root", required=True, type=Path)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--scenario", required=True)
    parser.add_argument("--episodes", required=True, type=int)
    known, passthrough = parser.parse_known_args(list(argv))
    return known, passthrough


def _legged_gym_arguments(argv: Sequence[str]):
    import isaacgym  # noqa: F401 - must precede torch
    import legged_gym.envs  # noqa: F401 - registers tasks
    from legged_gym.utils import get_args

    original = sys.argv
    try:
        sys.argv = [original[0], *argv]
        return get_args()
    finally:
        sys.argv = original


def _configure_environment(env_cfg, scenario: str, episodes: int, seed: int) -> Dict[str, Any]:
    settings = scenario_settings(scenario)
    env_cfg.seed = seed
    env_cfg.env.num_envs = episodes
    env_cfg.env.episode_length_s = 20.0
    env_cfg.noise.add_noise = False
    env_cfg.commands.curriculum = False
    env_cfg.domain_rand.randomize_base_mass = False
    env_cfg.domain_rand.randomize_friction = settings["randomize_friction"]
    env_cfg.domain_rand.friction_range = settings["friction_range"]
    env_cfg.domain_rand.push_robots = settings["push_robots"]
    env_cfg.domain_rand.push_interval_s = settings["push_interval_s"]
    env_cfg.domain_rand.max_push_vel_xy = settings["max_push_vel_xy"]
    env_cfg.asset.terminate_after_contacts_on = []
    env_cfg.terrain.mesh_type = settings["mesh_type"]
    env_cfg.terrain.measure_heights = False
    env_cfg.terrain.curriculum = False
    env_cfg.terrain.selected = False
    env_cfg.terrain.num_rows = 4
    env_cfg.terrain.num_cols = 5
    env_cfg.terrain.max_init_terrain_level = 3
    env_cfg.terrain.terrain_proportions = settings["terrain_proportions"]
    env_cfg.terrain.static_friction = settings["static_friction"]
    env_cfg.terrain.dynamic_friction = settings["dynamic_friction"]
    return settings


def _tensor_list(value) -> List[float]:
    return [round(float(item), 8) for item in value.detach().cpu().tolist()]


def _evaluate(env, policy, checkpoint: Path, scenario: str, seed: int) -> Tuple[Dict[str, Any], List[Dict[str, Any]], List[Dict[str, Any]]]:
    import torch
    from isaacgym import gymtorch

    observations = env.get_observations()
    rigid_body_state = gymtorch.wrap_tensor(
        env.gym.acquire_rigid_body_state_tensor(env.sim)
    ).view(env.num_envs, -1, 13)
    device = env.device
    active = torch.ones(env.num_envs, dtype=torch.bool, device=device)
    steps = torch.zeros(env.num_envs, dtype=torch.long, device=device)
    linear_error_sq = torch.zeros(env.num_envs, dtype=torch.float64, device=device)
    yaw_error_sq = torch.zeros_like(linear_error_sq)
    posture_error_deg = torch.zeros_like(linear_error_sq)
    energy_proxy = torch.zeros_like(linear_error_sq)
    foot_slip_distance = torch.zeros_like(linear_error_sq)
    contact_foot_time = torch.zeros_like(linear_error_sq)
    reward_sum = torch.zeros_like(linear_error_sq)
    fall_condition_steps = torch.zeros(env.num_envs, dtype=torch.long, device=device)
    traces: List[Deque[Dict[str, Any]]] = [deque(maxlen=FAILURE_TRACE_STEPS) for _ in range(env.num_envs)]
    episodes: List[Dict[str, Any]] = []
    failures: List[Dict[str, Any]] = []
    dt = float(env.dt)
    required_fall_steps = fall_duration_steps(dt)
    global_step = 0
    started = time.monotonic()

    with torch.inference_mode():
        while bool(torch.any(active)):
            global_step += 1
            step_commands = env.commands[:, :3].clone()
            actions = policy(observations.detach())
            observations, _, rewards, dones, infos = env.step(actions.detach())
            env.gym.refresh_rigid_body_state_tensor(env.sim)
            mask = active
            count = mask.to(torch.float64)
            steps += mask.to(torch.long)

            linear_delta = step_commands[:, :2] - env.base_lin_vel[:, :2]
            yaw_delta = step_commands[:, 2] - env.base_ang_vel[:, 2]
            gravity_norm = torch.linalg.norm(env.projected_gravity, dim=1).clamp_min(1e-9)
            tilt = torch.acos(torch.clamp(-env.projected_gravity[:, 2] / gravity_norm, -1.0, 1.0)) * (180.0 / math.pi)
            base_height = env.root_states[:, 2] - env.env_origins[:, 2]
            fall_condition = (
                (base_height < FALL_MAXIMUM_BASE_HEIGHT_M)
                & (tilt > FALL_MINIMUM_TILT_DEG)
                & active
            )
            fall_condition_steps = torch.where(
                fall_condition,
                fall_condition_steps + 1,
                torch.zeros_like(fall_condition_steps),
            )
            fall_detected = fall_condition_steps >= required_fall_steps
            mechanical_power = torch.sum(torch.abs(env.torques * env.dof_vel), dim=1)
            foot_contacts = env.contact_forces[:, env.feet_indices, 2] > 1.0
            foot_xy_speed = torch.linalg.norm(rigid_body_state[:, env.feet_indices, 7:9], dim=2)

            linear_error_sq += torch.sum(linear_delta.square(), dim=1).to(torch.float64) * count
            yaw_error_sq += yaw_delta.square().to(torch.float64) * count
            posture_error_deg += tilt.to(torch.float64) * count
            energy_proxy += mechanical_power.to(torch.float64) * dt * count
            foot_slip_distance += torch.sum(foot_xy_speed * foot_contacts, dim=1).to(torch.float64) * dt * count
            contact_foot_time += torch.sum(foot_contacts, dim=1).to(torch.float64) * dt * count
            reward_sum += rewards.to(torch.float64) * count

            base_contact_force = torch.linalg.norm(env.contact_forces[:, 0, :], dim=1)
            for env_id in active.nonzero(as_tuple=False).flatten().cpu().tolist():
                traces[env_id].append(
                    {
                        "step": int(steps[env_id].item()),
                        "command": _tensor_list(step_commands[env_id]),
                        "base_linear_velocity": _tensor_list(env.base_lin_vel[env_id]),
                        "base_angular_velocity": _tensor_list(env.base_ang_vel[env_id]),
                        "projected_gravity": _tensor_list(env.projected_gravity[env_id]),
                        "base_height_m": round(float(base_height[env_id].item()), 8),
                        "body_tilt_deg": round(float(tilt[env_id].item()), 8),
                        "fall_condition_consecutive_steps": int(fall_condition_steps[env_id].item()),
                        "action": _tensor_list(actions[env_id]),
                        "torque": _tensor_list(env.torques[env_id]),
                        "base_contact_force_n": round(float(base_contact_force[env_id].item()), 8),
                    }
                )

            completed = (fall_detected | ((dones > 0) & env.time_out_buf)) & active
            timeouts = infos.get("time_outs", env.time_out_buf)
            for env_id in completed.nonzero(as_tuple=False).flatten().cpu().tolist():
                episode_steps = int(steps[env_id].item())
                fall = bool(fall_detected[env_id].item())
                timeout = bool(timeouts[env_id].item()) and not fall
                contact_time = float(contact_foot_time[env_id].item())
                record = {
                    "episode_id": env_id,
                    "termination": "timeout" if timeout else "combined_fall_condition",
                    "success": timeout,
                    "fall": fall,
                    "steps": episode_steps,
                    "episode_duration_s": round(episode_steps * dt, 8),
                    "linear_velocity_tracking_rmse_mps": round(math.sqrt(float(linear_error_sq[env_id].item()) / (episode_steps * 2)), 8),
                    "yaw_velocity_tracking_rmse_rad_s": round(math.sqrt(float(yaw_error_sq[env_id].item()) / episode_steps), 8),
                    "mean_posture_error_deg": round(float(posture_error_deg[env_id].item()) / episode_steps, 8),
                    "energy_proxy_j": round(float(energy_proxy[env_id].item()), 8),
                    "foot_slip_distance_m": round(float(foot_slip_distance[env_id].item()), 8),
                    "mean_contact_foot_slip_speed_mps": round(float(foot_slip_distance[env_id].item()) / contact_time, 8) if contact_time else 0.0,
                    "reward_sum": round(float(reward_sum[env_id].item()), 8),
                }
                episodes.append(record)
                if fall:
                    failures.append({"episode": record, "terminal_trace": list(traces[env_id])})
                active[env_id] = False

            if global_step > env.max_episode_length + 5:
                raise RuntimeError("evaluation exceeded the bounded episode horizon")

    episodes.sort(key=lambda item: item["episode_id"])
    failures.sort(key=lambda item: item["episode"]["episode_id"])
    aggregate = summarize_episodes(episodes)
    aggregate.update(
        {
            "status": "passed",
            "scenario": scenario,
            "evaluation_seed": seed,
            "checkpoint": str(checkpoint.resolve()),
            "checkpoint_sha256": sha256_file(checkpoint),
            "simulation_dt_s": dt,
            "wall_time_s": round(time.monotonic() - started, 6),
            "training_updates": False,
            "optimizer_state_loaded": False,
        }
    )
    return aggregate, episodes, failures


def run(argv: Sequence[str]) -> Dict[str, Any]:
    import isaacgym  # noqa: F401 - must precede torch
    import legged_gym.envs  # noqa: F401 - registers tasks
    from legged_gym.utils import task_registry

    qrs_args, passthrough = split_evaluation_arguments(argv)
    gym_args = _legged_gym_arguments(passthrough)
    validate_evaluation_arguments(
        gym_args.task,
        qrs_args.scenario,
        qrs_args.episodes,
        gym_args.num_envs,
        gym_args.seed,
        gym_args.checkpoint,
        gym_args.headless,
    )
    if gym_args.load_run is None:
        raise ValueError("E05 requires --load_run")
    training_root = qrs_args.training_log_root.resolve()
    checkpoint = training_root / gym_args.load_run / f"model_{gym_args.checkpoint}.pt"
    if not checkpoint.is_file():
        raise FileNotFoundError("checkpoint does not exist: " + str(checkpoint))
    output = prepare_output_directory(qrs_args.output)

    registered_env_cfg, registered_train_cfg = task_registry.get_cfgs(name=gym_args.task)
    env_cfg = copy.deepcopy(registered_env_cfg)
    train_cfg = copy.deepcopy(registered_train_cfg)
    settings = _configure_environment(env_cfg, qrs_args.scenario, qrs_args.episodes, gym_args.seed)
    protocol = {
        "task": gym_args.task,
        "scenario": qrs_args.scenario,
        "episodes": qrs_args.episodes,
        "num_envs": gym_args.num_envs,
        "evaluation_seed": gym_args.seed,
        "checkpoint": str(checkpoint),
        "checkpoint_sha256": sha256_file(checkpoint),
        "episode_length_s": env_cfg.env.episode_length_s,
        "failure_trace_steps": FAILURE_TRACE_STEPS,
        "fall_definition": {
            "maximum_base_height_m": FALL_MAXIMUM_BASE_HEIGHT_M,
            "minimum_body_tilt_deg": FALL_MINIMUM_TILT_DEG,
            "minimum_duration_s": FALL_MINIMUM_DURATION_S,
            "minimum_duration_steps": fall_duration_steps(
                float(env_cfg.control.decimation * env_cfg.sim.dt)
            ),
        },
        "scenario_settings": settings,
        "command_ranges": {
            "linear_x_mps": list(env_cfg.commands.ranges.lin_vel_x),
            "linear_y_mps": list(env_cfg.commands.ranges.lin_vel_y),
            "yaw_rad_s": list(env_cfg.commands.ranges.ang_vel_yaw),
        },
        "training_updates": False,
        "optimizer_state_loaded": False,
        "height_observations_added": False,
    }
    write_json(output / "protocol.json", protocol)

    env = None
    try:
        env, _ = task_registry.make_env(name=gym_args.task, args=gym_args, env_cfg=env_cfg)
        train_cfg.runner.resume = False
        runner, _ = task_registry.make_alg_runner(
            env=env,
            args=gym_args,
            train_cfg=train_cfg,
            log_root=None,
        )
        runner.load(str(checkpoint), load_optimizer=False)
        policy = runner.get_inference_policy(device=env.device)
        summary, episodes, failures = _evaluate(
            env, policy, checkpoint, qrs_args.scenario, gym_args.seed
        )
        write_json(output / "summary.json", summary)
        write_jsonl(output / "episodes.jsonl", episodes)
        write_jsonl(output / "failures.jsonl", failures)
        return summary
    finally:
        if env is not None:
            if env.viewer is not None:
                env.gym.destroy_viewer(env.viewer)
            env.gym.destroy_sim(env.sim)


def main(argv: Optional[Sequence[str]] = None) -> int:
    try:
        result = run(list(sys.argv[1:] if argv is None else argv))
    except (FileExistsError, FileNotFoundError, OSError, RuntimeError, ValueError) as exc:
        print(json.dumps({"status": "error", "error": str(exc)}), file=sys.stderr)
        return 1
    print(json.dumps(result, sort_keys=True))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
