"""P01 E09 ROS/Gazebo runtime probe and deterministic stability checks."""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import sys
import time
from typing import Any, Dict, Iterable, List, Mapping, Optional, Sequence, Tuple


def quaternion_to_roll_pitch(
    x: float, y: float, z: float, w: float
) -> Tuple[float, float]:
    sin_roll_cos_pitch = 2.0 * (w * x + y * z)
    cos_roll_cos_pitch = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sin_roll_cos_pitch, cos_roll_cos_pitch)
    sin_pitch = 2.0 * (w * y - z * x)
    pitch = (
        math.copysign(math.pi / 2.0, sin_pitch)
        if abs(sin_pitch) >= 1.0
        else math.asin(sin_pitch)
    )
    return roll, pitch


def summarize_samples(
    samples: Sequence[Mapping[str, float]],
    wall_seconds: float,
    simulation_seconds: float,
    thresholds: Mapping[str, float],
) -> Dict[str, Any]:
    if len(samples) < 2:
        raise ValueError("E09 stability summary requires at least two samples")
    if wall_seconds <= 0.0 or simulation_seconds <= 0.0:
        raise ValueError("E09 wall and simulation durations must be positive")
    numeric_values: Iterable[float] = (
        value for sample in samples for value in sample.values()
    )
    finite = all(math.isfinite(float(value)) for value in numeric_values)
    first, last = samples[0], samples[-1]
    xy_drift = math.hypot(last["x"] - first["x"], last["y"] - first["y"])
    heights = [float(sample["z"]) for sample in samples]
    maximum_roll = max(abs(float(sample["roll"])) for sample in samples)
    maximum_pitch = max(abs(float(sample["pitch"])) for sample in samples)
    real_time_factor = simulation_seconds / wall_seconds
    metrics = {
        "sample_count": len(samples),
        "wall_seconds": wall_seconds,
        "simulation_seconds": simulation_seconds,
        "real_time_factor": real_time_factor,
        "minimum_base_height_m": min(heights),
        "maximum_base_height_m": max(heights),
        "base_height_span_m": max(heights) - min(heights),
        "xy_drift_m": xy_drift,
        "maximum_absolute_roll_rad": maximum_roll,
        "maximum_absolute_pitch_rad": maximum_pitch,
        "maximum_linear_speed_mps": max(
            float(sample["linear_speed"]) for sample in samples
        ),
        "maximum_angular_speed_radps": max(
            float(sample["angular_speed"]) for sample in samples
        ),
        "all_values_finite": finite,
    }
    checks = {
        "values_finite": finite,
        "real_time_factor": real_time_factor >= thresholds["minimum_real_time_factor"],
        "minimum_base_height": min(heights) >= thresholds["minimum_base_height_m"],
        "maximum_base_height": max(heights) <= thresholds["maximum_base_height_m"],
        "xy_drift": xy_drift <= thresholds["maximum_xy_drift_m"],
        "base_height_span": metrics["base_height_span_m"]
        <= thresholds["maximum_z_span_m"],
        "roll": maximum_roll <= thresholds["maximum_absolute_roll_rad"],
        "pitch": maximum_pitch <= thresholds["maximum_absolute_pitch_rad"],
    }
    return {"metrics": metrics, "checks": checks}


def _wait_for_required_topics(
    required_topics: Sequence[str], timeout: float
) -> Dict[str, str]:
    import rospy
    from rosgraph_msgs.msg import Clock
    from sensor_msgs.msg import Image, Imu, JointState, LaserScan

    message_types = {
        "/clock": Clock,
        "/qrs_anymal/joint_states": JointState,
        "/qrs_anymal/imu/data": Imu,
        "/qrs_anymal/scan": LaserScan,
        "/qrs_anymal/front_camera/rgb/image_raw": Image,
        "/qrs_anymal/front_camera/depth/image_raw": Image,
    }
    received: Dict[str, str] = {}
    for topic in required_topics:
        message_type = message_types.get(topic)
        if message_type is None:
            raise ValueError("E09 has no probe message type for required topic: " + topic)
        message = rospy.wait_for_message(topic, message_type, timeout=timeout)
        received[topic] = message._type
    return received


def run(config_path: Path, output_path: Path) -> Dict[str, Any]:
    if output_path.exists():
        raise FileExistsError("E09 output already exists: " + str(output_path))
    config = json.loads(config_path.read_text(encoding="utf-8"))

    import rosnode
    import rospy
    from controller_manager_msgs.srv import ListControllers
    from gazebo_msgs.srv import GetModelState

    rospy.init_node("qrs_e09_preflight_probe", anonymous=True)
    if not bool(rospy.get_param("/use_sim_time", False)):
        raise RuntimeError("E09 requires /use_sim_time=true")
    model_service = "/gazebo/get_model_state"
    controller_service = "/qrs_anymal/controller_manager/list_controllers"
    rospy.wait_for_service(model_service, timeout=30.0)
    rospy.wait_for_service(controller_service, timeout=30.0)
    get_model_state = rospy.ServiceProxy(model_service, GetModelState)
    list_controllers = rospy.ServiceProxy(controller_service, ListControllers)

    messages = _wait_for_required_topics(config["required_topics"], timeout=30.0)
    nodes = sorted(rosnode.get_node_names())
    controllers = {
        item.name: item.state for item in list_controllers().controller
    }
    time.sleep(float(config["settle_seconds"]))

    samples: List[Dict[str, float]] = []
    period = float(config["sample_period_seconds"])
    duration = float(config["sample_seconds"])
    wall_started = time.monotonic()
    simulation_started = rospy.Time.now().to_sec()
    while time.monotonic() - wall_started < duration:
        state = get_model_state(config["robot_model"], "world")
        if not state.success:
            raise RuntimeError("E09 get_model_state failed: " + state.status_message)
        pose, twist = state.pose, state.twist
        roll, pitch = quaternion_to_roll_pitch(
            pose.orientation.x,
            pose.orientation.y,
            pose.orientation.z,
            pose.orientation.w,
        )
        samples.append(
            {
                "x": pose.position.x,
                "y": pose.position.y,
                "z": pose.position.z,
                "roll": roll,
                "pitch": pitch,
                "linear_speed": math.sqrt(
                    twist.linear.x ** 2 + twist.linear.y ** 2 + twist.linear.z ** 2
                ),
                "angular_speed": math.sqrt(
                    twist.angular.x ** 2 + twist.angular.y ** 2 + twist.angular.z ** 2
                ),
            }
        )
        time.sleep(period)
    wall_seconds = time.monotonic() - wall_started
    simulation_seconds = rospy.Time.now().to_sec() - simulation_started
    summary = summarize_samples(
        samples, wall_seconds, simulation_seconds, config["thresholds"]
    )

    required_nodes = set(config["required_nodes"])
    required_controllers = set(config["required_controllers"])
    integration_checks = {
        "use_sim_time": bool(rospy.get_param("/use_sim_time", False)),
        "required_nodes": required_nodes.issubset(nodes),
        "required_topics_received": set(messages) == set(config["required_topics"]),
        "required_controllers_running": all(
            controllers.get(name) == "running" for name in required_controllers
        ),
    }
    all_checks = {**integration_checks, **summary["checks"]}
    report: Dict[str, Any] = {
        "experiment_id": config["experiment_id"],
        "execution_status": "succeeded",
        "evaluator_status": "passed" if all(all_checks.values()) else "failed",
        "robot_model": config["robot_model"],
        "robot_description_variant": config.get("robot_description_variant", "unspecified"),
        "nodes": nodes,
        "topics_received": messages,
        "controllers": controllers,
        "metrics": summary["metrics"],
        "acceptance": all_checks,
        "thresholds": config["thresholds"],
    }
    output_path.parent.mkdir(parents=True, exist_ok=True)
    output_path.write_text(
        json.dumps(report, indent=2, sort_keys=True) + "\n", encoding="utf-8"
    )
    return report


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--config", required=True, type=Path)
    parser.add_argument("--output", required=True, type=Path)
    args = parser.parse_args(argv)
    try:
        report = run(args.config, args.output)
    except (FileExistsError, OSError, RuntimeError, ValueError) as exc:
        print(json.dumps({"status": "error", "error": str(exc)}), file=sys.stderr)
        return 1
    print(json.dumps(report, sort_keys=True))
    return 0 if report["evaluator_status"] == "passed" else 1


if __name__ == "__main__":
    raise SystemExit(main())
