#!/usr/bin/env python3
"""Independent Gazebo ground-truth probe for one E15 acceptance scenario."""

import argparse
import json
import math
from pathlib import Path
import sys
import threading
import time

from gazebo_msgs.msg import ModelStates
from geometry_msgs.msg import Twist
import rospy
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray, String

from qrs_patrol.locomotion_integration import ordered_joint_state


COMMANDS = {
    "suspended": (0.10, 0.0, 0.0),
    "stand": (0.0, 0.0, 0.0),
    "forward": (0.12, 0.0, 0.0),
    "reverse": (-0.08, 0.0, 0.0),
    "lateral": (0.0, 0.10, 0.0),
    "yaw": (0.0, 0.0, 0.35),
}


def yaw_from_quaternion(quaternion):
    x, y, z, w = quaternion
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def tilt_from_quaternion(quaternion):
    x, y, z, w = quaternion
    norm = math.sqrt(x * x + y * y + z * z + w * w)
    if norm < 1.0e-9:
        return float("inf")
    x, y = x / norm, y / norm
    upright_cosine = max(-1.0, min(1.0, 1.0 - 2.0 * (x * x + y * y)))
    return math.acos(upright_cosine)


def wrapped_angle(value):
    return math.atan2(math.sin(value), math.cos(value))


class Probe:
    def __init__(self, scenario, config):
        self.scenario = scenario
        self.config = config
        self.lock = threading.RLock()
        self.pose = None
        self.status = None
        self.positions = None
        self.targets = None
        self.maximum_joint_velocity = 0.0
        self.minimum_estimated_base_height = float("inf")
        self.samples = []
        self.target_errors = []
        self.frequencies = []
        self.latencies = []
        self.safe_stop_seen = False
        self.safety_reasons = set()
        self.command_publisher = rospy.Publisher("/p01/cmd_vel_nav", Twist, queue_size=1)
        rospy.Subscriber("/gazebo/model_states", ModelStates, self.model_callback, queue_size=1)
        rospy.Subscriber("/p01/locomotion/status", String, self.status_callback, queue_size=10)
        rospy.Subscriber("/qrs_anymal/joint_states", JointState, self.joint_callback, queue_size=10)
        rospy.Subscriber(
            "/p01/locomotion/joint_targets", Float64MultiArray, self.target_callback, queue_size=10
        )

    def model_callback(self, message):
        try:
            index = message.name.index("qrs_anymal")
        except ValueError:
            return
        pose = message.pose[index]
        with self.lock:
            self.pose = (
                float(pose.position.x),
                float(pose.position.y),
                float(pose.position.z),
                float(pose.orientation.x),
                float(pose.orientation.y),
                float(pose.orientation.z),
                float(pose.orientation.w),
            )

    def status_callback(self, message):
        try:
            status = json.loads(message.data)
        except (TypeError, ValueError):
            return
        with self.lock:
            self.status = status
            if bool(status.get("safe_stop", False)):
                self.safe_stop_seen = True
            reason = str(status.get("safety_reason", ""))
            if reason:
                self.safety_reasons.add(reason)
            estimated_height = status.get("estimated_base_height_m")
            if estimated_height is not None:
                self.minimum_estimated_base_height = min(
                    self.minimum_estimated_base_height, float(estimated_height)
                )
            if int(status.get("inference_count", 0)) >= 20:
                frequency = float(status.get("policy_frequency_hz", 0.0))
                if frequency > 0.0:
                    self.frequencies.append(frequency)
                self.latencies.append(float(status.get("policy_latency_p95_ms", 0.0)))

    def joint_callback(self, message):
        try:
            positions, velocities = ordered_joint_state(
                message.name, message.position, message.velocity
            )
        except ValueError:
            return
        with self.lock:
            self.positions = positions
            self.maximum_joint_velocity = max(
                self.maximum_joint_velocity,
                max(abs(value) for value in velocities),
            )

    def target_callback(self, message):
        if len(message.data) != 12:
            return
        with self.lock:
            self.targets = tuple(float(value) for value in message.data)
            if self.positions is not None:
                self.target_errors.append(
                    sum(abs(target - position) for target, position in zip(self.targets, self.positions)) / 12.0
                )

    def ready(self):
        with self.lock:
            if self.pose is None or self.positions is None or self.status is None:
                return False
            status = self.status
            if not bool(status.get("enabled", False)) or bool(status.get("safe_stop", True)):
                return False
            if int(status.get("inference_count", 0)) < 20:
                return False
            return self.scenario == "suspended" or int(status.get("contact_feet", 0)) >= 1

    def wait_until_ready(self, wall_timeout=60.0):
        deadline = time.monotonic() + wall_timeout
        while not rospy.is_shutdown() and time.monotonic() < deadline:
            if self.ready():
                return
            time.sleep(0.05)
        raise RuntimeError("E15 probe timed out waiting for enabled policy, state, and contacts")

    def publish_command(self, values):
        message = Twist()
        message.linear.x, message.linear.y, message.angular.z = values
        self.command_publisher.publish(message)

    def snapshot(self):
        with self.lock:
            if self.pose is None or self.status is None:
                raise RuntimeError("E15 probe state disappeared")
            pose = self.pose
            status = dict(self.status)
        quaternion = pose[3:7]
        sample = {
            "simulation_time": rospy.get_time(),
            "position": list(pose[:3]),
            "yaw": yaw_from_quaternion(quaternion),
            "tilt": tilt_from_quaternion(quaternion),
            "contact_feet": int(status.get("contact_feet", 0)),
            "enabled": bool(status.get("enabled", False)),
            "safe_stop": bool(status.get("safe_stop", False)),
        }
        self.samples.append(sample)
        return sample

    def run(self):
        self.wait_until_ready()
        settle_start = rospy.get_time()
        while not rospy.is_shutdown() and rospy.get_time() - settle_start < 1.0:
            self.publish_command((0.0, 0.0, 0.0))
            time.sleep(0.05)
        initial = self.snapshot()
        acceptance = self.config["acceptance"]
        duration = (
            float(acceptance["standing_duration_seconds"])
            if self.scenario == "stand"
            else float(acceptance["motion_command_duration_seconds"])
        )
        command = COMMANDS[self.scenario]
        start_simulation_time = rospy.get_time()
        wall_deadline = time.monotonic() + max(30.0, duration * 4.0)
        while not rospy.is_shutdown() and rospy.get_time() - start_simulation_time < duration:
            if time.monotonic() > wall_deadline:
                raise RuntimeError("Gazebo simulation time stopped during E15 probe")
            self.publish_command(command)
            self.snapshot()
            time.sleep(0.05)
        final = self.snapshot()
        self.publish_command((0.0, 0.0, 0.0))

        dx = final["position"][0] - initial["position"][0]
        dy = final["position"][1] - initial["position"][1]
        heading = initial["yaw"]
        local_dx = math.cos(heading) * dx + math.sin(heading) * dy
        local_dy = -math.sin(heading) * dx + math.cos(heading) * dy
        maximum_xy_drift = max(
            math.hypot(sample["position"][0] - initial["position"][0], sample["position"][1] - initial["position"][1])
            for sample in self.samples
        )
        lower = tuple(float(value) for value in self.config["safety"]["joint_lower_rad"])
        upper = tuple(float(value) for value in self.config["safety"]["joint_upper_rad"])
        with self.lock:
            targets = self.targets
            status = dict(self.status or {})
        targets_within_limits = targets is not None and all(
            low <= value <= high for value, low, high in zip(targets, lower, upper)
        )
        return {
            "schema_version": 1,
            "experiment_id": "P01-E15-M0",
            "scenario": self.scenario,
            "command": list(command),
            "duration_seconds": duration,
            "sample_count": len(self.samples),
            "initial_pose": initial,
            "final_pose": final,
            "local_displacement_x_m": local_dx,
            "local_displacement_y_m": local_dy,
            "yaw_change_rad": wrapped_angle(final["yaw"] - initial["yaw"]),
            "maximum_xy_drift_m": maximum_xy_drift,
            "maximum_tilt_rad": max(sample["tilt"] for sample in self.samples),
            "minimum_contact_feet": min(sample["contact_feet"] for sample in self.samples),
            "minimum_policy_frequency_hz": min(self.frequencies) if self.frequencies else 0.0,
            "steady_state_policy_frequency_hz": float(
                status.get("policy_frequency_hz", 0.0)
            ),
            "maximum_policy_p95_latency_ms": max(self.latencies) if self.latencies else float("inf"),
            "mean_joint_target_error_rad": (
                sum(self.target_errors) / len(self.target_errors) if self.target_errors else float("inf")
            ),
            "maximum_joint_velocity_radps": self.maximum_joint_velocity,
            "minimum_estimated_base_height_m": (
                self.minimum_estimated_base_height
                if math.isfinite(self.minimum_estimated_base_height)
                else None
            ),
            "joint_targets_within_limits": targets_within_limits,
            "safe_stop_seen": self.safe_stop_seen,
            "safety_reason": ",".join(sorted(self.safety_reasons)),
            "final_status": status,
        }


def main():
    parser = argparse.ArgumentParser(description="Run one independent E15 Gazebo probe")
    parser.add_argument("--scenario", choices=sorted(COMMANDS), required=True)
    parser.add_argument("--config", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    arguments = parser.parse_args(rospy.myargv(argv=sys.argv)[1:])
    if arguments.output.exists():
        parser.error("refusing to overwrite E15 probe output: " + str(arguments.output))
    import yaml

    config = yaml.safe_load(arguments.config.read_text(encoding="utf-8"))
    rospy.init_node("e15_locomotion_probe_" + arguments.scenario)
    try:
        result = Probe(arguments.scenario, config).run()
        arguments.output.write_text(
            json.dumps(result, indent=2, sort_keys=True) + "\n", encoding="utf-8"
        )
        rospy.loginfo("E15 %s probe complete: %s", arguments.scenario, arguments.output)
        return 0
    except (RuntimeError, ValueError, FileNotFoundError) as exc:
        rospy.logerr("E15 probe failed: %s", exc)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
