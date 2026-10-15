#!/usr/bin/env python3
"""Independent ground-truth probe for one frozen E15 terrain scenario."""

import argparse
import json
import math
from pathlib import Path
import sys
import threading
import time

from gazebo_msgs.msg import LinkStates, ModelStates
from geometry_msgs.msg import Twist
import rospy
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray, String

from qrs_patrol.locomotion_integration import JOINT_NAMES, ordered_joint_state
from qrs_patrol.terrain_validation import TERRAIN_SCENARIOS, load_terrain_protocol


FOOT_LINKS = tuple("qrs_anymal::{}_FOOT".format(prefix) for prefix in ("LF", "LH", "RF", "RH"))


def yaw_from_quaternion(values):
    x, y, z, w = values
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def tilt_from_quaternion(values):
    x, y, z, w = values
    norm = math.sqrt(x * x + y * y + z * z + w * w)
    if norm < 1.0e-9:
        return float("inf")
    x, y = x / norm, y / norm
    return math.acos(max(-1.0, min(1.0, 1.0 - 2.0 * (x * x + y * y))))


def wrapped_angle(value):
    return math.atan2(math.sin(value), math.cos(value))


class TerrainProbe:
    def __init__(self, scenario, protocol):
        self.scenario = scenario
        self.protocol = protocol
        self.lock = threading.RLock()
        self.pose = None
        self.foot_heights = None
        self.initial_foot_heights = None
        self.maximum_foot_lift = 0.0
        self.status = None
        self.joint_state_received = False
        self.maximum_joint_velocity = 0.0
        self.maximum_joint_velocities = {name: 0.0 for name in JOINT_NAMES}
        self.minimum_estimated_base_height = float("inf")
        self.safe_stop_seen = False
        self.safety_reasons = set()
        self.latencies = []
        self.samples = []
        self.record_observations = False
        self.estimated_velocities = []
        self.publisher = rospy.Publisher("/p01/cmd_vel_nav", Twist, queue_size=1)
        rospy.Subscriber("/gazebo/model_states", ModelStates, self.model_callback, queue_size=1)
        rospy.Subscriber("/gazebo/link_states", LinkStates, self.link_callback, queue_size=1)
        rospy.Subscriber("/p01/locomotion/status", String, self.status_callback, queue_size=10)
        rospy.Subscriber(
            "/p01/locomotion/raw_observation",
            Float64MultiArray,
            self.observation_callback,
            queue_size=10,
        )
        rospy.Subscriber("/qrs_anymal/joint_states", JointState, self.joint_callback, queue_size=10)

    def model_callback(self, message):
        try:
            index = message.name.index("qrs_anymal")
        except ValueError:
            return
        pose = message.pose[index]
        with self.lock:
            self.pose = (
                float(pose.position.x), float(pose.position.y), float(pose.position.z),
                float(pose.orientation.x), float(pose.orientation.y),
                float(pose.orientation.z), float(pose.orientation.w),
            )

    def status_callback(self, message):
        try:
            status = json.loads(message.data)
        except (TypeError, ValueError):
            return
        with self.lock:
            self.status = status
            self.safe_stop_seen = self.safe_stop_seen or bool(status.get("safe_stop", False))
            reason = str(status.get("safety_reason", ""))
            if reason:
                self.safety_reasons.add(reason)
            estimated_height = status.get("estimated_base_height_m")
            if estimated_height is not None:
                self.minimum_estimated_base_height = min(
                    self.minimum_estimated_base_height, float(estimated_height)
                )
            if int(status.get("inference_count", 0)) >= 20:
                self.latencies.append(float(status.get("policy_latency_p95_ms", 0.0)))

    def link_callback(self, message):
        try:
            heights = tuple(float(message.pose[message.name.index(name)].position.z) for name in FOOT_LINKS)
        except ValueError:
            return
        with self.lock:
            self.foot_heights = heights

    def observation_callback(self, message):
        if len(message.data) < 3:
            return
        with self.lock:
            if self.record_observations:
                self.estimated_velocities.append(tuple(float(value) for value in message.data[:3]))

    def joint_callback(self, message):
        try:
            _, velocities = ordered_joint_state(message.name, message.position, message.velocity)
        except ValueError:
            return
        with self.lock:
            self.joint_state_received = True
            self.maximum_joint_velocity = max(
                self.maximum_joint_velocity, max(abs(value) for value in velocities)
            )
            for name, velocity in zip(JOINT_NAMES, velocities):
                self.maximum_joint_velocities[name] = max(
                    self.maximum_joint_velocities[name], abs(velocity)
                )

    def ready(self):
        with self.lock:
            return (
                self.pose is not None
                and self.foot_heights is not None
                and self.joint_state_received
                and self.status is not None
                and bool(self.status.get("enabled", False))
                and not bool(self.status.get("safe_stop", True))
                and int(self.status.get("inference_count", 0)) >= 20
                and int(self.status.get("contact_feet", 0)) >= 1
            )

    def wait_ready(self):
        deadline = time.monotonic() + 75.0
        while not rospy.is_shutdown() and time.monotonic() < deadline:
            if self.ready():
                return
            time.sleep(0.05)
        raise RuntimeError("terrain probe timed out waiting for stable policy state")

    def publish(self, values):
        message = Twist()
        message.linear.x, message.linear.y, message.angular.z = values
        self.publisher.publish(message)

    def snapshot(self):
        with self.lock:
            if self.pose is None or self.status is None:
                raise RuntimeError("terrain probe state disappeared")
            pose = self.pose
            status = dict(self.status)
            foot_heights = tuple(self.foot_heights or ())
            if self.initial_foot_heights is not None and len(foot_heights) == len(FOOT_LINKS):
                self.maximum_foot_lift = max(
                    self.maximum_foot_lift,
                    max(
                        height - baseline
                        for height, baseline in zip(foot_heights, self.initial_foot_heights)
                    ),
                )
        quaternion = pose[3:7]
        sample = {
            "simulation_time": rospy.get_time(),
            "position": list(pose[:3]),
            "yaw": yaw_from_quaternion(quaternion),
            "tilt": tilt_from_quaternion(quaternion),
            "contact_feet": int(status.get("contact_feet", 0)),
        }
        self.samples.append(sample)
        return sample

    def terrain_elevation_gain(self, initial, local_dx):
        """Return traversed ground rise from the frozen, independently audited geometry."""
        specification = self.protocol["scenarios"][self.scenario]
        if self.scenario == "slope":
            return local_dx * math.tan(math.radians(float(specification["slope_degrees"])))
        if self.scenario == "stairs":
            start = float(specification["first_step_start_x_m"])
            depth = float(specification["step_depth_m"])
            step_height = float(specification["step_height_m"])
            count = int(specification["step_count"])

            def elevation(x_position):
                if x_position < start:
                    return 0.0
                index = min(count, int((x_position - start) / depth) + 1)
                return index * step_height

            initial_elevation = elevation(initial["position"][0])
            return max(elevation(sample["position"][0]) for sample in self.samples) - initial_elevation
        return 0.0

    def run(self):
        self.wait_ready()
        settle_start = rospy.get_time()
        while not rospy.is_shutdown() and rospy.get_time() - settle_start < 1.0:
            self.publish((0.0, 0.0, 0.0))
            time.sleep(0.05)
        initial = self.snapshot()
        with self.lock:
            self.initial_foot_heights = tuple(self.foot_heights or ())
            self.maximum_joint_velocity = 0.0
            self.maximum_joint_velocities = {name: 0.0 for name in JOINT_NAMES}
        specification = self.protocol["scenarios"][self.scenario]
        command = tuple(float(value) for value in specification["command"])
        duration = float(specification["duration_seconds"])
        started = rospy.get_time()
        with self.lock:
            self.record_observations = True
        deadline = time.monotonic() + max(45.0, duration * 5.0)
        while not rospy.is_shutdown() and rospy.get_time() - started < duration:
            if time.monotonic() > deadline:
                raise RuntimeError("Gazebo simulation time stopped during terrain probe")
            self.publish(command)
            self.snapshot()
            time.sleep(0.05)
        final = self.snapshot()
        with self.lock:
            self.record_observations = False
        self.publish((0.0, 0.0, 0.0))

        dx = final["position"][0] - initial["position"][0]
        dy = final["position"][1] - initial["position"][1]
        heading = initial["yaw"]
        local_dx = math.cos(heading) * dx + math.sin(heading) * dy
        local_dy = -math.sin(heading) * dx + math.cos(heading) * dy
        terrain_elevation_gain = self.terrain_elevation_gain(initial, local_dx)
        elapsed = max(1.0e-9, final["simulation_time"] - initial["simulation_time"])
        with self.lock:
            status = dict(self.status or {})
            estimated_velocities = tuple(self.estimated_velocities)
            maximum_joint_velocities = dict(self.maximum_joint_velocities)
        if estimated_velocities:
            mean_estimated_velocity = [
                sum(values[index] for values in estimated_velocities)
                / len(estimated_velocities)
                for index in range(3)
            ]
            velocity_error_x = mean_estimated_velocity[0] - local_dx / elapsed
        else:
            mean_estimated_velocity = None
            velocity_error_x = None
        return {
            "schema_version": 1,
            "experiment_id": self.protocol["experiment_id"],
            "scenario": self.scenario,
            "command": list(command),
            "duration_seconds": duration,
            "sample_count": len(self.samples),
            "initial_pose": initial,
            "final_pose": final,
            "local_displacement_x_m": local_dx,
            "local_displacement_y_m": local_dy,
            "ground_truth_mean_velocity_x_mps": local_dx / elapsed,
            "estimated_mean_velocity_xyz_mps": mean_estimated_velocity,
            "velocity_estimation_error_x_mps": velocity_error_x,
            "yaw_change_rad": wrapped_angle(final["yaw"] - initial["yaw"]),
            "height_gain_m": final["position"][2] - initial["position"][2],
            "maximum_height_gain_m": max(
                sample["position"][2] - initial["position"][2] for sample in self.samples
            ),
            "terrain_elevation_gain_m": terrain_elevation_gain,
            "initial_foot_heights_m": list(self.initial_foot_heights),
            "maximum_foot_lift_m": self.maximum_foot_lift,
            "maximum_tilt_rad": max(sample["tilt"] for sample in self.samples),
            "minimum_contact_feet": min(sample["contact_feet"] for sample in self.samples),
            "maximum_joint_velocity_radps": self.maximum_joint_velocity,
            "minimum_estimated_base_height_m": (
                self.minimum_estimated_base_height
                if math.isfinite(self.minimum_estimated_base_height)
                else None
            ),
            "maximum_joint_velocity_by_name_radps": dict(
                maximum_joint_velocities
            ),
            "steady_state_policy_frequency_hz": float(status.get("policy_frequency_hz", 0.0)),
            "maximum_policy_p95_latency_ms": max(self.latencies) if self.latencies else float("inf"),
            "safe_stop_seen": self.safe_stop_seen,
            "safety_reason": ",".join(sorted(self.safety_reasons)),
            "final_status": status,
        }


def main():
    parser = argparse.ArgumentParser(description="Run one E15 M1 terrain probe")
    parser.add_argument("--scenario", choices=TERRAIN_SCENARIOS, required=True)
    parser.add_argument("--protocol", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    arguments = parser.parse_args(rospy.myargv(argv=sys.argv)[1:])
    if arguments.output.exists():
        parser.error("refusing to overwrite terrain probe output: " + str(arguments.output))
    rospy.init_node("e15_terrain_probe_" + arguments.scenario)
    try:
        protocol = load_terrain_protocol(arguments.protocol)
        result = TerrainProbe(arguments.scenario, protocol).run()
        arguments.output.write_text(
            json.dumps(result, indent=2, sort_keys=True) + "\n", encoding="utf-8"
        )
        return 0
    except (FileNotFoundError, KeyError, RuntimeError, TypeError, ValueError) as exc:
        rospy.logerr("terrain probe failed: %s", exc)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
