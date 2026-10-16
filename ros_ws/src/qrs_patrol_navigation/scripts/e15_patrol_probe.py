#!/usr/bin/env python3
"""Independent runtime monitor for the E15 move_base-to-PPO patrol."""

import argparse
import json
import math
from pathlib import Path
import sys
import threading
import time

from actionlib_msgs.msg import GoalStatus, GoalStatusArray
from gazebo_msgs.msg import ModelStates
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from nav_msgs.msg import Odometry
import rospy
from std_msgs.msg import String


def yaw_from_quaternion(quaternion):
    return math.atan2(
        2.0 * (quaternion.w * quaternion.z + quaternion.x * quaternion.y),
        1.0 - 2.0 * (quaternion.y * quaternion.y + quaternion.z * quaternion.z),
    )


class PatrolProbe:
    def __init__(self, summary_path):
        self.summary_path = summary_path
        self.lock = threading.RLock()
        self.truth = None
        self.initial_truth = None
        self.amcl = None
        self.odometry = None
        self.maximum_truth_displacement = 0.0
        self.maximum_localization_error = 0.0
        self.maximum_localization_error_snapshot = None
        self.status_count = 0
        self.safe_stop_seen = False
        self.safety_reasons = set()
        self.locomotion_seen = False
        self.policy_hashes = set()
        self.minimum_estimated_height = float("inf")
        self.navigation_command_count = 0
        self.navigation_nonzero_count = 0
        self.navigation_absolute_command_sum = [0.0, 0.0, 0.0]
        self.navigation_maximum_absolute_command = [0.0, 0.0, 0.0]
        self.limited_command_count = 0
        self.limited_nonzero_count = 0
        self.limited_absolute_command_sum = [0.0, 0.0, 0.0]
        self.limited_maximum_absolute_command = [0.0, 0.0, 0.0]
        self.odometry_count = 0
        self.amcl_count = 0
        self.move_base_active_seen = False
        rospy.Subscriber("/gazebo/model_states", ModelStates, self.truth_callback, queue_size=1)
        rospy.Subscriber("/amcl_pose", PoseWithCovarianceStamped, self.amcl_callback, queue_size=10)
        rospy.Subscriber("/qrs_anymal/odom", Odometry, self.odometry_callback, queue_size=10)
        rospy.Subscriber("/p01/cmd_vel_nav", Twist, self.navigation_command_callback, queue_size=10)
        rospy.Subscriber("/p01/cmd_vel_limited", Twist, self.limited_command_callback, queue_size=10)
        rospy.Subscriber("/p01/locomotion/status", String, self.status_callback, queue_size=10)
        rospy.Subscriber("/move_base/status", GoalStatusArray, self.move_base_callback, queue_size=10)

    def truth_callback(self, message):
        try:
            index = message.name.index("qrs_anymal")
        except ValueError:
            return
        pose = message.pose[index]
        value = (float(pose.position.x), float(pose.position.y), yaw_from_quaternion(pose.orientation))
        with self.lock:
            self.truth = value
            if self.initial_truth is None:
                self.initial_truth = value
            self.maximum_truth_displacement = max(
                self.maximum_truth_displacement,
                math.hypot(value[0] - self.initial_truth[0], value[1] - self.initial_truth[1]),
            )
            self.update_localization_error()

    def amcl_callback(self, message):
        pose = message.pose.pose
        with self.lock:
            self.amcl = (float(pose.position.x), float(pose.position.y), yaw_from_quaternion(pose.orientation))
            self.amcl_count += 1
            self.update_localization_error()

    def update_localization_error(self):
        if self.truth is not None and self.amcl is not None:
            error = math.hypot(self.truth[0] - self.amcl[0], self.truth[1] - self.amcl[1])
            if error > self.maximum_localization_error:
                self.maximum_localization_error = error
                self.maximum_localization_error_snapshot = {
                    "truth_pose": list(self.truth),
                    "amcl_pose": list(self.amcl),
                }

    def odometry_callback(self, message):
        with self.lock:
            self.odometry_count += 1
            pose = message.pose.pose
            self.odometry = (
                float(pose.position.x),
                float(pose.position.y),
                yaw_from_quaternion(pose.orientation),
            )

    def navigation_command_callback(self, message):
        with self.lock:
            self.navigation_command_count += 1
            values = [abs(message.linear.x), abs(message.linear.y), abs(message.angular.z)]
            for index, value in enumerate(values):
                self.navigation_absolute_command_sum[index] += value
                self.navigation_maximum_absolute_command[index] = max(
                    self.navigation_maximum_absolute_command[index], value
                )
            if max(values) > 1.0e-4:
                self.navigation_nonzero_count += 1

    def limited_command_callback(self, message):
        with self.lock:
            self.limited_command_count += 1
            values = [abs(message.linear.x), abs(message.linear.y), abs(message.angular.z)]
            for index, value in enumerate(values):
                self.limited_absolute_command_sum[index] += value
                self.limited_maximum_absolute_command[index] = max(
                    self.limited_maximum_absolute_command[index], value
                )
            if max(values) > 1.0e-4:
                self.limited_nonzero_count += 1

    def status_callback(self, message):
        try:
            status = json.loads(message.data)
        except (TypeError, ValueError):
            return
        with self.lock:
            self.status_count += 1
            self.safe_stop_seen = self.safe_stop_seen or bool(status.get("safe_stop", False))
            reason = str(status.get("safety_reason", ""))
            if reason:
                self.safety_reasons.add(reason)
            self.locomotion_seen = self.locomotion_seen or status.get("policy_mode") == "locomotion"
            policy_hash = str(status.get("policy_sha256", ""))
            if policy_hash:
                self.policy_hashes.add(policy_hash)
            height = status.get("estimated_base_height_m")
            if height is not None:
                self.minimum_estimated_height = min(self.minimum_estimated_height, float(height))

    def move_base_callback(self, message):
        with self.lock:
            self.move_base_active_seen = self.move_base_active_seen or any(
                item.status in (GoalStatus.PENDING, GoalStatus.ACTIVE)
                for item in message.status_list
            )

    def run(self, wall_timeout):
        started = time.monotonic()
        while not rospy.is_shutdown() and time.monotonic() - started < wall_timeout:
            if self.summary_path.is_file():
                summary = json.loads(self.summary_path.read_text(encoding="utf-8"))
                if summary.get("final_state") in {"FINISHED", "SAFE_STOP"}:
                    time.sleep(1.0)
                    break
            time.sleep(0.1)
        else:
            raise RuntimeError("timed out waiting for the E15 patrol summary")
        with self.lock:
            final_truth = self.truth
            initial_truth = self.initial_truth
            return {
                "schema_version": 1,
                "experiment_id": "P01-E15-M2-PATROL",
                "wall_duration_seconds": time.monotonic() - started,
                "status_count": self.status_count,
                "safe_stop_seen": self.safe_stop_seen,
                "safety_reasons": sorted(self.safety_reasons),
                "locomotion_seen": self.locomotion_seen,
                "policy_sha256_values": sorted(self.policy_hashes),
                "minimum_estimated_base_height_m": (
                    self.minimum_estimated_height
                    if math.isfinite(self.minimum_estimated_height)
                    else None
                ),
                "navigation_command_count": self.navigation_command_count,
                "navigation_nonzero_count": self.navigation_nonzero_count,
                "navigation_mean_absolute_command": [
                    value / self.navigation_command_count
                    if self.navigation_command_count else 0.0
                    for value in self.navigation_absolute_command_sum
                ],
                "navigation_maximum_absolute_command": self.navigation_maximum_absolute_command,
                "limited_command_count": self.limited_command_count,
                "limited_nonzero_count": self.limited_nonzero_count,
                "limited_mean_absolute_command": [
                    value / self.limited_command_count
                    if self.limited_command_count else 0.0
                    for value in self.limited_absolute_command_sum
                ],
                "limited_maximum_absolute_command": self.limited_maximum_absolute_command,
                "odometry_count": self.odometry_count,
                "amcl_count": self.amcl_count,
                "move_base_active_seen": self.move_base_active_seen,
                "initial_truth_pose": list(initial_truth) if initial_truth else None,
                "final_truth_pose": list(final_truth) if final_truth else None,
                "final_amcl_pose": list(self.amcl) if self.amcl else None,
                "final_odometry_pose": list(self.odometry) if self.odometry else None,
                "maximum_truth_displacement_m": self.maximum_truth_displacement,
                "maximum_localization_position_error_m": self.maximum_localization_error,
                "maximum_localization_error_snapshot": self.maximum_localization_error_snapshot,
                "final_truth_distance_from_start_m": (
                    math.hypot(final_truth[0] - initial_truth[0], final_truth[1] - initial_truth[1])
                    if final_truth and initial_truth
                    else None
                ),
            }


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--summary", required=True, type=Path)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--wall-timeout", type=float, default=900.0)
    arguments = parser.parse_args(rospy.myargv(argv=sys.argv)[1:])
    if arguments.output.exists():
        parser.error("refusing to overwrite patrol probe output: " + str(arguments.output))
    rospy.init_node("e15_patrol_probe")
    try:
        result = PatrolProbe(arguments.summary).run(arguments.wall_timeout)
        arguments.output.write_text(json.dumps(result, indent=2, sort_keys=True) + "\n", encoding="utf-8")
        return 0
    except (OSError, RuntimeError, TypeError, ValueError) as exc:
        rospy.logerr("E15 patrol probe failed: %s", exc)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
