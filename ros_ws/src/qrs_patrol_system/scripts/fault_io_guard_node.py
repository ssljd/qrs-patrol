#!/usr/bin/env python3
"""Typed I/O guard that applies declared faults without touching raw sensors."""

import copy
from collections import defaultdict, deque
import json
import math
from pathlib import Path
import threading
import time

from geometry_msgs.msg import Point, PoseWithCovarianceStamped, Twist, Wrench
from nav_msgs.msg import Path as NavigationPath
import rospy
from sensor_msgs.msg import Image, Imu, JointState, LaserScan
from std_msgs.msg import Float64MultiArray, String

from qrs_patrol.system.safety import load_system_config
from qrs_patrol.benchmarking.campaign import load_benchmark_protocol, profile_perturbations


class FaultIoGuard:
    def __init__(self):
        self.lock = threading.RLock()
        self.config = load_system_config(Path(rospy.get_param("~config")))
        self.allow_injection = bool(rospy.get_param("~allow_fault_injection", False))
        self.raw = self.config["topics"]["raw"]
        self.guarded = self.config["topics"]["guarded"]
        self.system_topics = self.config["topics"]["system"]
        self.protocols = {item["id"]: item for item in self.config["faults"]}
        self.benchmark_enabled = bool(rospy.get_param("~benchmark_enabled", False))
        self.benchmark_protocol = None
        if self.benchmark_enabled:
            self.benchmark_protocol = load_benchmark_protocol(
                Path(rospy.get_param("~benchmark_config"))
            )
        self.active = None
        self.active_started = None
        self.active_until = None
        self.request_id = None
        self.sequence = 0
        self.frozen_messages = {}
        self.delayed = defaultdict(deque)
        self.benchmark_delayed = defaultdict(deque)
        self.benchmark_profile = None
        self.benchmark_until = None
        self.benchmark_seed = 0
        self.benchmark_counts = defaultdict(int)

        self.publishers = {
            "imu": rospy.Publisher(self.guarded["imu"], Imu, queue_size=10),
            "joint_states": rospy.Publisher(
                self.guarded["joint_states"], JointState, queue_size=10
            ),
            "scan": rospy.Publisher(self.guarded["scan"], LaserScan, queue_size=10),
            "camera": rospy.Publisher(self.guarded["camera"], Image, queue_size=2),
            "localization": rospy.Publisher(
                self.guarded["localization"], PoseWithCovarianceStamped, queue_size=10
            ),
            "navigation_command": rospy.Publisher(
                self.guarded["navigation_command"], Twist, queue_size=10
            ),
            "policy_status": rospy.Publisher(
                self.guarded["policy_status"], String, queue_size=10
            ),
            "policy_action": rospy.Publisher(
                self.guarded["policy_action"], Float64MultiArray, queue_size=10
            ),
            "local_plan": rospy.Publisher(
                self.guarded["local_plan"], NavigationPath, queue_size=10
            ),
        }
        subscribers = (
            ("imu", Imu),
            ("joint_states", JointState),
            ("scan", LaserScan),
            ("camera", Image),
            ("localization", PoseWithCovarianceStamped),
            ("navigation_command", Twist),
            ("policy_status", String),
            ("policy_action", Float64MultiArray),
            ("local_plan", NavigationPath),
        )
        self.subscribers = [
            rospy.Subscriber(
                self.raw[name],
                message_type,
                lambda message, target=name: self.forward(target, message),
                queue_size=10 if name != "camera" else 2,
            )
            for name, message_type in subscribers
        ]
        self.status_publisher = rospy.Publisher(
            self.system_topics["fault_status"], String, queue_size=10, latch=True
        )
        self.command_subscriber = rospy.Subscriber(
            self.system_topics["fault_command"], String, self.command_callback, queue_size=10
        )
        self.benchmark_status_publisher = rospy.Publisher(
            self.system_topics["benchmark_io_status"], String, queue_size=4, latch=True
        )
        self.benchmark_command_subscriber = rospy.Subscriber(
            self.system_topics["benchmark_io_command"],
            String,
            self.benchmark_callback,
            queue_size=4,
        )
        self.timer = rospy.Timer(rospy.Duration(0.01), self.timer_callback)
        self.publish_status("ready")
        self.publish_benchmark_status("ready")

    def publish_benchmark_status(self, status, error=None):
        perturbations = []
        if self.benchmark_profile is not None and self.benchmark_protocol is not None:
            perturbations = list(
                profile_perturbations(self.benchmark_protocol, self.benchmark_profile, "C3")
            )
        payload = {
            "schema_version": 1,
            "status": status,
            "profile": self.benchmark_profile,
            "active": self.benchmark_profile is not None,
            "applied_perturbations": perturbations,
            "message_counts": dict(self.benchmark_counts),
            "error": error,
        }
        self.benchmark_status_publisher.publish(String(data=json.dumps(payload, sort_keys=True)))

    def benchmark_callback(self, message):
        with self.lock:
            try:
                if not self.benchmark_enabled or self.benchmark_protocol is None:
                    raise ValueError("benchmark perturbations are disabled for this launch")
                command = json.loads(message.data)
                profile = str(command["profile"])
                profile_perturbations(self.benchmark_protocol, profile, "C3")
                duration_seconds = float(command.get("duration_seconds", 20.0))
                if duration_seconds <= 0.0 or duration_seconds > 180.0:
                    raise ValueError("benchmark duration must be in (0, 180] seconds")
                self.benchmark_profile = profile
                self.benchmark_until = time.monotonic() + duration_seconds
                self.benchmark_seed = int(command.get("seed", 0))
                self.benchmark_counts.clear()
                self.benchmark_delayed.clear()
                self.publish_benchmark_status("started")
            except (KeyError, TypeError, ValueError) as exc:
                self.publish_benchmark_status("rejected", str(exc))

    def current_protocol(self):
        return self.protocols.get(self.active) if self.active is not None else None

    def publish_status(self, phase, error=None):
        payload = {
            "schema_version": 1,
            "phase": phase,
            "fault_id": self.active,
            "request_id": self.request_id,
            "sequence": self.sequence,
            "allow_fault_injection": self.allow_injection,
            "active": self.active is not None,
            "wall_time": time.monotonic(),
            "error": error,
        }
        self.status_publisher.publish(String(data=json.dumps(payload, sort_keys=True)))

    def command_callback(self, message):
        with self.lock:
            try:
                command = json.loads(message.data)
                fault_id = str(command["fault_id"])
                request_id = str(command.get("request_id", fault_id))
                if not self.allow_injection:
                    raise ValueError("fault injection is disabled for this launch")
                if self.active is not None:
                    raise ValueError("another fault is already active")
                if fault_id not in self.protocols:
                    raise ValueError("unknown system fault: " + fault_id)
                protocol = self.protocols[fault_id]
                now = time.monotonic()
                self.active = fault_id
                self.request_id = request_id
                self.active_started = now
                self.active_until = now + float(protocol["duration_seconds"])
                self.sequence += 1
                self.frozen_messages.clear()
                self.delayed.clear()
                if protocol["mode"] == "wrench":
                    error = self.apply_external_wrench(protocol)
                    if error is not None:
                        self.publish_status("effect_failed", error)
                        self.active = None
                        self.active_started = None
                        self.active_until = None
                        return
                self.publish_status("started")
            except (KeyError, TypeError, ValueError) as exc:
                self.publish_status("rejected", str(exc))

    def apply_external_wrench(self, protocol):
        from gazebo_msgs.srv import ApplyBodyWrench

        try:
            rospy.wait_for_service("/gazebo/apply_body_wrench", timeout=3.0)
            service = rospy.ServiceProxy("/gazebo/apply_body_wrench", ApplyBodyWrench)
            wrench = Wrench()
            wrench.force.y = float(protocol["force_newton"])
            response = service(
                # Gazebo lumps the fixed base_link joint into base_footprint.
                body_name="qrs_anymal::base_footprint",
                reference_frame="world",
                reference_point=Point(),
                wrench=wrench,
                start_time=rospy.Time(0),
                duration=rospy.Duration(float(protocol["duration_seconds"])),
            )
            if not response.success:
                raise ValueError("Gazebo rejected external wrench: " + response.status_message)
            return None
        except (rospy.ROSException, rospy.ServiceException, ValueError) as exc:
            rospy.logerr("External push failed: %s", exc)
            return str(exc)

    def forward(self, target, message):
        with self.lock:
            if self.benchmark_profile == "sensor_noise_delay":
                if target == "imu":
                    altered = copy.deepcopy(message)
                    phase = self.benchmark_seed + self.benchmark_counts["noise_messages"]
                    altered.angular_velocity.z += 0.04 * math.sin(float(phase))
                    altered.linear_acceleration.x += 0.20 * math.cos(float(phase))
                    self.benchmark_counts["noise_messages"] += 1
                    message = altered
                elif target == "scan":
                    self.benchmark_delayed[target].append(
                        (time.monotonic() + 0.12, copy.deepcopy(message))
                    )
                    self.benchmark_counts["delayed_messages"] += 1
                    return
            elif self.benchmark_profile == "sensor_interruption" and target == "scan":
                self.benchmark_counts["dropped_messages"] += 1
                return
            protocol = self.current_protocol()
            if protocol is None:
                self.publishers[target].publish(message)
                return
            mode = str(protocol["mode"])
            fault_target = str(protocol["target"])
            if target != fault_target:
                self.publishers[target].publish(message)
                return
            if mode == "block" and target == "local_plan":
                blocked = NavigationPath()
                blocked.header = copy.deepcopy(message.header)
                self.publishers[target].publish(blocked)
                return
            if mode in {"drop", "block"}:
                return
            if mode == "delay":
                due = time.monotonic() + float(protocol["delay_seconds"])
                self.delayed[target].append((due, copy.deepcopy(message)))
                return
            if mode == "freeze":
                if target not in self.frozen_messages:
                    self.frozen_messages[target] = copy.deepcopy(message)
                self.publishers[target].publish(self.frozen_messages[target])
                return
            if mode == "offset" and target == "localization":
                shifted = copy.deepcopy(message)
                shifted.pose.pose.position.x += float(protocol["offset_m"])
                self.publishers[target].publish(shifted)
                return
            self.publishers[target].publish(message)

    def timer_callback(self, _event):
        with self.lock:
            now = time.monotonic()
            for target, queue in self.delayed.items():
                while queue and queue[0][0] <= now:
                    _, message = queue.popleft()
                    self.publishers[target].publish(message)
            for target, queue in self.benchmark_delayed.items():
                while queue and queue[0][0] <= now:
                    _, message = queue.popleft()
                    self.publishers[target].publish(message)
            if self.benchmark_profile is not None and now >= float(self.benchmark_until):
                self.publish_benchmark_status("completed")
                self.benchmark_profile = None
                self.benchmark_until = None
                self.benchmark_delayed.clear()
            if self.active is not None and now >= float(self.active_until):
                cleared = self.active
                self.active = None
                self.active_started = None
                self.active_until = None
                self.frozen_messages.clear()
                self.delayed.clear()
                if cleared in {"road_blockage", "action_delay"}:
                    self.publishers["navigation_command"].publish(Twist())
                self.publish_status("cleared")
                self.request_id = None


def main():
    rospy.init_node("p01_fault_io_guard")
    try:
        FaultIoGuard()
        rospy.logwarn(
            "Fault I/O guard is active; injections are accepted only when explicitly enabled."
        )
        rospy.spin()
    except Exception as exc:
        rospy.logfatal("Fault I/O guard failed: %s", exc)
        raise


if __name__ == "__main__":
    main()
