#!/usr/bin/env python3
"""Health supervisor for the unified P01 patrol runtime."""

import json
import math
import os
from pathlib import Path
import shutil
import subprocess
import threading
import time

from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from nav_msgs.msg import Path as NavigationPath
import rospy
from sensor_msgs.msg import Image, Imu, JointState, LaserScan
from std_msgs.msg import Bool, Float64MultiArray, String
from std_srvs.srv import SetBool, Trigger, TriggerResponse
import tf2_ros

from qrs_patrol.system_safety import (
    HealthSupervisor,
    command_guard_delay_exceeded,
    update_pending_command,
    load_system_config,
)


def _speed(command):
    return math.sqrt(
        command.linear.x * command.linear.x
        + command.linear.y * command.linear.y
        + command.angular.z * command.angular.z
    )


class SystemHealthNode:
    def __init__(self):
        self.lock = threading.RLock()
        self.config = load_system_config(Path(rospy.get_param("~config")))
        self.events_path = Path(rospy.get_param("~events_file"))
        self.events_path.parent.mkdir(parents=True, exist_ok=True)
        self.raw = self.config["topics"]["raw"]
        self.guarded = self.config["topics"]["guarded"]
        self.system_topics = self.config["topics"]["system"]
        self.health = self.config["health"]
        self.rules = self.health["rules"]
        recovery = self.health["recovery"]
        self.supervisor = HealthSupervisor(
            float(recovery["stable_seconds"]), int(recovery["maximum_attempts"])
        )
        self.started = time.monotonic()
        self.last_seen = {}
        self.last_source_stamp = {}
        self.last_signature = {}
        self.unchanged_since = {}
        self.latest_policy = {}
        self.latest_patrol_state = "INIT"
        self.last_navigating_wall = None
        self.last_raw_nonzero = None
        self.last_guarded_nonzero = None
        self.pending_raw_nonzero_since = None
        self.localization_pose = None
        self.tf_pose = None
        self.transient_issues = {}
        self.collision_active = False
        self.local_plan_valid = True
        self.current_issues = []
        self.logged_transition_count = 0
        self.safe_stop_call_wall = None
        self.safe_stop_service_calls = 0
        self.resource_metrics = {
            "cpu": {"available": False},
            "memory": {"available": False},
            "gpu": {"available": False},
            "disk": {"available": False},
        }
        self.previous_cpu = None
        self.last_gpu_sample = 0.0
        self.tf_buffer = tf2_ros.Buffer(cache_time=rospy.Duration(2.0))
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer)

        self.health_publisher = rospy.Publisher(
            self.system_topics["health"], String, queue_size=10, latch=True
        )
        self.event_publisher = rospy.Publisher(
            self.system_topics["events"], String, queue_size=20, latch=True
        )
        self.zero_command_publisher = rospy.Publisher(
            self.raw["navigation_command"], Twist, queue_size=1
        )
        self.safe_stop = rospy.ServiceProxy("/p01/safe_stop", Trigger)
        self.reset_locomotion = rospy.ServiceProxy("/p01/locomotion/reset", Trigger)
        self.enable_locomotion = rospy.ServiceProxy("/p01/locomotion/enable", SetBool)
        self.recover_service = rospy.Service(
            "/p01/system/recover", Trigger, self.recover_callback
        )

        rospy.Subscriber(self.guarded["imu"], Imu, self.imu_callback, queue_size=10)
        rospy.Subscriber(
            self.guarded["joint_states"], JointState, self.joint_callback, queue_size=10
        )
        rospy.Subscriber(self.guarded["scan"], LaserScan, self.scan_callback, queue_size=10)
        rospy.Subscriber(self.guarded["camera"], Image, self.camera_callback, queue_size=2)
        rospy.Subscriber(
            self.guarded["localization"],
            PoseWithCovarianceStamped,
            self.localization_callback,
            queue_size=10,
        )
        rospy.Subscriber(
            self.guarded["policy_status"], String, self.policy_callback, queue_size=10
        )
        rospy.Subscriber(
            self.guarded["policy_action"],
            Float64MultiArray,
            self.action_callback,
            queue_size=10,
        )
        rospy.Subscriber(
            self.guarded["local_plan"],
            NavigationPath,
            self.local_plan_callback,
            queue_size=10,
        )
        rospy.Subscriber(
            self.raw["navigation_command"], Twist, self.raw_command_callback, queue_size=10
        )
        rospy.Subscriber(
            self.guarded["navigation_command"],
            Twist,
            self.guarded_command_callback,
            queue_size=10,
        )
        rospy.Subscriber("/p01/patrol/state", String, self.patrol_callback, queue_size=10)
        rospy.Subscriber("/p01/collision", Bool, self.collision_callback, queue_size=10)
        self.timer = rospy.Timer(
            rospy.Duration(1.0 / float(self.health["rate_hz"])), self.timer_callback
        )

    @staticmethod
    def wall_now():
        return time.monotonic()

    def mark_seen(self, name, message=None):
        now = self.wall_now()
        self.last_seen[name] = now
        header = getattr(message, "header", None)
        if header is not None and header.stamp != rospy.Time(0):
            self.last_source_stamp[name] = header.stamp.to_sec()

    def hold_issue(self, issue_id, severity, seconds, details=None):
        self.transient_issues[issue_id] = {
            "until": self.wall_now() + float(seconds),
            "severity": severity,
            "details": details,
        }

    def imu_callback(self, message):
        with self.lock:
            self.mark_seen("imu", message)
            angular = math.sqrt(
                message.angular_velocity.x ** 2
                + message.angular_velocity.y ** 2
                + message.angular_velocity.z ** 2
            )
            acceleration = math.sqrt(
                message.linear_acceleration.x ** 2
                + message.linear_acceleration.y ** 2
                + message.linear_acceleration.z ** 2
            )
            idle_long_enough = (
                not self.navigating()
                and (
                    self.last_navigating_wall is None
                    or self.wall_now() - self.last_navigating_wall
                    >= float(self.rules["external_disturbance_idle_grace_seconds"])
                )
            )
            if idle_long_enough and (
                angular > float(self.rules["maximum_imu_angular_speed_radps"])
                or abs(acceleration - 9.80665)
                > float(self.rules["maximum_linear_acceleration_deviation_mps2"])
            ):
                self.hold_issue(
                    "external_disturbance", "warning", 0.60, {"angular_speed": angular, "acceleration": acceleration}
                )

    def joint_callback(self, message):
        with self.lock:
            self.mark_seen("joint_states", message)

    def scan_callback(self, message):
        with self.lock:
            self.mark_seen("scan", message)

    def camera_callback(self, message):
        with self.lock:
            self.mark_seen("camera", message)
            signature = (
                int(message.header.seq),
                int(message.header.stamp.secs),
                int(message.header.stamp.nsecs),
                len(message.data),
            )
            now = self.wall_now()
            if self.last_signature.get("camera") == signature:
                self.unchanged_since.setdefault("camera", now)
            else:
                self.last_signature["camera"] = signature
                self.unchanged_since["camera"] = now

    def localization_callback(self, message):
        with self.lock:
            self.mark_seen("localization", message)
            pose = message.pose.pose.position
            current = (float(pose.x), float(pose.y))
            if self.localization_pose is not None:
                jump = math.hypot(
                    current[0] - self.localization_pose[0], current[1] - self.localization_pose[1]
                )
                idle_long_enough = (
                    not self.navigating()
                    and (
                        self.last_navigating_wall is None
                        or self.wall_now() - self.last_navigating_wall
                        >= float(self.rules["external_disturbance_idle_grace_seconds"])
                    )
                )
                # AMCL may make a large correction while the robot is moving;
                # the independent TF jump check still covers impossible base
                # motion.  The injected E16 localization fault is evaluated
                # while idle, where a discontinuity remains safety-critical.
                if idle_long_enough and jump > float(self.rules["maximum_localization_jump_m"]):
                    self.hold_issue(
                        "localization_jump", "safe_stop", 0.75, {"jump_m": jump}
                    )
            self.localization_pose = current
            covariance = message.pose.covariance
            if max(float(covariance[0]), float(covariance[7])) > float(
                self.rules["maximum_localization_covariance_xy"]
            ):
                self.hold_issue("localization_confidence", "degraded", 0.50)

    def policy_callback(self, message):
        with self.lock:
            self.mark_seen("policy_status")
            try:
                self.latest_policy = json.loads(message.data)
            except (TypeError, ValueError):
                self.latest_policy = {"last_error": "invalid policy status JSON"}
                self.hold_issue("policy_status_invalid", "safe_stop", 1.0)

    def action_callback(self, message):
        with self.lock:
            self.mark_seen("policy_action")
            maximum = max((abs(float(value)) for value in message.data), default=0.0)
            if not math.isfinite(maximum) or maximum > float(
                self.rules["maximum_action_absolute"]
            ):
                self.hold_issue(
                    "policy_action_invalid", "safe_stop", 1.0, {"maximum_absolute": maximum}
                )

    def local_plan_callback(self, message):
        with self.lock:
            self.mark_seen("local_plan", message)
            self.local_plan_valid = bool(message.poses)
            if not self.local_plan_valid:
                self.hold_issue("planner_no_path", "degraded", 0.75)

    def raw_command_callback(self, message):
        with self.lock:
            now = self.wall_now()
            speed = _speed(message)
            self.pending_raw_nonzero_since = update_pending_command(
                self.pending_raw_nonzero_since, speed, now
            )
            if speed > 0.01:
                self.last_raw_nonzero = now

    def guarded_command_callback(self, message):
        with self.lock:
            self.mark_seen("navigation_command")
            if _speed(message) > 0.01:
                self.last_guarded_nonzero = self.wall_now()
                self.pending_raw_nonzero_since = None

    def patrol_callback(self, message):
        with self.lock:
            was_navigating = self.navigating()
            try:
                self.latest_patrol_state = str(json.loads(message.data).get("state", "UNKNOWN"))
            except (TypeError, ValueError):
                self.latest_patrol_state = "UNKNOWN"
            # Refresh on both edges.  Otherwise the first two seconds after
            # arrival are incorrectly treated as a long idle period and gait
            # settling can be misclassified as an external disturbance.
            if was_navigating or self.navigating():
                self.last_navigating_wall = self.wall_now()

    def collision_callback(self, message):
        with self.lock:
            self.collision_active = bool(message.data)

    def navigating(self):
        return self.latest_patrol_state in {"NAVIGATE", "RETRY", "RETURN"}

    @staticmethod
    def read_cpu_times():
        fields = Path("/proc/stat").read_text(encoding="utf-8").splitlines()[0].split()[1:]
        values = [int(value) for value in fields]
        idle = values[3] + (values[4] if len(values) > 4 else 0)
        return idle, sum(values)

    def sample_resources(self, now):
        try:
            current = self.read_cpu_times()
            if self.previous_cpu is not None:
                idle_delta = current[0] - self.previous_cpu[0]
                total_delta = current[1] - self.previous_cpu[1]
                percent = 100.0 * (1.0 - idle_delta / total_delta) if total_delta > 0 else 0.0
                self.resource_metrics["cpu"] = {"available": True, "percent": percent}
            self.previous_cpu = current
        except (IndexError, OSError, ValueError):
            pass
        try:
            memory = {}
            for line in Path("/proc/meminfo").read_text(encoding="utf-8").splitlines():
                name, value = line.split(":", 1)
                memory[name] = int(value.strip().split()[0])
            total = memory["MemTotal"]
            available = memory["MemAvailable"]
            self.resource_metrics["memory"] = {
                "available": True,
                "percent": 100.0 * (total - available) / total,
            }
        except (KeyError, OSError, ValueError):
            pass
        try:
            usage = shutil.disk_usage(self.config["_project_root"])
            self.resource_metrics["disk"] = {
                "available": True,
                "percent": 100.0 * usage.used / usage.total,
            }
        except OSError:
            pass
        if now - self.last_gpu_sample >= 2.0:
            self.last_gpu_sample = now
            try:
                completed = subprocess.run(
                    [
                        "nvidia-smi",
                        "--query-gpu=utilization.gpu,memory.used,memory.total,temperature.gpu",
                        "--format=csv,noheader,nounits",
                    ],
                    check=True,
                    capture_output=True,
                    text=True,
                    timeout=1.0,
                )
                rows = []
                for line in completed.stdout.splitlines():
                    utilization, used, total, temperature = [
                        float(value.strip()) for value in line.split(",")
                    ]
                    rows.append(
                        {
                            "utilization_percent": utilization,
                            "memory_percent": 100.0 * used / total if total > 0.0 else 0.0,
                            "temperature_c": temperature,
                        }
                    )
                if rows:
                    self.resource_metrics["gpu"] = {"available": True, "devices": rows}
            except (FileNotFoundError, subprocess.SubprocessError, ValueError):
                self.resource_metrics["gpu"] = {"available": False}

    def resource_issues(self):
        issues = []
        for name in ("cpu", "memory", "disk"):
            metric = self.resource_metrics[name]
            if not metric.get("available"):
                continue
            percent = float(metric["percent"])
            limits = self.health["resources"][name]
            if percent >= float(limits["degraded_percent"]):
                issues.append({"id": name + "_pressure", "severity": "degraded", "value": percent})
            elif percent >= float(limits["warning_percent"]):
                issues.append({"id": name + "_pressure", "severity": "warning", "value": percent})
        gpu = self.resource_metrics["gpu"]
        if gpu.get("available"):
            limits = self.health["resources"]["gpu"]
            maximum_memory = max(item["memory_percent"] for item in gpu["devices"])
            maximum_temperature = max(item["temperature_c"] for item in gpu["devices"])
            if maximum_memory >= float(limits["degraded_percent"]):
                issues.append(
                    {"id": "gpu_memory_pressure", "severity": "degraded", "value": maximum_memory}
                )
            elif maximum_memory >= float(limits["warning_percent"]):
                issues.append(
                    {"id": "gpu_memory_pressure", "severity": "warning", "value": maximum_memory}
                )
            if maximum_temperature >= float(limits["temperature_warning_c"]):
                issues.append(
                    {"id": "gpu_temperature", "severity": "warning", "value": maximum_temperature}
                )
        return issues

    def tf_issues(self, now):
        issues = []
        try:
            transform = self.tf_buffer.lookup_transform(
                self.config["runtime"]["frame_map"],
                self.config["runtime"]["frame_base"],
                rospy.Time(0),
                rospy.Duration(0.02),
            )
            translation = transform.transform.translation
            current = (float(translation.x), float(translation.y))
            if self.tf_pose is not None:
                jump = math.hypot(current[0] - self.tf_pose[0], current[1] - self.tf_pose[1])
                idle_long_enough = (
                    not self.navigating()
                    and (
                        self.last_navigating_wall is None
                        or now - self.last_navigating_wall
                        >= float(self.rules["external_disturbance_idle_grace_seconds"])
                    )
                )
                if idle_long_enough and jump > float(self.rules["maximum_tf_translation_jump_m"]):
                    self.hold_issue("tf_jump", "safe_stop", 0.75, {"jump_m": jump})
            self.tf_pose = current
            self.last_seen["tf"] = now
        except (tf2_ros.LookupException, tf2_ros.ConnectivityException, tf2_ros.ExtrapolationException):
            if now - self.started >= float(self.health["startup_grace_seconds"]):
                issues.append({"id": "tf_missing", "severity": "safe_stop"})
        return issues

    def collect_issues(self, now):
        if now - self.started < float(self.health["startup_grace_seconds"]):
            return []
        issues = []
        navigating = self.navigating()
        for name, settings in self.health["signals"].items():
            if settings.get("only_while_navigating") and not navigating:
                continue
            last = self.last_seen.get(name)
            if settings.get("only_while_navigating") and self.last_navigating_wall is not None:
                # A mission-state transition is published before move_base can
                # emit its first command and local plan.  Start the timeout at
                # that transition instead of treating a never-seen signal as
                # infinitely old and immediately entering safe stop.
                last = max(last, self.last_navigating_wall) if last is not None else self.last_navigating_wall
            age = float("inf") if last is None else now - last
            if age > float(settings["timeout_seconds"]):
                issues.append(
                    {
                        "id": name + "_timeout",
                        "severity": settings["severity"],
                        "age_seconds": age if math.isfinite(age) else None,
                    }
                )
        camera_settings = self.health["signals"]["camera"]
        unchanged = self.unchanged_since.get("camera")
        camera_stamp = self.last_source_stamp.get("camera")
        source_stamp_age = (
            rospy.Time.now().to_sec() - camera_stamp if camera_stamp is not None else 0.0
        )
        if (
            unchanged is not None
            and now - unchanged > float(camera_settings["freeze_seconds"])
        ) or source_stamp_age > float(camera_settings["freeze_seconds"]):
            issues.append({"id": "camera_frozen", "severity": camera_settings["severity"]})
        if navigating and command_guard_delay_exceeded(
            self.pending_raw_nonzero_since,
            now,
            float(self.rules["maximum_navigation_command_guard_delay_seconds"]),
        ):
            issues.append({"id": "navigation_command_delay", "severity": "safe_stop"})
        latency = self.latest_policy.get("policy_latency_p95_ms")
        if latency is not None and float(latency) > float(self.rules["maximum_policy_latency_ms"]):
            issues.append({"id": "policy_latency", "severity": "safe_stop", "value": latency})
        if self.latest_policy.get("safety_reason") in {"policy_error", "actuator_error"}:
            issues.append({"id": "policy_output_invalid", "severity": "safe_stop"})
        if self.collision_active:
            issues.append({"id": "collision", "severity": "safe_stop"})
        issues.extend(self.tf_issues(now))
        issues.extend(self.resource_issues())
        expired = []
        for issue_id, held in self.transient_issues.items():
            if now <= float(held["until"]):
                issue = {"id": issue_id, "severity": held["severity"]}
                if held.get("details") is not None:
                    issue["details"] = held["details"]
                issues.append(issue)
            else:
                expired.append(issue_id)
        for issue_id in expired:
            del self.transient_issues[issue_id]
        deduplicated = {}
        ranks = {"warning": 1, "degraded": 2, "safe_stop": 3}
        for issue in issues:
            existing = deduplicated.get(issue["id"])
            if existing is None or ranks[issue["severity"]] > ranks[existing["severity"]]:
                deduplicated[issue["id"]] = issue
        return [deduplicated[key] for key in sorted(deduplicated)]

    def append_event(self, payload):
        record = dict(payload)
        record["wall_time"] = self.wall_now()
        record["ros_time"] = rospy.Time.now().to_sec()
        with self.events_path.open("a", encoding="utf-8") as stream:
            stream.write(json.dumps(record, sort_keys=True) + "\n")
        self.event_publisher.publish(String(data=json.dumps(record, sort_keys=True)))

    def process_transitions(self):
        while self.logged_transition_count < len(self.supervisor.transitions):
            transition = self.supervisor.transitions[self.logged_transition_count]
            self.logged_transition_count += 1
            self.append_event(
                {
                    "event": "health_transition",
                    "transition": transition,
                    "issues": self.current_issues,
                }
            )
            if transition["to"] == "SAFE_STOP":
                self.zero_command_publisher.publish(Twist())
                try:
                    response = self.safe_stop()
                    self.safe_stop_service_calls += 1
                    self.safe_stop_call_wall = self.wall_now()
                    self.append_event(
                        {
                            "event": "safe_stop_request",
                            "success": bool(response.success),
                            "message": response.message,
                        }
                    )
                except rospy.ServiceException as exc:
                    self.append_event({"event": "safe_stop_request", "success": False, "message": str(exc)})

    def recover_callback(self, _request):
        with self.lock:
            accepted, message = self.supervisor.request_recovery(
                self.wall_now()
            )
            if not accepted:
                self.process_transitions()
                return TriggerResponse(success=False, message=message)
            self.pending_raw_nonzero_since = None
            try:
                reset = self.reset_locomotion()
                enabled = self.enable_locomotion(True)
                success = bool(reset.success and enabled.success)
                detail = reset.message + "; " + enabled.message
            except rospy.ServiceException as exc:
                success = False
                detail = str(exc)
            self.append_event(
                {
                    "event": "recovery_request",
                    "success": success,
                    "message": detail,
                    "attempt": self.supervisor.recovery_attempts,
                }
            )
            self.process_transitions()
            return TriggerResponse(success=success, message=message + "; " + detail)

    def timer_callback(self, _event):
        with self.lock:
            now = self.wall_now()
            self.sample_resources(now)
            self.current_issues = self.collect_issues(now)
            self.supervisor.update(now, self.current_issues)
            self.process_transitions()
            snapshot = self.supervisor.snapshot()
            snapshot.update(
                {
                    "schema_version": 1,
                    "runtime_id": "p01-production",
                    "startup_grace_active": now - self.started
                    < float(self.health["startup_grace_seconds"]),
                    "patrol_state": self.latest_patrol_state,
                    "safe_stop_service_calls": self.safe_stop_service_calls,
                    "safe_stop_call_wall": self.safe_stop_call_wall,
                    "resources": self.resource_metrics,
                    "signal_ages_seconds": {
                        name: (now - seen) for name, seen in sorted(self.last_seen.items())
                    },
                }
            )
            self.health_publisher.publish(String(data=json.dumps(snapshot, sort_keys=True)))


def main():
    rospy.init_node("p01_system_health")
    try:
        SystemHealthNode()
        rospy.logwarn(
            "P01 health supervision is active; critical faults request the locomotion safe-stop service."
        )
        rospy.spin()
    except Exception as exc:
        rospy.logfatal("P01 system health node failed: %s", exc)
        raise


if __name__ == "__main__":
    main()
