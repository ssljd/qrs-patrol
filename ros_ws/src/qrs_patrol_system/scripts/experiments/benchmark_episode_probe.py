#!/usr/bin/env python3
"""Collect one E17 episode without feeding Gazebo truth into the runtime."""

import argparse
import copy
import json
import math
from pathlib import Path
import subprocess
import sys
import threading
import time
import uuid

from gazebo_msgs.msg import ModelState, ModelStates
from gazebo_msgs.srv import ApplyBodyWrench, DeleteModel, SetModelState, SpawnModel
from geometry_msgs.msg import Point, Pose, Wrench
from nav_msgs.msg import Path as NavigationPath
import rospy
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from std_srvs.srv import Trigger
import yaml

from qrs_patrol.benchmarking.campaign import load_benchmark_protocol, profile_perturbations
from qrs_patrol.benchmarking.episode import (
    assemble_episode_result,
    is_fall_sample,
    observe_until,
    quaternion_tilt,
)
from qrs_patrol.navigation.mission import build_mission_summary, load_route


ANOMALY_CLASSES = (
    "foreign_object",
    "status_change",
    "gauge_out_of_range",
    "smoke_fire_proxy",
)


def box_sdf(name, size, color, friction=None):
    surface = ""
    if friction is not None:
        surface = (
            "<surface><friction><ode><mu>{0}</mu><mu2>{0}</mu2>"
            "</ode></friction></surface>"
        ).format(float(friction))
    return """<?xml version='1.0'?>
<sdf version='1.6'>
  <model name='{name}'><static>true</static><link name='body'>
    <collision name='collision'><geometry><box><size>{sx} {sy} {sz}</size></box></geometry>{surface}</collision>
    <visual name='visual'><geometry><box><size>{sx} {sy} {sz}</size></box></geometry>
      <material><ambient>{r} {g} {b} 1</ambient><diffuse>{r} {g} {b} 1</diffuse></material>
    </visual>
  </link></model>
</sdf>""".format(
        name=name,
        sx=size[0],
        sy=size[1],
        sz=size[2],
        surface=surface,
        r=color[0],
        g=color[1],
        b=color[2],
    )


class EpisodeProbe:
    def __init__(self, arguments):
        self.arguments = arguments
        self.protocol = load_benchmark_protocol(arguments.protocol)
        self.perturbations = profile_perturbations(
            self.protocol, arguments.profile, arguments.condition
        )
        self.perception = yaml.safe_load(arguments.perception.read_text(encoding="utf-8"))
        if arguments.output.exists() or arguments.ready_file.exists():
            raise FileExistsError("episode output or ready marker already exists")
        self.lock = threading.RLock()
        self.pose = None
        self.monitoring_active = False
        self.minimum_base_height = None
        self.maximum_tilt = 0.0
        self.latest_scan_clearance = None
        self.minimum_clearance = None
        self.fall_started = None
        self.fell = False
        self.collision = False
        self.obstacles = {}
        self.spawned = []
        self.dynamic_moves = 0
        self.policy_status = None
        self.policy_safe_stop_seen = False
        self.inference_frequencies = []
        self.health = None
        self.resource_samples = []
        self.patrol_state = None
        self.anomaly_events = []
        self.io_status = None
        self.policy_benchmark_status = None
        self.fault_status = None
        self.pending_replan = []
        self.replanning_latencies = []
        self.local_plan_count = 0
        self.activation_wall = None
        self.fault_detected = False
        self.fault_response_seconds = None
        self.fault_recovered = False
        self.fault_expected = arguments.profile in {
            "complete_blockage",
            "sensor_interruption",
        }
        self.simulation_first = None
        self.simulation_last = None
        self.wall_first = time.monotonic()
        self.load_process = None
        self.load_output = arguments.output.parent / "compute-load.json"
        self.perturbation_evidence = {}
        self.prefix = "e17_{}_{}".format(arguments.episode, uuid.uuid4().hex[:6])

        self.io_publisher = rospy.Publisher(
            "/p01/benchmark/io", String, queue_size=2, latch=True
        )
        self.policy_publisher = rospy.Publisher(
            "/p01/benchmark/policy", String, queue_size=2, latch=True
        )
        self.fault_publisher = rospy.Publisher(
            "/p01/fault/inject", String, queue_size=2, latch=True
        )
        rospy.Subscriber("/gazebo/model_states", ModelStates, self.model_callback, queue_size=1)
        rospy.Subscriber("/clock", Clock, self.clock_callback, queue_size=10)
        rospy.Subscriber("/p01/io/scan", LaserScan, self.scan_callback, queue_size=2)
        rospy.Subscriber(
            "/p01/io/local_plan", NavigationPath, self.local_plan_callback, queue_size=5
        )
        rospy.Subscriber(
            "/p01/locomotion/status", String, self.policy_callback, queue_size=10
        )
        rospy.Subscriber("/p01/system/health", String, self.health_callback, queue_size=10)
        rospy.Subscriber("/p01/patrol/state", String, self.patrol_callback, queue_size=10)
        rospy.Subscriber(
            "/p01/anomaly_events", String, self.anomaly_event_callback, queue_size=20
        )
        rospy.Subscriber(
            "/p01/benchmark/io_status", String, self.io_status_callback, queue_size=4
        )
        rospy.Subscriber(
            "/p01/benchmark/policy_status",
            String,
            self.policy_benchmark_callback,
            queue_size=4,
        )
        rospy.Subscriber("/p01/fault/status", String, self.fault_status_callback, queue_size=4)

        for service in (
            "/gazebo/spawn_sdf_model",
            "/gazebo/delete_model",
            "/gazebo/set_model_state",
            "/gazebo/apply_body_wrench",
        ):
            rospy.wait_for_service(service, timeout=60.0)
        self.spawn_model = rospy.ServiceProxy("/gazebo/spawn_sdf_model", SpawnModel)
        self.delete_model = rospy.ServiceProxy("/gazebo/delete_model", DeleteModel)
        self.set_model_state = rospy.ServiceProxy("/gazebo/set_model_state", SetModelState)
        self.apply_wrench = rospy.ServiceProxy("/gazebo/apply_body_wrench", ApplyBodyWrench)
        rospy.wait_for_service("/p01/system/recover", timeout=60.0)
        self.recover_system = rospy.ServiceProxy("/p01/system/recover", Trigger)

    @staticmethod
    def decode(message):
        try:
            return json.loads(message.data)
        except (TypeError, ValueError):
            return None

    def clock_callback(self, message):
        current = message.clock.to_sec()
        with self.lock:
            if self.simulation_first is None:
                self.simulation_first = current
            self.simulation_last = current

    def model_callback(self, message):
        try:
            index = message.name.index("qrs_anymal")
        except ValueError:
            return
        pose = message.pose[index]
        tilt = quaternion_tilt(
            pose.orientation.x,
            pose.orientation.y,
            pose.orientation.z,
            pose.orientation.w,
        )
        now = time.monotonic()
        with self.lock:
            self.pose = (float(pose.position.x), float(pose.position.y), float(pose.position.z), tilt)
            if not self.monitoring_active:
                return
            self.minimum_base_height = (
                float(pose.position.z)
                if self.minimum_base_height is None
                else min(self.minimum_base_height, float(pose.position.z))
            )
            self.maximum_tilt = max(self.maximum_tilt, tilt)
            # Reuse the frozen E05 definition: a normal gait crouch alone is
            # not a fall; low height and excessive body tilt must coexist for
            # at least the duration enforced below.
            falling = is_fall_sample(pose.position.z, tilt)
            if falling:
                if self.fall_started is None:
                    self.fall_started = now
                elif now - self.fall_started >= 0.20:
                    self.fell = True
            else:
                self.fall_started = None
            for obstacle in self.obstacles.values():
                dx = pose.position.x - obstacle[0]
                dy = pose.position.y - obstacle[1]
                clearance = math.hypot(dx, dy) - 0.42 - 0.5 * math.hypot(
                    obstacle[2], obstacle[3]
                )
                self.minimum_clearance = (
                    clearance
                    if self.minimum_clearance is None
                    else min(self.minimum_clearance, clearance)
                )
                if clearance <= 0.0:
                    self.collision = True

    def scan_callback(self, message):
        values = [
            float(value)
            for value in message.ranges
            if math.isfinite(value) and value >= float(message.range_min)
        ]
        if not values:
            return
        clearance = min(values)
        with self.lock:
            self.latest_scan_clearance = clearance
            self.minimum_clearance = (
                clearance if self.minimum_clearance is None else min(self.minimum_clearance, clearance)
            )

    def local_plan_callback(self, _message):
        now = time.monotonic()
        with self.lock:
            self.local_plan_count += 1
            if self.pending_replan:
                self.replanning_latencies.extend(max(0.0, now - item) for item in self.pending_replan)
                self.pending_replan = []

    def policy_callback(self, message):
        payload = self.decode(message)
        if payload is None:
            return
        with self.lock:
            self.policy_status = payload
            if bool(payload.get("safe_stop")):
                self.policy_safe_stop_seen = True
            if int(payload.get("inference_count", 0)) >= 20:
                frequency = float(payload.get("policy_frequency_hz", 0.0))
                if frequency > 0.0:
                    self.inference_frequencies.append(frequency)

    def health_callback(self, message):
        payload = self.decode(message)
        if payload is None:
            return
        now = time.monotonic()
        with self.lock:
            previous = self.health
            self.health = payload
            resources = payload.get("resources")
            if isinstance(resources, dict):
                self.resource_samples.append(copy.deepcopy(resources))
            if self.fault_expected and self.activation_wall is not None:
                state = str(payload.get("state", "NORMAL"))
                if not self.fault_detected and state in {"WARNING", "DEGRADED", "SAFE_STOP"}:
                    self.fault_detected = True
                    self.fault_response_seconds = now - self.activation_wall
                if (
                    self.fault_detected
                    and state == "NORMAL"
                    and previous is not None
                    and str(previous.get("state")) != "NORMAL"
                ):
                    self.fault_recovered = True

    def patrol_callback(self, message):
        payload = self.decode(message)
        if payload is None:
            return
        with self.lock:
            self.patrol_state = str(payload.get("state", "UNKNOWN"))

    def anomaly_event_callback(self, message):
        payload = self.decode(message)
        if payload is not None:
            with self.lock:
                self.anomaly_events.append(payload)

    def io_status_callback(self, message):
        payload = self.decode(message)
        if payload is not None:
            with self.lock:
                self.io_status = payload

    def policy_benchmark_callback(self, message):
        payload = self.decode(message)
        if payload is not None:
            with self.lock:
                self.policy_benchmark_status = payload

    def fault_status_callback(self, message):
        payload = self.decode(message)
        if payload is not None:
            with self.lock:
                self.fault_status = payload
                if (
                    self.arguments.profile == "complete_blockage"
                    and payload.get("phase") == "cleared"
                ):
                    # Replanning latency starts when the artificial blockage is
                    # removed, not while planning is intentionally impossible.
                    self.pending_replan.append(time.monotonic())

    def wait_for(self, predicate, timeout, description):
        deadline = time.monotonic() + timeout
        while not rospy.is_shutdown() and time.monotonic() < deadline:
            with self.lock:
                if predicate():
                    return
            time.sleep(0.05)
        raise RuntimeError("timed out waiting for " + description)

    def wait_stable(self, predicate, stable_seconds, timeout, description):
        deadline = time.monotonic() + timeout
        stable_since = None
        while not rospy.is_shutdown() and time.monotonic() < deadline:
            with self.lock:
                satisfied = bool(predicate())
            now = time.monotonic()
            stable_since = now if satisfied and stable_since is None else stable_since
            if not satisfied:
                stable_since = None
            elif now - stable_since >= stable_seconds:
                return
            time.sleep(0.05)
        raise RuntimeError("timed out waiting for stable " + description)

    def spawn_box(self, suffix, pose_values, size, color, friction=None):
        name = self.prefix + "_" + suffix
        pose = Pose()
        pose.position.x, pose.position.y, pose.position.z = pose_values
        pose.orientation.w = 1.0
        response = self.spawn_model(
            name, box_sdf(name, size, color, friction=friction), "", pose, "world"
        )
        if not response.success:
            raise RuntimeError("failed to spawn {}: {}".format(name, response.status_message))
        self.spawned.append(name)
        return name

    def delete_named(self, name):
        if name not in self.spawned:
            return
        try:
            self.delete_model(name)
        finally:
            self.spawned.remove(name)
            with self.lock:
                self.obstacles.pop(name, None)

    def cleanup(self):
        for name in list(reversed(self.spawned)):
            try:
                self.delete_named(name)
            except rospy.ServiceException:
                pass
        if self.load_process is not None and self.load_process.poll() is None:
            self.load_process.terminate()
            try:
                self.load_process.wait(timeout=3.0)
            except subprocess.TimeoutExpired:
                self.load_process.kill()
                self.load_process.wait(timeout=3.0)

    def anomaly_color(self, label):
        for rule in self.perception["detector"]["color_rules"]:
            if rule["label"] == label:
                return [float(value) for value in rule["display_rgb"]]
        raise ValueError("missing anomaly color for " + label)

    def run_anomaly_check(self):
        with self.lock:
            if self.pose is None:
                raise RuntimeError("robot truth pose is unavailable")
            robot_x, robot_y = self.pose[:2]
        background = self.spawn_box(
            "anomaly_background",
            (robot_x + 1.95, robot_y, 0.85),
            (0.04, 2.8, 1.7),
            (0.30, 0.30, 0.30),
        )
        counts = {label: {"tp": 0, "fp": 0, "fn": 0} for label in ANOMALY_CLASSES}
        try:
            for label in ANOMALY_CLASSES:
                target = self.spawn_box(
                    "anomaly_" + label,
                    (robot_x + 1.80, robot_y, 0.70),
                    (0.06, 0.75, 0.80),
                    self.anomaly_color(label),
                )
                with self.lock:
                    start_index = len(self.anomaly_events)
                deadline = time.monotonic() + 3.0
                predictions = []
                while time.monotonic() < deadline and not rospy.is_shutdown():
                    with self.lock:
                        predictions = [
                            str(item.get("class"))
                            for item in self.anomaly_events[start_index:]
                            if str(item.get("class")) in ANOMALY_CLASSES
                        ]
                    if label in predictions:
                        break
                    time.sleep(0.05)
                if label in predictions:
                    counts[label]["tp"] += 1
                else:
                    counts[label]["fn"] += 1
                for prediction in predictions:
                    if prediction != label:
                        counts[prediction]["fp"] += 1
                self.delete_named(target)
                time.sleep(0.45)
        finally:
            self.delete_named(background)
        return counts

    def prepare_profile(self):
        profile = self.arguments.profile
        if profile.startswith("nominal_"):
            self.perturbation_evidence["nominal"] = {"observed": True, "mode": "no_injection"}
        elif profile == "terrain_friction":
            name = self.spawn_box(
                "terrain_patch",
                (0.25, 0.25, 0.006),
                (0.80, 0.80, 0.012),
                (0.36, 0.30, 0.22),
                friction=0.70,
            )
            evidence = {"observed": True, "model": name, "height_m": 0.012, "mu": 0.70}
            self.perturbation_evidence["terrain"] = dict(evidence)
            self.perturbation_evidence["friction"] = dict(evidence)
        elif profile == "external_force":
            # Applied after patrol activation so it perturbs locomotion rather
            # than only the pre-run settling period.
            pass
        elif profile == "static_dynamic_obstacles":
            static_name = self.spawn_box(
                "static_obstacle", (1.50, 0.45, 0.35), (0.20, 0.20, 0.70), (0.85, 0.25, 0.10)
            )
            dynamic_name = self.spawn_box(
                "dynamic_obstacle", (1.35, -0.55, 0.35), (0.18, 0.18, 0.70), (0.90, 0.60, 0.10)
            )
            with self.lock:
                self.obstacles[static_name] = (1.50, 0.45, 0.20, 0.20)
                self.obstacles[dynamic_name] = (1.35, -0.55, 0.18, 0.18)
            self.perturbation_evidence["static_obstacle"] = {
                "observed": True,
                "model": static_name,
            }
            self.perturbation_evidence["dynamic_obstacle"] = {
                "observed": False,
                "model": dynamic_name,
                "move_count": 0,
            }

    def start_compute_load(self):
        resource = "cpu" if self.arguments.profile == "cpu_inference_delay" else "gpu"
        python = sys.executable if resource == "cpu" else str(self.arguments.gpu_python)
        command = [
            python,
            str(self.arguments.load_script),
            "--resource",
            resource,
            "--duration",
            "4.0",
            "--output",
            str(self.load_output),
        ]
        if resource == "cpu":
            command.extend(["--workers", "1"])
        else:
            # Gazebo renders on the same GPU.  Yield between kernels so the
            # benchmark creates measurable contention without starving the
            # simulator into an unrelated localization failure.
            command.extend(["--matrix-size", "256", "--yield-seconds", "0.010"])
        self.load_process = subprocess.Popen(command)

    def activate_profile(self):
        profile = self.arguments.profile
        now = time.monotonic()
        if profile == "external_force":
            with self.lock:
                before = tuple(self.pose[:2])
            wrench = Wrench()
            wrench.force.y = 30.0
            response = self.apply_wrench(
                body_name="qrs_anymal::base_footprint",
                reference_frame="world",
                reference_point=Point(),
                wrench=wrench,
                start_time=rospy.Time(0),
                duration=rospy.Duration(0.10),
            )
            if not response.success:
                raise RuntimeError("external force was rejected: " + response.status_message)
            time.sleep(0.25)
            with self.lock:
                after = tuple(self.pose[:2])
            self.perturbation_evidence["external_force"] = {
                "observed": True,
                "force_newton": 30.0,
                "duration_seconds": 0.10,
                "service_success": True,
                "pose_delta_m": math.hypot(after[0] - before[0], after[1] - before[1]),
            }
        elif profile == "complete_blockage":
            # Inject while the robot is stopped at its first inspection point.
            # This isolates planner-blockage detection/recovery from a moving
            # robot's transient local-costmap update.
            self.wait_for(
                lambda: self.patrol_state in {"ARRIVED", "INSPECT", "NEXT"},
                30.0,
                "first inspection point before complete blockage",
            )
            request_id = self.prefix + "_blockage"
            now = time.monotonic()
            self.activation_wall = now
            self.fault_publisher.publish(
                String(data=json.dumps({"fault_id": "road_blockage", "request_id": request_id}))
            )
            self.wait_for(
                lambda: self.fault_status is not None
                and self.fault_status.get("request_id") == request_id
                and self.fault_status.get("phase") == "started",
                5.0,
                "road-blockage activation",
            )
            self.perturbation_evidence["complete_blockage"] = {
                "observed": True,
                "request_id": request_id,
            }
        elif profile in {"sensor_noise_delay", "sensor_interruption"}:
            duration = 5.0 if profile == "sensor_noise_delay" else 1.0
            self.activation_wall = now if profile == "sensor_interruption" else None
            self.io_publisher.publish(
                String(
                    data=json.dumps(
                        {
                            "profile": profile,
                            "seed": self.arguments.seed,
                            "duration_seconds": duration,
                        }
                    )
                )
            )
            self.wait_for(
                lambda: self.io_status is not None
                and self.io_status.get("profile") == profile
                and self.io_status.get("status") == "started",
                5.0,
                "benchmark I/O activation",
            )
            if profile == "sensor_interruption":
                self.wait_for(
                    lambda: self.io_status is not None
                    and self.io_status.get("status") == "completed",
                    10.0,
                    "sensor-interruption completion",
                )
                self.wait_for(
                    lambda: self.health is not None and not self.health.get("issues", []),
                    10.0,
                    "cleared sensor-interruption issues",
                )
                response = self.recover_system()
                if not response.success:
                    raise RuntimeError("sensor-interruption recovery failed: " + response.message)
                self.wait_for(
                    lambda: self.health is not None
                    and self.health.get("state") == "NORMAL"
                    and self.policy_status is not None
                    and not self.policy_status.get("safe_stop"),
                    12.0,
                    "sensor-interruption normal recovery",
                )
        elif profile in {"cpu_inference_delay", "gpu_inference_delay"}:
            self.policy_publisher.publish(
                String(
                    data=json.dumps(
                        {"profile": profile, "delay_ms": 1.0, "duration_seconds": 4.0}
                    )
                )
            )
            self.wait_for(
                lambda: self.policy_benchmark_status is not None
                and self.policy_benchmark_status.get("profile") == profile
                and self.policy_benchmark_status.get("status") == "started",
                5.0,
                "benchmark inference delay",
            )
            self.start_compute_load()

    def update_dynamic_obstacle(self):
        if self.arguments.profile != "static_dynamic_obstacles":
            return
        name = next(item for item in self.spawned if item.endswith("dynamic_obstacle"))
        y = -0.55 + min(1.10, self.dynamic_moves * 0.025)
        state = ModelState()
        state.model_name = name
        state.reference_frame = "world"
        state.pose.position.x = 1.35
        state.pose.position.y = y
        state.pose.position.z = 0.35
        state.pose.orientation.w = 1.0
        response = self.set_model_state(state)
        if not response.success:
            raise RuntimeError("dynamic obstacle move failed: " + response.status_message)
        with self.lock:
            self.obstacles[name] = (1.35, y, 0.18, 0.18)
            if self.dynamic_moves == 0:
                self.pending_replan.append(time.monotonic())
        self.dynamic_moves += 1

    def finalize_perturbation_evidence(self):
        profile = self.arguments.profile
        if profile == "static_dynamic_obstacles":
            evidence = self.perturbation_evidence["dynamic_obstacle"]
            evidence["move_count"] = self.dynamic_moves
            evidence["observed"] = self.dynamic_moves > 0
        elif profile in {"sensor_noise_delay", "sensor_interruption"}:
            self.wait_for(
                lambda: self.io_status is not None
                and self.io_status.get("status") == "completed",
                10.0,
                "benchmark I/O completion",
            )
            counts = dict(self.io_status.get("message_counts", {}))
            if profile == "sensor_noise_delay":
                self.perturbation_evidence["noise"] = {
                    "observed": int(counts.get("noise_messages", 0)) > 0,
                    "message_count": int(counts.get("noise_messages", 0)),
                    "imu_angular_noise_amplitude_radps": 0.04,
                }
                self.perturbation_evidence["delay"] = {
                    "observed": int(counts.get("delayed_messages", 0)) > 0,
                    "message_count": int(counts.get("delayed_messages", 0)),
                    "scan_delay_seconds": 0.12,
                }
            else:
                self.perturbation_evidence["interruption"] = {
                    "observed": int(counts.get("dropped_messages", 0)) > 0,
                    "message_count": int(counts.get("dropped_messages", 0)),
                    "target": "scan",
                }
        elif profile in {"cpu_inference_delay", "gpu_inference_delay"}:
            if self.load_process is None or self.load_process.wait(timeout=30.0) != 0:
                raise RuntimeError("bounded compute-load process failed")
            load = json.loads(self.load_output.read_text(encoding="utf-8"))
            resource = str(load["resource"]) + "_load"
            self.perturbation_evidence[resource] = {
                "observed": load.get("status") == "completed" and int(load["iterations"]) > 0,
                "iterations": int(load["iterations"]),
                "duration_seconds": float(load["duration_seconds"]),
            }
            with self.lock:
                policy = dict(self.policy_status or {})
            samples = int(policy.get("benchmark_inference_delay_samples", 0))
            self.perturbation_evidence["inference_delay"] = {
                "observed": samples > 0,
                "delay_ms": float(policy.get("benchmark_inference_delay_ms", 0.0)),
                "samples": samples,
            }

    def run(self):
        self.wait_for(
            lambda: self.pose is not None
            and self.policy_status is not None
            and bool(self.policy_status.get("enabled"))
            and self.health is not None
            and self.health.get("state") == "NORMAL"
            and not self.health.get("startup_grace_active", True),
            90.0,
            "healthy benchmark runtime",
        )
        anomaly_counts = self.run_anomaly_check()
        self.prepare_profile()
        self.wait_stable(
            lambda: self.health is not None
            and self.health.get("state") == "NORMAL"
            and not self.health.get("issues", []),
            1.5,
            25.0,
            "normal health after profile preparation",
        )
        with self.lock:
            self.monitoring_active = True
        self.arguments.ready_file.parent.mkdir(parents=True, exist_ok=True)
        self.arguments.ready_file.write_text(
            json.dumps({"status": "ready", "profile": self.arguments.profile}) + "\n",
            encoding="utf-8",
        )
        self.wait_for(
            lambda: self.patrol_state in {"NAVIGATE", "RETRY", "RETURN"}
            and self.local_plan_count > 0
            and self.health is not None
            and self.health.get("state") == "NORMAL",
            45.0,
            "healthy patrol with a local plan",
        )
        self.activate_profile()
        deadline = time.monotonic() + self.arguments.wall_timeout
        last_dynamic = 0.0
        while not rospy.is_shutdown() and time.monotonic() < deadline:
            now = time.monotonic()
            if now - last_dynamic >= 0.10:
                self.update_dynamic_obstacle()
                last_dynamic = now
            if self.arguments.summary.is_file():
                break
            time.sleep(0.05)
        episode_timed_out = not self.arguments.summary.is_file()
        route = load_route(self.arguments.route)
        if episode_timed_out:
            if not self.arguments.progress.is_file():
                raise RuntimeError("patrol progress was not produced before episode timeout")
            progress = json.loads(self.arguments.progress.read_text(encoding="utf-8"))
            progress["state"] = "TIMEOUT"
            progress["failure_reason"] = "episode wall timeout"
            summary = build_mission_summary(route, progress)
            summary["experiment_id"] = "P01-E17"
            summary["episode_timed_out"] = True
        else:
            summary = json.loads(self.arguments.summary.read_text(encoding="utf-8"))
        self.finalize_perturbation_evidence()
        if self.fault_expected:
            observe_until(
                lambda: self.fault_detected and self.fault_recovered,
                15.0,
                shutdown=rospy.is_shutdown,
            )
        if set(self.perturbation_evidence) != set(self.perturbations):
            raise RuntimeError("runtime perturbation evidence does not match the frozen profile")
        if not all(item.get("observed") is True for item in self.perturbation_evidence.values()):
            raise RuntimeError("one or more declared perturbations were not observed")
        wall_duration = max(1.0e-9, time.monotonic() - self.wall_first)
        sim_duration = (
            float(self.simulation_last - self.simulation_first)
            if self.simulation_first is not None and self.simulation_last is not None
            else 0.0
        )
        with self.lock:
            if self.pending_replan:
                self.replanning_latencies.extend(
                    max(0.0, time.monotonic() - item) for item in self.pending_replan
                )
                self.pending_replan = []
            minimum_clearance = self.minimum_clearance
            frequencies = list(self.inference_frequencies)
            resources = copy.deepcopy(self.resource_samples)
        observation = {
            "applied_perturbations": list(self.perturbations),
            "perturbation_evidence": self.perturbation_evidence,
            "fell": self.fell,
            "policy_safe_stop_seen": self.policy_safe_stop_seen,
            "collision": self.collision,
            "minimum_clearance_m": minimum_clearance if minimum_clearance is not None else 20.0,
            "replanning_latencies_seconds": self.replanning_latencies or [0.0],
            "anomaly_counts": anomaly_counts,
            "inference_frequencies_hz": frequencies,
            "real_time_factor": sim_duration / wall_duration,
            "resource_samples": resources,
            "fault_expected": self.fault_expected,
            "fault_detected": self.fault_detected,
            "fault_response_seconds": self.fault_response_seconds,
            "fault_recovered": self.fault_recovered,
        }
        if episode_timed_out:
            with self.lock:
                pose = tuple(self.pose[:2]) if self.pose is not None else None
            index = min(
                max(0, int(progress.get("current_index", 0))),
                len(route["waypoints"]) - 1,
            )
            waypoint = route["waypoints"][index]
            observation["unfinished_checkpoint_error_m"] = (
                math.hypot(pose[0] - float(waypoint["x"]), pose[1] - float(waypoint["y"]))
                if pose is not None
                else 999.0
            )
        identity = {
            "scene": self.arguments.scene,
            "condition": self.arguments.condition,
            "profile": self.arguments.profile,
            "seed": self.arguments.seed,
            "episode": self.arguments.episode,
        }
        result = assemble_episode_result(identity, summary, observation)
        result["runtime_observation"] = {
            "wall_duration_seconds": wall_duration,
            "simulation_duration_seconds": sim_duration,
            "policy_latency_p95_ms": float((self.policy_status or {}).get("policy_latency_p95_ms", 0.0)),
            "minimum_base_height_m": self.minimum_base_height,
            "maximum_tilt_degrees": math.degrees(self.maximum_tilt),
            "episode_timed_out": episode_timed_out,
        }
        self.arguments.output.parent.mkdir(parents=True, exist_ok=True)
        self.arguments.output.write_text(
            json.dumps(result, indent=2, sort_keys=True) + "\n", encoding="utf-8"
        )
        return result


def build_parser():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--protocol", required=True, type=Path)
    parser.add_argument("--perception", required=True, type=Path)
    parser.add_argument("--scene", required=True)
    parser.add_argument("--condition", required=True)
    parser.add_argument("--profile", required=True)
    parser.add_argument("--seed", required=True, type=int)
    parser.add_argument("--episode", required=True, type=int)
    parser.add_argument("--summary", required=True, type=Path)
    parser.add_argument("--progress", required=True, type=Path)
    parser.add_argument("--route", required=True, type=Path)
    parser.add_argument("--ready-file", required=True, type=Path)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--load-script", required=True, type=Path)
    parser.add_argument("--gpu-python", required=True, type=Path)
    parser.add_argument("--wall-timeout", type=float, default=360.0)
    return parser


def main():
    arguments = build_parser().parse_args(rospy.myargv()[1:])
    rospy.init_node("p01_e17_episode_probe", anonymous=True)
    probe = None
    try:
        probe = EpisodeProbe(arguments)
        result = probe.run()
        print(json.dumps(result, sort_keys=True))
        return 0
    except Exception as exc:
        rospy.logerr("E17 episode probe failed: %s", exc)
        return 1
    finally:
        if probe is not None:
            probe.cleanup()


if __name__ == "__main__":
    raise SystemExit(main())
