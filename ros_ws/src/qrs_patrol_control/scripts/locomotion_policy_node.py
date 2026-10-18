#!/usr/bin/env python3
"""ROS adapter that drives ANYmal joints from the accepted locomotion policy."""

import json
import math
from pathlib import Path
import threading
import time
from collections import deque

from gazebo_msgs.msg import ContactsState
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
import rospy
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import Float64, Float64MultiArray, String
from std_srvs.srv import SetBool, SetBoolResponse, Trigger, TriggerResponse
import tf2_ros

from qrs_patrol.locomotion.contract import sha256_file
from qrs_patrol.benchmarking.campaign import load_benchmark_protocol, profile_perturbations
from qrs_patrol.locomotion.control import (
    CommandLimits,
    JOINT_NAMES,
    LegVelocityEstimator,
    VelocityLimiter,
    adapt_in_place_turn,
    clamp_joint_targets,
    compensate_translation_deadzone,
    integrate_planar_odometry,
    limit_joint_target_step,
    load_policy_contract,
    ordered_joint_state,
    projected_gravity,
    prioritize_navigation_turn,
    quaternion_rotate,
    quaternion_yaw,
    raw_observation,
    stabilize_navigation_velocity,
)


FOOT_NAMES = ("LF", "LH", "RF", "RH")


def percentile(values, probability):
    if not values:
        return 0.0
    ordered = sorted(values)
    return ordered[int(round((len(ordered) - 1) * probability))]


class LocomotionPolicyNode:
    def __init__(self):
        import torch
        import yaml

        torch.set_num_threads(1)
        self.torch = torch
        self.lock = threading.RLock()
        self.config_path = Path(rospy.get_param("~config"))
        self.policy_path = Path(rospy.get_param("~policy"))
        self.manifest_path = Path(rospy.get_param("~manifest"))
        self.actuator_path = Path(rospy.get_param("~actuator_model"))
        self.config = yaml.safe_load(self.config_path.read_text(encoding="utf-8"))
        if self.config.get("runtime_profile") != "p01-locomotion":
            raise ValueError("locomotion config must identify the p01-locomotion profile")
        self.manifest = load_policy_contract(self.manifest_path, self.policy_path)
        expected_phase = str(self.config["policy"]["expected_policy_source_phase"])
        expected_seed = int(self.config["policy"]["expected_policy_source_seed"])
        expected_checkpoint = str(self.config["policy"]["expected_checkpoint_sha256"])
        expected_actuator = str(self.config["policy"]["expected_actuator_sha256"])
        if (
            str(self.manifest.get("source_phase")) != expected_phase
            or int(self.manifest.get("source_seed", -1)) != expected_seed
            or str(self.manifest.get("checkpoint_sha256")) != expected_checkpoint
        ):
            raise ValueError("policy source does not match the accepted selection")
        if sha256_file(self.actuator_path) != expected_actuator:
            raise ValueError("actuator network does not match the accepted hash")
        self.policy = torch.jit.load(str(self.policy_path), map_location="cpu").eval()
        self.actuator = torch.jit.load(str(self.actuator_path), map_location="cpu").eval()

        interface = self.manifest["interface"]
        self.defaults = tuple(float(value) for value in interface["default_joint_position_rad"])
        self.policy_hz = float(self.config["policy"]["control_frequency_hz"])
        self.actuator_hz = float(self.config["policy"]["actuator_frequency_hz"])
        self.startup_hold_seconds = float(
            self.config["policy"].get("startup_hold_seconds", 2.0)
        )
        if abs(self.policy_hz - 50.0) > 1.0e-9 or self.actuator_hz < self.policy_hz:
            raise ValueError("locomotion requires a 50 Hz policy and a faster actuator loop")
        ratio = self.actuator_hz / self.policy_hz
        if abs(ratio - round(ratio)) > 1.0e-9:
            raise ValueError("actuator frequency must be an integer multiple of policy frequency")
        self.policy_decimation = int(round(ratio))
        self.state_timeout = float(self.config["state"]["timeout_seconds"])
        self.maximum_torque = float(self.config["safety"]["maximum_torque_nm"])
        self.maximum_target_step = float(self.config["safety"]["maximum_target_step_rad"])
        self.maximum_turn_target_step = float(
            self.config["safety"]["maximum_turn_target_step_rad"]
        )
        if not 0.0 < self.maximum_turn_target_step <= self.maximum_target_step:
            raise ValueError(
                "turn joint target step must be positive and no larger than the general limit"
            )
        self.minimum_turning_linear_speed = float(
            self.config["command"]["minimum_turning_linear_speed"]
        )
        self.minimum_translation_speed = float(
            self.config["command"]["minimum_translation_speed"]
        )
        self.turning_activation_speed = float(
            self.config["command"]["turning_activation_speed"]
        )
        self.minimum_turning_angular_speed = float(
            self.config["command"]["minimum_turning_angular_speed"]
        )
        if self.minimum_turning_linear_speed > float(self.config["command"]["maximum"][0]):
            raise ValueError("minimum turning linear speed exceeds the forward speed limit")
        if self.minimum_translation_speed > min(
            float(value) for value in self.config["command"]["maximum"][:2]
        ):
            raise ValueError("minimum translation speed exceeds a planar speed limit")
        if self.minimum_turning_angular_speed > float(
            self.config["command"]["maximum"][2]
        ):
            raise ValueError("minimum turning angular speed exceeds the yaw speed limit")
        self.maximum_joint_velocity = float(
            self.config["safety"]["maximum_joint_velocity_radps"]
        )
        self.maximum_tilt = float(self.config["safety"]["maximum_tilt_rad"])
        self.minimum_base_height = float(
            self.config["safety"]["minimum_base_height_m"]
        )
        self.safety_durations = {
            "joint_velocity_limit": float(
                self.config["safety"]["joint_velocity_violation_seconds"]
            ),
            "tilt_limit": float(
                self.config["safety"]["tilt_violation_seconds"]
            ),
            "base_height_limit": float(
                self.config["safety"]["base_height_violation_seconds"]
            ),
        }
        self.safety_counts = {name: 0 for name in self.safety_durations}
        self.lower_limits = tuple(float(value) for value in self.config["safety"]["joint_lower_rad"])
        self.upper_limits = tuple(float(value) for value in self.config["safety"]["joint_upper_rad"])
        self.lower_level_controller = str(
            rospy.get_param(
                "~lower_level_controller",
                self.config["policy"].get("lower_level_controller", "pd"),
            )
        )
        if self.lower_level_controller not in ("position", "pd", "actuator_network"):
            raise ValueError(
                "lower_level_controller must be position, pd, or actuator_network"
            )
        self.pd_stiffness = tuple(
            float(value) for value in self.config["policy"]["pd_stiffness_nm_per_rad"]
        )
        self.pd_damping = tuple(
            float(value) for value in self.config["policy"]["pd_damping_nm_per_radps"]
        )
        if len(self.pd_stiffness) != 12 or len(self.pd_damping) != 12:
            raise ValueError("locomotion PD gains must contain 12 values")
        self.limiter = VelocityLimiter(CommandLimits.from_mapping(self.config["command"]))
        self.stand_threshold = float(self.config["command"]["stand_threshold"])
        self.velocity_estimator = LegVelocityEstimator(
            float(self.config["state"]["velocity_smoothing"]),
            int(self.config["state"]["minimum_contact_feet"]),
        )

        self.auto_enable_pending = bool(rospy.get_param("~auto_enable", False))
        self.command_topic = str(rospy.get_param("~command_topic", "/p01/cmd_vel_nav"))
        self.joint_state_topic = str(
            rospy.get_param("~joint_state_topic", "/qrs_anymal/joint_states")
        )
        self.imu_topic = str(rospy.get_param("~imu_topic", "/qrs_anymal/imu/data"))
        self.contact_topic_prefix = str(
            rospy.get_param("~contact_topic_prefix", "/qrs_anymal/contacts")
        ).rstrip("/")
        self.benchmark_enabled = bool(rospy.get_param("~benchmark_enabled", False))
        self.benchmark_protocol = None
        self.benchmark_delay_seconds = 0.0
        self.benchmark_delay_until = 0.0
        self.benchmark_delay_samples = 0
        self.benchmark_profile = None
        if self.benchmark_enabled:
            benchmark_path = Path(rospy.get_param("~benchmark_config"))
            self.benchmark_protocol = load_benchmark_protocol(benchmark_path)
        self.enabled = False
        self.safe_stop_active = False
        self.joint_state = None
        self.joint_stamp = rospy.Time(0)
        self.imu = None
        self.imu_stamp = rospy.Time(0)
        self.command = (0.0, 0.0, 0.0)
        self.command_stamp = rospy.Time(0)
        self.contacts = {name: False for name in FOOT_NAMES}
        self.previous_action = (0.0,) * 12
        self.joint_targets = self.defaults
        self.tick_count = 0
        self.policy_timestamps = deque(maxlen=250)
        self.policy_latencies_ms = deque(maxlen=1000)
        self.inference_count = 0
        self.target_clip_count = 0
        self.torque_clip_count = 0
        self.invalid_input_count = 0
        self.contact_count = 0
        self.estimated_base_height = None
        self.command_reason = "command_timeout"
        self.policy_mode = "stand"
        self.last_error = ""
        self.safety_reason = ""
        self.latest_efforts = (0.0,) * 12
        self.odometry_x = 0.0
        self.odometry_y = 0.0
        self.odometry_yaw = 0.0
        self.odometry_last_time = None
        self.initial_imu_yaw = None

        self.actuator_input = torch.zeros(12, 1, 2, dtype=torch.float32)
        self.actuator_hidden = torch.zeros(2, 12, 8, dtype=torch.float32)
        self.actuator_cell = torch.zeros(2, 12, 8, dtype=torch.float32)
        self.tf_buffer = tf2_ros.Buffer(cache_time=rospy.Duration(2.0))
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer)
        self.odometry_tf_broadcaster = tf2_ros.TransformBroadcaster()

        controller_suffix = (
            "position_controller"
            if self.lower_level_controller == "position"
            else "effort_controller"
        )
        self.command_publishers = [
            rospy.Publisher(
                "/qrs_anymal/{}_{}/command".format(name, controller_suffix),
                Float64,
                queue_size=1,
            )
            for name in JOINT_NAMES
        ]
        self.limited_command_publisher = rospy.Publisher(
            "/p01/cmd_vel_limited", Twist, queue_size=1
        )
        self.odometry_publisher = rospy.Publisher(
            "/qrs_anymal/odom", Odometry, queue_size=10
        )
        self.status_publisher = rospy.Publisher(
            "/p01/locomotion/status", String, queue_size=1, latch=True
        )
        self.observation_publisher = rospy.Publisher(
            "/p01/locomotion/raw_observation", Float64MultiArray, queue_size=1
        )
        self.action_publisher = rospy.Publisher(
            "/p01/locomotion/action", Float64MultiArray, queue_size=1
        )
        self.target_publisher = rospy.Publisher(
            "/p01/locomotion/joint_targets", Float64MultiArray, queue_size=1
        )
        self.effort_vector_publisher = rospy.Publisher(
            "/p01/locomotion/joint_efforts", Float64MultiArray, queue_size=1
        )
        self.benchmark_status_publisher = rospy.Publisher(
            "/p01/benchmark/policy_status", String, queue_size=2, latch=True
        )
        rospy.Subscriber(self.command_topic, Twist, self.command_callback, queue_size=1)
        rospy.Subscriber(self.joint_state_topic, JointState, self.joint_callback, queue_size=1)
        rospy.Subscriber(self.imu_topic, Imu, self.imu_callback, queue_size=1)
        if self.benchmark_enabled:
            rospy.Subscriber(
                "/p01/benchmark/policy",
                String,
                self.benchmark_callback,
                queue_size=2,
            )
        for foot in FOOT_NAMES:
            rospy.Subscriber(
                self.contact_topic_prefix + "/" + foot,
                ContactsState,
                lambda message, name=foot: self.contact_callback(name, message),
                queue_size=1,
            )
        rospy.Service("/p01/locomotion/enable", SetBool, self.enable_callback)
        rospy.Service("/p01/locomotion/reset", Trigger, self.reset_callback)
        rospy.Service("/p01/safe_stop", Trigger, self.safe_stop_callback)
        self.control_timer = rospy.Timer(
            rospy.Duration(1.0 / self.actuator_hz), self.control_callback
        )
        self.status_timer = rospy.Timer(rospy.Duration(0.2), self.status_callback)

    def reset_runtime(self, reset_targets=True):
        self.previous_action = (0.0,) * 12
        if reset_targets:
            self.joint_targets = self.defaults
        self.policy_mode = "stand"
        self.limiter.reset()
        self.velocity_estimator.reset()
        # Inference-mode recurrent outputs cannot be modified in place later.
        # Recreate ordinary state tensors whenever the controller is reset.
        self.actuator_hidden = self.torch.zeros(2, 12, 8, dtype=self.torch.float32)
        self.actuator_cell = self.torch.zeros(2, 12, 8, dtype=self.torch.float32)
        for name in self.safety_counts:
            self.safety_counts[name] = 0
        self.policy_timestamps.clear()
        self.policy_latencies_ms.clear()
        self.last_error = ""

    def enable_callback(self, request):
        with self.lock:
            if request.data:
                self.reset_runtime()
                self.auto_enable_pending = False
                self.enabled = True
                self.safe_stop_active = False
                self.safety_reason = ""
                message = "locomotion policy enabled"
            else:
                self.auto_enable_pending = False
                self.enabled = False
                self.safe_stop_active = False
                self.reset_runtime()
                message = "locomotion policy disabled; default stance requested"
        return SetBoolResponse(success=True, message=message)

    def reset_callback(self, _request):
        with self.lock:
            self.reset_runtime()
            self.auto_enable_pending = False
            self.safe_stop_active = False
            self.safety_reason = ""
        return TriggerResponse(success=True, message="locomotion history and actuator state reset")

    def safe_stop_callback(self, _request):
        with self.lock:
            self.enabled = False
            self.auto_enable_pending = False
            self.safe_stop_active = True
            # Preserve the current joint target here.  The policy loop ramps it
            # to the default stance with the same per-cycle limit used during
            # locomotion, avoiding a destabilizing target discontinuity.
            self.reset_runtime(reset_targets=False)
            self.safety_reason = "service_request"
        return TriggerResponse(success=True, message="safe stop active; command zero and default stance requested")

    def command_callback(self, message):
        with self.lock:
            self.command = (float(message.linear.x), float(message.linear.y), float(message.angular.z))
            self.command_stamp = rospy.Time.now()

    def benchmark_callback(self, message):
        with self.lock:
            try:
                command = json.loads(message.data)
                profile = str(command["profile"])
                perturbations = profile_perturbations(self.benchmark_protocol, profile, "C4")
                if "inference_delay" not in perturbations:
                    raise ValueError("benchmark profile does not declare inference_delay")
                delay_ms = float(command.get("delay_ms", 4.0))
                duration_seconds = float(command.get("duration_seconds", 20.0))
                if delay_ms <= 0.0 or delay_ms > 10.0:
                    raise ValueError("benchmark inference delay must be in (0, 10] ms")
                if duration_seconds <= 0.0 or duration_seconds > 180.0:
                    raise ValueError("benchmark duration must be in (0, 180] seconds")
                self.benchmark_profile = profile
                self.benchmark_delay_seconds = delay_ms / 1000.0
                self.benchmark_delay_until = time.monotonic() + duration_seconds
                self.benchmark_delay_samples = 0
                payload = {
                    "status": "started",
                    "profile": profile,
                    "applied_perturbations": ["inference_delay"],
                    "delay_ms": delay_ms,
                    "duration_seconds": duration_seconds,
                }
            except (KeyError, TypeError, ValueError) as exc:
                payload = {"status": "rejected", "error": str(exc)}
            self.benchmark_status_publisher.publish(
                String(data=json.dumps(payload, sort_keys=True))
            )

    def joint_callback(self, message):
        with self.lock:
            self.joint_state = message
            self.joint_stamp = rospy.Time.now()

    def imu_callback(self, message):
        with self.lock:
            self.imu = message
            self.imu_stamp = rospy.Time.now()

    def contact_callback(self, name, message):
        with self.lock:
            self.contacts[name] = bool(message.states)

    def foot_positions(self):
        positions = {}
        for foot in FOOT_NAMES:
            try:
                transform = self.tf_buffer.lookup_transform(
                    "base", foot + "_FOOT", rospy.Time(0), rospy.Duration(0.005)
                )
            except (tf2_ros.LookupException, tf2_ros.ConnectivityException, tf2_ros.ExtrapolationException):
                continue
            translation = transform.transform.translation
            positions[foot] = (translation.x, translation.y, translation.z)
        return positions

    def publish_limited_command(self, values):
        message = Twist()
        message.linear.x, message.linear.y, message.angular.z = values
        self.limited_command_publisher.publish(message)

    def publish_leg_odometry(
        self, stamp, base_velocity, angular_velocity, sensor_orientation
    ):
        sensor_yaw = quaternion_yaw(sensor_orientation)
        if self.initial_imu_yaw is None:
            self.initial_imu_yaw = sensor_yaw
        absolute_yaw = math.atan2(
            math.sin(sensor_yaw - self.initial_imu_yaw),
            math.cos(sensor_yaw - self.initial_imu_yaw),
        )
        if self.odometry_last_time is None:
            self.odometry_last_time = stamp
            self.odometry_yaw = absolute_yaw
        else:
            dt = max(0.0, min(0.1, (stamp - self.odometry_last_time).to_sec()))
            yaw_delta = math.atan2(
                math.sin(absolute_yaw - self.odometry_yaw),
                math.cos(absolute_yaw - self.odometry_yaw),
            )
            self.odometry_x, self.odometry_y, self.odometry_yaw = (
                integrate_planar_odometry(
                    (self.odometry_x, self.odometry_y, self.odometry_yaw),
                    base_velocity,
                    yaw_delta / dt if dt > 0.0 else 0.0,
                    dt,
                )
            )
            self.odometry_yaw = absolute_yaw
            self.odometry_last_time = stamp

        odometry = Odometry()
        odometry.header.stamp = stamp
        odometry.header.frame_id = "odom"
        odometry.child_frame_id = "base_footprint"
        odometry.pose.pose.position.x = self.odometry_x
        odometry.pose.pose.position.y = self.odometry_y
        odometry.pose.pose.orientation.z = math.sin(self.odometry_yaw / 2.0)
        odometry.pose.pose.orientation.w = math.cos(self.odometry_yaw / 2.0)
        odometry.pose.covariance[0] = 0.04
        odometry.pose.covariance[7] = 0.04
        odometry.pose.covariance[35] = 0.03
        odometry.twist.twist.linear.x = base_velocity[0]
        odometry.twist.twist.linear.y = base_velocity[1]
        odometry.twist.twist.linear.z = base_velocity[2]
        odometry.twist.twist.angular.x = angular_velocity[0]
        odometry.twist.twist.angular.y = angular_velocity[1]
        odometry.twist.twist.angular.z = angular_velocity[2]
        odometry.twist.covariance[0] = 0.04
        odometry.twist.covariance[7] = 0.04
        odometry.twist.covariance[35] = 0.03
        self.odometry_publisher.publish(odometry)

        transform = TransformStamped()
        transform.header = odometry.header
        transform.child_frame_id = odometry.child_frame_id
        transform.transform.translation.x = self.odometry_x
        transform.transform.translation.y = self.odometry_y
        transform.transform.rotation = odometry.pose.pose.orientation
        self.odometry_tf_broadcaster.sendTransform(transform)

    def imu_measurements_in_base(self, imu):
        sensor_frame = imu.header.frame_id or "imu_link"
        transform = self.tf_buffer.lookup_transform(
            "base", sensor_frame, rospy.Time(0), rospy.Duration(0.005)
        )
        rotation = transform.transform.rotation
        base_from_sensor = (rotation.x, rotation.y, rotation.z, rotation.w)
        sensor_orientation = (
            imu.orientation.x,
            imu.orientation.y,
            imu.orientation.z,
            imu.orientation.w,
        )
        sensor_angular_velocity = (
            imu.angular_velocity.x,
            imu.angular_velocity.y,
            imu.angular_velocity.z,
        )
        return (
            quaternion_rotate(base_from_sensor, sensor_angular_velocity),
            quaternion_rotate(
                base_from_sensor, projected_gravity(sensor_orientation)
            ),
        )

    def update_policy(self, now, positions, velocities, imu, joint_age, imu_age):
        if joint_age > self.state_timeout or imu_age > self.state_timeout:
            self.invalid_input_count += 1
            self.latch_safe_stop("state_timeout")
            return
        try:
            angular_velocity, gravity = self.imu_measurements_in_base(imu)
        except (
            tf2_ros.LookupException,
            tf2_ros.ConnectivityException,
            tf2_ros.ExtrapolationException,
        ):
            self.invalid_input_count += 1
            self.latch_safe_stop("imu_tf_unavailable")
            return
        command_age = (now - self.command_stamp).to_sec() if self.command_stamp != rospy.Time(0) else float("inf")
        limited, self.command_reason = self.limiter.step(
            self.command, command_age, 1.0 / self.policy_hz
        )
        if not self.enabled or self.safe_stop_active:
            limited = (0.0, 0.0, 0.0)
            self.limiter.reset()
        limited, turn_priority_active = prioritize_navigation_turn(
            limited,
            self.turning_activation_speed,
            self.minimum_turning_linear_speed,
            self.minimum_turning_angular_speed,
        )
        translation_deadzone_active = False
        turn_arc_active = False
        if not turn_priority_active:
            limited, translation_deadzone_active = compensate_translation_deadzone(
                limited,
                self.stand_threshold,
                self.minimum_translation_speed,
            )
            limited, turn_arc_active = adapt_in_place_turn(
                limited,
                self.stand_threshold,
                self.minimum_turning_linear_speed,
            )
        if turn_priority_active and self.command_reason == "active":
            self.command_reason = "active_turn_priority"
        elif turn_arc_active and self.command_reason == "active":
            self.command_reason = "active_turn_arc"
        elif translation_deadzone_active and self.command_reason == "active":
            self.command_reason = "active_translation_deadzone"
        self.publish_limited_command(limited)
        feet = self.foot_positions()
        base_velocity, self.contact_count = self.velocity_estimator.update(
            now.to_sec(), feet, self.contacts, angular_velocity
        )
        odometry_velocity = stabilize_navigation_velocity(
            base_velocity, limited, self.stand_threshold
        )
        self.publish_leg_odometry(
            now,
            odometry_velocity,
            angular_velocity,
            (
                imu.orientation.x,
                imu.orientation.y,
                imu.orientation.z,
                imu.orientation.w,
            ),
        )
        contacted_heights = [
            -feet[name][2]
            for name in FOOT_NAMES
            if self.contacts.get(name, False) and name in feet
        ]
        if contacted_heights:
            estimated_height = sum(contacted_heights) / len(contacted_heights)
            self.estimated_base_height = estimated_height
            self.update_safety_condition(
                "base_height_limit", estimated_height < self.minimum_base_height
            )
        else:
            self.estimated_base_height = None
            self.update_safety_condition("base_height_limit", False)
        try:
            observation = raw_observation(
                base_velocity,
                angular_velocity,
                gravity,
                limited,
                positions,
                velocities,
                self.previous_action,
            )
            observation_tensor = self.torch.tensor(
                [observation], dtype=self.torch.float32
            )
            started = time.perf_counter_ns()
            benchmark_delay_active = (
                self.benchmark_enabled
                and time.monotonic() <= self.benchmark_delay_until
                and self.benchmark_delay_seconds > 0.0
            )
            if benchmark_delay_active:
                time.sleep(self.benchmark_delay_seconds)
                self.benchmark_delay_samples += 1
            with self.torch.inference_mode():
                action_tensor = self.policy(observation_tensor)
            elapsed_ms = (time.perf_counter_ns() - started) / 1.0e6
            action = tuple(float(value) for value in action_tensor[0].tolist())
            if not all(math.isfinite(value) for value in action):
                raise ValueError("policy returned NaN or Inf")
            raw_targets = tuple(
                default + 0.5 * value
                for default, value in zip(self.defaults, action)
            )
            bounded, clipped = clamp_joint_targets(
                raw_targets, self.lower_limits, self.upper_limits
            )
            target_step = (
                self.maximum_turn_target_step
                if turn_priority_active
                or turn_arc_active
                or abs(limited[2]) >= self.stand_threshold
                else self.maximum_target_step
            )
            stepped = limit_joint_target_step(
                self.joint_targets, bounded, target_step
            )
            stand_requested = max(abs(value) for value in limited) < self.stand_threshold
            if self.enabled and not self.safe_stop_active and not stand_requested:
                self.target_clip_count += clipped + sum(
                    a != b for a, b in zip(bounded, stepped)
                )
                self.joint_targets = stepped
                self.previous_action = action
                self.policy_mode = "locomotion"
            else:
                self.joint_targets = limit_joint_target_step(
                    self.joint_targets, self.defaults, self.maximum_target_step
                )
                self.previous_action = (0.0,) * 12
                self.policy_mode = "stand"
            self.policy_latencies_ms.append(elapsed_ms)
            self.policy_timestamps.append(now.to_sec())
            self.inference_count += 1
            self.last_error = ""
            self.observation_publisher.publish(Float64MultiArray(data=observation))
            self.action_publisher.publish(Float64MultiArray(data=action))
            self.target_publisher.publish(Float64MultiArray(data=self.joint_targets))
        except (RuntimeError, ValueError) as exc:
            error = str(exc)
            self.invalid_input_count += 1
            self.enabled = False
            self.safe_stop_active = True
            self.reset_runtime()
            self.last_error = error
            self.safety_reason = "policy_error"

    def latch_safe_stop(self, reason):
        if not self.enabled or self.safe_stop_active:
            return
        self.enabled = False
        self.safe_stop_active = True
        self.safety_reason = str(reason)
        self.last_error = str(reason)
        self.previous_action = (0.0,) * 12
        self.limiter.reset()

    def update_safety_condition(self, reason, active):
        if not self.enabled or self.safe_stop_active:
            self.safety_counts[reason] = 0
            return
        if active:
            self.safety_counts[reason] += 1
        else:
            self.safety_counts[reason] = 0
        required = max(1, int(math.ceil(self.safety_durations[reason] * self.policy_hz)))
        if self.safety_counts[reason] >= required:
            self.latch_safe_stop(reason)

    def check_safety(self, positions, velocities, imu):
        del positions
        self.update_safety_condition(
            "joint_velocity_limit",
            any(abs(value) > self.maximum_joint_velocity for value in velocities),
        )
        try:
            _, gravity = self.imu_measurements_in_base(imu)
        except (
            tf2_ros.LookupException,
            tf2_ros.ConnectivityException,
            tf2_ros.ExtrapolationException,
        ):
            self.latch_safe_stop("imu_tf_unavailable")
            return
        tilt = math.acos(max(-1.0, min(1.0, -gravity[2])))
        self.update_safety_condition("tilt_limit", tilt > self.maximum_tilt)

    def update_actuator(self, positions, velocities, state_fresh):
        if self.lower_level_controller == "position":
            efforts = (0.0,) * 12
            commands = self.joint_targets if state_fresh else positions
        elif not state_fresh:
            efforts = (0.0,) * 12
            commands = efforts
        elif self.lower_level_controller == "pd":
            raw_efforts = tuple(
                stiffness * (target - position) - damping * velocity
                for target, position, velocity, stiffness, damping in zip(
                    self.joint_targets,
                    positions,
                    velocities,
                    self.pd_stiffness,
                    self.pd_damping,
                )
            )
            efforts = tuple(
                max(-self.maximum_torque, min(self.maximum_torque, value))
                for value in raw_efforts
            )
            self.torque_clip_count += sum(
                raw != bounded for raw, bounded in zip(raw_efforts, efforts)
            )
            commands = efforts
        else:
            self.actuator_input[:, 0, 0] = self.torch.tensor(
                [target - position for target, position in zip(self.joint_targets, positions)]
            )
            self.actuator_input[:, 0, 1] = self.torch.tensor(velocities)
            with self.torch.inference_mode():
                torque_tensor, states = self.actuator(
                    self.actuator_input, (self.actuator_hidden, self.actuator_cell)
                )
            self.actuator_hidden, self.actuator_cell = states
            raw_efforts = tuple(float(value) for value in torque_tensor.tolist())
            if not all(math.isfinite(value) for value in raw_efforts):
                efforts = (0.0,) * 12
                self.invalid_input_count += 1
                self.safe_stop_active = True
                self.enabled = False
                self.last_error = "actuator network returned NaN or Inf"
                self.safety_reason = "actuator_error"
            else:
                efforts = tuple(
                    max(-self.maximum_torque, min(self.maximum_torque, value))
                    for value in raw_efforts
                )
                self.torque_clip_count += sum(a != b for a, b in zip(raw_efforts, efforts))
            commands = efforts
        self.latest_efforts = efforts
        for publisher, command in zip(self.command_publishers, commands):
            publisher.publish(Float64(data=command))
        self.effort_vector_publisher.publish(Float64MultiArray(data=efforts))

    def control_callback(self, _event):
        now = rospy.Time.now()
        with self.lock:
            self.tick_count += 1
            joint_state = self.joint_state
            imu = self.imu
            joint_age = (now - self.joint_stamp).to_sec() if joint_state is not None else float("inf")
            imu_age = (now - self.imu_stamp).to_sec() if imu is not None else float("inf")
            if joint_state is None:
                self.update_actuator((0.0,) * 12, (0.0,) * 12, False)
                return
            try:
                positions, velocities = ordered_joint_state(
                    joint_state.name, joint_state.position, joint_state.velocity
                )
            except ValueError as exc:
                self.last_error = str(exc)
                self.invalid_input_count += 1
                self.update_actuator((0.0,) * 12, (0.0,) * 12, False)
                return
            if (
                self.auto_enable_pending
                and now.to_sec() >= self.startup_hold_seconds
                and joint_age <= self.state_timeout
                and imu_age <= self.state_timeout
            ):
                self.reset_runtime()
                self.enabled = True
                self.auto_enable_pending = False
                self.safe_stop_active = False
                self.safety_reason = ""
            if self.tick_count % self.policy_decimation == 0 and imu is not None:
                if joint_age <= self.state_timeout and imu_age <= self.state_timeout:
                    self.check_safety(positions, velocities, imu)
                self.update_policy(now, positions, velocities, imu, joint_age, imu_age)
            self.update_actuator(positions, velocities, joint_age <= self.state_timeout)

    def status_callback(self, _event):
        now = rospy.Time.now()
        with self.lock:
            if len(self.policy_timestamps) >= 2:
                duration = self.policy_timestamps[-1] - self.policy_timestamps[0]
                frequency = (len(self.policy_timestamps) - 1) / duration if duration > 0.0 else 0.0
            else:
                frequency = 0.0
            status = {
                "schema_version": 1,
                "enabled": self.enabled,
                "auto_enable_pending": self.auto_enable_pending,
                "safe_stop": self.safe_stop_active,
                "safety_reason": self.safety_reason,
                "lower_level_controller": self.lower_level_controller,
                "policy_sha256": self.manifest["policy_sha256"],
                "inference_count": self.inference_count,
                "policy_frequency_hz": frequency,
                "policy_latency_p95_ms": percentile(self.policy_latencies_ms, 0.95),
                "joint_state_age_seconds": (now - self.joint_stamp).to_sec() if self.joint_state is not None else None,
                "imu_age_seconds": (now - self.imu_stamp).to_sec() if self.imu is not None else None,
                "contact_feet": self.contact_count,
                "estimated_base_height_m": self.estimated_base_height,
                "odometry_x_m": self.odometry_x,
                "odometry_y_m": self.odometry_y,
                "odometry_yaw_rad": self.odometry_yaw,
                "command_reason": self.command_reason,
                "policy_mode": self.policy_mode,
                "target_clip_count": self.target_clip_count,
                "torque_clip_count": self.torque_clip_count,
                "invalid_input_count": self.invalid_input_count,
                "last_error": self.last_error,
                "benchmark_profile": self.benchmark_profile,
                "benchmark_inference_delay_active": time.monotonic()
                <= self.benchmark_delay_until,
                "benchmark_inference_delay_ms": self.benchmark_delay_seconds * 1000.0,
                "benchmark_inference_delay_samples": self.benchmark_delay_samples,
            }
        self.status_publisher.publish(String(data=json.dumps(status, sort_keys=True)))


def main():
    rospy.init_node("locomotion_policy")
    try:
        LocomotionPolicyNode()
        rospy.logwarn(
            "PPO locomotion control is active. Gazebo truth is excluded from policy inputs; "
            "the base velocity comes from contacted-foot leg odometry."
        )
        rospy.spin()
    except Exception as exc:
        rospy.logfatal("locomotion policy node failed: %s", exc)
        raise


if __name__ == "__main__":
    main()
