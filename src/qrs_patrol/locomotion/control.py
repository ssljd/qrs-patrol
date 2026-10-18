"""Pure helpers for the E15 ROS/Gazebo locomotion integration boundary."""

from __future__ import annotations

from dataclasses import dataclass
import json
import math
from pathlib import Path
from typing import Any, Dict, Mapping, Optional, Sequence, Tuple

from qrs_patrol.locomotion.contract import sha256_file


JOINT_NAMES = (
    "LF_HAA", "LF_HFE", "LF_KFE",
    "LH_HAA", "LH_HFE", "LH_KFE",
    "RF_HAA", "RF_HFE", "RF_KFE",
    "RH_HAA", "RH_HFE", "RH_KFE",
)


def _finite_vector(values: Sequence[float], count: int, name: str) -> Tuple[float, ...]:
    if len(values) != count:
        raise ValueError("{} must contain {} values".format(name, count))
    result = tuple(float(value) for value in values)
    if not all(math.isfinite(value) for value in result):
        raise ValueError(name + " contains NaN or Inf")
    return result


def load_policy_contract(manifest_path: Path, policy_path: Path) -> Dict[str, Any]:
    manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
    if manifest.get("experiment_id") != "P01-E08":
        raise ValueError("E15 requires a P01-E08 policy manifest")
    interface = manifest.get("interface", {})
    if int(interface.get("raw_observation_count", 0)) != 48:
        raise ValueError("E15 requires the frozen 48-value observation interface")
    if int(interface.get("action_count", 0)) != 12:
        raise ValueError("E15 requires the frozen 12-value action interface")
    if tuple(interface.get("joint_order", ())) != JOINT_NAMES:
        raise ValueError("E15 joint order differs from the frozen E08 contract")
    if float(interface.get("control_frequency_hz", 0.0)) != 50.0:
        raise ValueError("E15 requires the frozen 50 Hz policy")
    expected_hash = str(manifest.get("policy_sha256", ""))
    if not expected_hash or sha256_file(policy_path) != expected_hash:
        raise ValueError("E15 policy checksum does not match the E08 manifest")
    _finite_vector(interface.get("default_joint_position_rad", ()), 12, "default positions")
    return manifest


def quaternion_inverse_rotate(
    quaternion_xyzw: Sequence[float], vector_xyz: Sequence[float]
) -> Tuple[float, float, float]:
    """Rotate a world-frame vector into the body frame."""

    x, y, z, w = _finite_vector(quaternion_xyzw, 4, "quaternion")
    vx, vy, vz = _finite_vector(vector_xyz, 3, "vector")
    norm = math.sqrt(x * x + y * y + z * z + w * w)
    if norm < 1.0e-9:
        raise ValueError("quaternion norm is zero")
    x, y, z, w = x / norm, y / norm, z / norm, w / norm
    # q^-1 * [v, 0] * q, expanded without an external geometry dependency.
    tx = 2.0 * (-y * vz + z * vy)
    ty = 2.0 * (-z * vx + x * vz)
    tz = 2.0 * (-x * vy + y * vx)
    return (
        vx + w * tx + (-y * tz + z * ty),
        vy + w * ty + (-z * tx + x * tz),
        vz + w * tz + (-x * ty + y * tx),
    )


def quaternion_rotate(
    quaternion_xyzw: Sequence[float], vector_xyz: Sequence[float]
) -> Tuple[float, float, float]:
    """Rotate a vector by a unit quaternion into its parent frame."""

    x, y, z, w = _finite_vector(quaternion_xyzw, 4, "quaternion")
    vx, vy, vz = _finite_vector(vector_xyz, 3, "vector")
    norm = math.sqrt(x * x + y * y + z * z + w * w)
    if norm < 1.0e-9:
        raise ValueError("quaternion norm is zero")
    x, y, z, w = x / norm, y / norm, z / norm, w / norm
    tx = 2.0 * (y * vz - z * vy)
    ty = 2.0 * (z * vx - x * vz)
    tz = 2.0 * (x * vy - y * vx)
    return (
        vx + w * tx + (y * tz - z * ty),
        vy + w * ty + (z * tx - x * tz),
        vz + w * tz + (x * ty - y * tx),
    )


def quaternion_yaw(quaternion_xyzw: Sequence[float]) -> float:
    x, y, z, w = _finite_vector(quaternion_xyzw, 4, "quaternion")
    norm = math.sqrt(x * x + y * y + z * z + w * w)
    if norm < 1.0e-9:
        raise ValueError("quaternion norm is zero")
    x, y, z, w = x / norm, y / norm, z / norm, w / norm
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def projected_gravity(quaternion_xyzw: Sequence[float]) -> Tuple[float, float, float]:
    return quaternion_inverse_rotate(quaternion_xyzw, (0.0, 0.0, -1.0))


def ordered_joint_state(
    names: Sequence[str], positions: Sequence[float], velocities: Sequence[float]
) -> Tuple[Tuple[float, ...], Tuple[float, ...]]:
    if len(names) != len(positions) or len(names) != len(velocities):
        raise ValueError("joint state names, positions, and velocities must align")
    records = {}
    for name, position, velocity in zip(names, positions, velocities):
        if name in records:
            raise ValueError("duplicate joint state: " + name)
        records[str(name)] = (float(position), float(velocity))
    missing = [name for name in JOINT_NAMES if name not in records]
    if missing:
        raise ValueError("joint state is missing: " + ", ".join(missing))
    ordered_positions = _finite_vector(
        [records[name][0] for name in JOINT_NAMES], 12, "joint positions"
    )
    ordered_velocities = _finite_vector(
        [records[name][1] for name in JOINT_NAMES], 12, "joint velocities"
    )
    return ordered_positions, ordered_velocities


def raw_observation(
    base_linear_velocity: Sequence[float],
    base_angular_velocity: Sequence[float],
    gravity: Sequence[float],
    command: Sequence[float],
    joint_positions: Sequence[float],
    joint_velocities: Sequence[float],
    previous_action: Sequence[float],
) -> Tuple[float, ...]:
    observation = (
        _finite_vector(base_linear_velocity, 3, "base linear velocity")
        + _finite_vector(base_angular_velocity, 3, "base angular velocity")
        + _finite_vector(gravity, 3, "projected gravity")
        + _finite_vector(command, 3, "velocity command")
        + _finite_vector(joint_positions, 12, "joint positions")
        + _finite_vector(joint_velocities, 12, "joint velocities")
        + _finite_vector(previous_action, 12, "previous action")
    )
    if len(observation) != 48:
        raise AssertionError("E15 observation assembly did not produce 48 values")
    return observation


@dataclass(frozen=True)
class CommandLimits:
    maximum: Tuple[float, float, float]
    acceleration: Tuple[float, float, float]
    timeout_seconds: float

    @classmethod
    def from_mapping(cls, value: Mapping[str, Any]) -> "CommandLimits":
        maximum = _finite_vector(value["maximum"], 3, "command maximum")
        acceleration = _finite_vector(value["acceleration"], 3, "command acceleration")
        timeout = float(value["timeout_seconds"])
        if any(item <= 0.0 for item in maximum + acceleration) or timeout <= 0.0:
            raise ValueError("command limits and timeout must be positive")
        return cls(maximum, acceleration, timeout)


class VelocityLimiter:
    """Clamp velocity and acceleration and turn stale/invalid input into zero."""

    def __init__(self, limits: CommandLimits):
        self.limits = limits
        self.value = (0.0, 0.0, 0.0)

    def reset(self) -> None:
        self.value = (0.0, 0.0, 0.0)

    def step(
        self,
        command: Optional[Sequence[float]],
        command_age_seconds: float,
        dt_seconds: float,
    ) -> Tuple[Tuple[float, float, float], str]:
        if dt_seconds <= 0.0 or not math.isfinite(dt_seconds):
            raise ValueError("velocity limiter dt must be finite and positive")
        reason = "active"
        try:
            desired = _finite_vector(command or (0.0, 0.0, 0.0), 3, "command")
        except ValueError:
            desired = (0.0, 0.0, 0.0)
            reason = "invalid_command"
        if not math.isfinite(command_age_seconds) or command_age_seconds > self.limits.timeout_seconds:
            desired = (0.0, 0.0, 0.0)
            reason = "command_timeout"
        clamped = tuple(
            max(-limit, min(limit, value))
            for value, limit in zip(desired, self.limits.maximum)
        )
        next_value = []
        for current, target, acceleration in zip(
            self.value, clamped, self.limits.acceleration
        ):
            delta = max(-acceleration * dt_seconds, min(acceleration * dt_seconds, target - current))
            next_value.append(current + delta)
        self.value = tuple(next_value)
        return self.value, reason


class LegVelocityEstimator:
    """Estimate body linear velocity from stationary contacted feet in base frame."""

    def __init__(self, smoothing: float, minimum_contacts: int):
        if not 0.0 < smoothing <= 1.0:
            raise ValueError("velocity smoothing must be in (0, 1]")
        if minimum_contacts < 1 or minimum_contacts > 4:
            raise ValueError("minimum contacts must be between 1 and 4")
        self.smoothing = smoothing
        self.minimum_contacts = minimum_contacts
        self.previous_time: Optional[float] = None
        self.previous_positions: Dict[str, Tuple[float, float, float]] = {}
        self.velocity = (0.0, 0.0, 0.0)

    def reset(self) -> None:
        self.previous_time = None
        self.previous_positions = {}
        self.velocity = (0.0, 0.0, 0.0)

    def update(
        self,
        timestamp: float,
        foot_positions: Mapping[str, Sequence[float]],
        contacts: Mapping[str, bool],
        angular_velocity: Sequence[float],
    ) -> Tuple[Tuple[float, float, float], int]:
        omega = _finite_vector(angular_velocity, 3, "angular velocity")
        current = {
            str(name): _finite_vector(position, 3, "foot position")
            for name, position in foot_positions.items()
        }
        if self.previous_time is None:
            self.previous_time = float(timestamp)
            self.previous_positions = current
            return self.velocity, 0
        dt = float(timestamp) - self.previous_time
        estimates = []
        if 1.0e-4 <= dt <= 0.2:
            for name, position in current.items():
                if not contacts.get(name, False) or name not in self.previous_positions:
                    continue
                previous = self.previous_positions[name]
                relative = tuple((position[index] - previous[index]) / dt for index in range(3))
                cross = (
                    omega[1] * position[2] - omega[2] * position[1],
                    omega[2] * position[0] - omega[0] * position[2],
                    omega[0] * position[1] - omega[1] * position[0],
                )
                estimates.append(tuple(-relative[index] - cross[index] for index in range(3)))
        self.previous_time = float(timestamp)
        self.previous_positions = current
        if len(estimates) >= self.minimum_contacts:
            measured = tuple(sum(value[index] for value in estimates) / len(estimates) for index in range(3))
            self.velocity = tuple(
                (1.0 - self.smoothing) * old + self.smoothing * new
                for old, new in zip(self.velocity, measured)
            )
        else:
            self.velocity = tuple(value * 0.95 for value in self.velocity)
        return self.velocity, len(estimates)


def clamp_joint_targets(
    targets: Sequence[float], lower: Sequence[float], upper: Sequence[float]
) -> Tuple[Tuple[float, ...], int]:
    values = _finite_vector(targets, 12, "joint targets")
    lower_values = _finite_vector(lower, 12, "joint lower limits")
    upper_values = _finite_vector(upper, 12, "joint upper limits")
    if any(low >= high for low, high in zip(lower_values, upper_values)):
        raise ValueError("each joint lower limit must be below its upper limit")
    clipped = tuple(max(low, min(high, value)) for value, low, high in zip(values, lower_values, upper_values))
    return clipped, sum(value != bounded for value, bounded in zip(values, clipped))


def limit_joint_target_step(
    previous: Sequence[float], targets: Sequence[float], maximum_step: float
) -> Tuple[float, ...]:
    """Move every joint target toward its destination without discontinuities."""

    previous_values = _finite_vector(previous, 12, "previous joint targets")
    target_values = _finite_vector(targets, 12, "joint targets")
    step = float(maximum_step)
    if not math.isfinite(step) or step <= 0.0:
        raise ValueError("maximum joint target step must be finite and positive")
    return tuple(
        current + max(-step, min(step, target - current))
        for current, target in zip(previous_values, target_values)
    )


def command_is_in_place_turn(
    command: Sequence[float], motion_threshold: float
) -> bool:
    linear_x, linear_y, angular_z = _finite_vector(command, 3, "command")
    if not math.isfinite(motion_threshold) or motion_threshold <= 0.0:
        raise ValueError("motion threshold must be positive")
    return (
        max(abs(linear_x), abs(linear_y)) < motion_threshold
        and abs(angular_z) >= motion_threshold
    )


def adapt_in_place_turn(
    command: Sequence[float],
    motion_threshold: float,
    minimum_turning_linear_speed: float,
) -> Tuple[Tuple[float, float, float], bool]:
    """Convert an unstable zero-radius turn into a small forward arc."""

    values = _finite_vector(command, 3, "command")
    speed = float(minimum_turning_linear_speed)
    if not math.isfinite(speed) or speed <= 0.0:
        raise ValueError("minimum turning linear speed must be finite and positive")
    if not command_is_in_place_turn(values, motion_threshold):
        return values, False
    return (speed, values[1], values[2]), True


def prioritize_navigation_turn(
    command: Sequence[float],
    activation_speed: float,
    maximum_turning_linear_speed: float,
    minimum_turning_angular_speed: float,
) -> Tuple[Tuple[float, float, float], bool]:
    """Convert a low-speed mixed DWA command into a stable turning arc."""

    values = _finite_vector(command, 3, "command")
    activation = float(activation_speed)
    linear = float(maximum_turning_linear_speed)
    angular = float(minimum_turning_angular_speed)
    if not all(math.isfinite(item) and item > 0.0 for item in (activation, linear, angular)):
        raise ValueError("turn prioritization speeds must be finite and positive")
    if abs(values[2]) < activation or max(abs(values[0]), abs(values[1])) > 2.0 * linear:
        return values, False
    planar_speed = math.hypot(values[0], values[1])
    if planar_speed > 1.0e-9:
        scale = max(1.0, linear / planar_speed)
        linear_x = values[0] * scale
        linear_y = values[1] * scale
    else:
        # The frozen policy needs a small arc to make a zero-radius turn
        # observable.  Use forward only when the planner supplied no
        # translational direction at all.
        linear_x = linear
        linear_y = 0.0
    return (
        linear_x,
        linear_y,
        math.copysign(max(abs(values[2]), angular), values[2]),
    ), True


def compensate_translation_deadzone(
    command: Sequence[float],
    motion_threshold: float,
    minimum_translation_speed: float,
) -> Tuple[Tuple[float, float, float], bool]:
    """Lift small non-zero planar commands above the learned gait deadzone."""

    values = list(_finite_vector(command, 3, "command"))
    minimum = float(minimum_translation_speed)
    if not math.isfinite(minimum) or minimum <= motion_threshold:
        raise ValueError("minimum translation speed must exceed the motion threshold")
    active = False
    for index in (0, 1):
        if motion_threshold <= abs(values[index]) < minimum:
            values[index] = math.copysign(minimum, values[index])
            active = True
    return tuple(values), active


def integrate_planar_odometry(
    pose_xy_yaw: Sequence[float],
    body_velocity_xyz: Sequence[float],
    yaw_rate: float,
    dt_seconds: float,
) -> Tuple[float, float, float]:
    """Integrate body-frame leg velocity and IMU yaw rate in the odom frame."""

    x, y, yaw = _finite_vector(pose_xy_yaw, 3, "odometry pose")
    velocity = _finite_vector(body_velocity_xyz, 3, "body velocity")
    rate = float(yaw_rate)
    dt = float(dt_seconds)
    if not math.isfinite(rate):
        raise ValueError("yaw rate contains NaN or Inf")
    if not math.isfinite(dt) or dt < 0.0:
        raise ValueError("odometry dt must be finite and non-negative")
    midpoint_yaw = yaw + 0.5 * rate * dt
    x += (
        math.cos(midpoint_yaw) * velocity[0]
        - math.sin(midpoint_yaw) * velocity[1]
    ) * dt
    y += (
        math.sin(midpoint_yaw) * velocity[0]
        + math.cos(midpoint_yaw) * velocity[1]
    ) * dt
    yaw = math.atan2(math.sin(yaw + rate * dt), math.cos(yaw + rate * dt))
    return x, y, yaw


def stabilize_navigation_velocity(
    estimated_velocity_xyz: Sequence[float],
    command_xyz: Sequence[float],
    motion_threshold: float,
) -> Tuple[float, float, float]:
    """Reject contact-slip components that contradict a non-holonomic command.

    Contact-foot translation is not observable during a commanded turn when all
    stance feet slip together. IMU heading remains observable, so translation is
    held while the odometry integrator applies the measured yaw.
    """

    velocity = list(_finite_vector(estimated_velocity_xyz, 3, "estimated velocity"))
    command = _finite_vector(command_xyz, 3, "command")
    if not math.isfinite(motion_threshold) or motion_threshold <= 0.0:
        raise ValueError("motion threshold must be positive")
    # A holonomic gait can translate while steering.  Suppress translation
    # only for a true zero-radius turn; clearing it for every mixed angular
    # command makes move_base believe that lateral/forward progress stopped.
    if command_is_in_place_turn(command, motion_threshold):
        return (0.0, 0.0, 0.0)
    for index in (0, 1):
        if abs(command[index]) < motion_threshold:
            velocity[index] = 0.0
        elif velocity[index] * command[index] < 0.0:
            velocity[index] = 0.0
    velocity[2] = 0.0
    return tuple(velocity)
