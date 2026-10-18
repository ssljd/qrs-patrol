"""P01 E11 M0 mapping, localization and trajectory validation."""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import statistics
import sys
import time
from typing import Any, Dict, List, Mapping, Optional, Sequence, Tuple


def normalize_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def quaternion_to_yaw(x: float, y: float, z: float, w: float) -> float:
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def yaw_to_quaternion(yaw: float) -> Tuple[float, float, float, float]:
    return (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))


def summarize_pose_errors(samples: Sequence[Mapping[str, float]]) -> Dict[str, float]:
    if not samples:
        raise ValueError("pose error summary requires samples")
    position_errors = [
        math.hypot(sample["estimated_x"] - sample["truth_x"], sample["estimated_y"] - sample["truth_y"])
        for sample in samples
    ]
    heading_errors = [
        abs(normalize_angle(sample["estimated_yaw"] - sample["truth_yaw"]))
        for sample in samples
    ]
    return {
        "sample_count": len(samples),
        "mean_position_error_m": statistics.mean(position_errors),
        "maximum_position_error_m": max(position_errors),
        "mean_heading_error_deg": math.degrees(statistics.mean(heading_errors)),
        "maximum_heading_error_deg": math.degrees(max(heading_errors)),
    }


def _read_pgm(path: Path) -> Tuple[int, int, int, bytes]:
    data = path.read_bytes()
    tokens: List[bytes] = []
    index = 0
    while len(tokens) < 4:
        while index < len(data) and data[index:index + 1].isspace():
            index += 1
        if index < len(data) and data[index:index + 1] == b"#":
            while index < len(data) and data[index:index + 1] not in (b"\n", b"\r"):
                index += 1
            continue
        start = index
        while index < len(data) and not data[index:index + 1].isspace():
            index += 1
        tokens.append(data[start:index])
    magic, width_raw, height_raw, maximum_raw = tokens
    width, height, maximum = int(width_raw), int(height_raw), int(maximum_raw)
    if index >= len(data) or not data[index:index + 1].isspace():
        raise ValueError("PGM header is missing the pixel-data separator")
    if data[index:index + 2] == b"\r\n":
        index += 2
    else:
        index += 1
    if magic == b"P5":
        pixels = data[index:index + width * height]
    elif magic == b"P2":
        pixels = bytes(int(value) for value in data[index:].split())
    else:
        raise ValueError("unsupported PGM magic: " + magic.decode("ascii", errors="replace"))
    if len(pixels) != width * height:
        raise ValueError("PGM pixel count does not match dimensions")
    return width, height, maximum, pixels


def audit_saved_map(map_yaml: Path, thresholds: Mapping[str, float]) -> Dict[str, Any]:
    import yaml

    metadata = yaml.safe_load(map_yaml.read_text(encoding="utf-8"))
    image_path = Path(str(metadata["image"]))
    if not image_path.is_absolute():
        image_path = map_yaml.parent / image_path
    width, height, maximum, pixels = _read_pgm(image_path)
    occupied = sum(value <= 50 for value in pixels)
    free = sum(value >= 250 for value in pixels)
    unknown = len(pixels) - occupied - free
    known = occupied + free
    checks = {
        "dimensions_nonzero": width > 0 and height > 0,
        "resolution_positive": float(metadata["resolution"]) > 0.0,
        "known_area": known >= int(thresholds["minimum_known_map_cells"]),
        "occupied_structure": occupied >= int(thresholds["minimum_occupied_map_cells"]),
        "contains_unknown_boundary": unknown > 0,
    }
    return {
        "map_yaml": str(map_yaml),
        "image": str(image_path),
        "width": width,
        "height": height,
        "maximum_pixel_value": maximum,
        "resolution_m_per_cell": float(metadata["resolution"]),
        "known_cells": known,
        "occupied_cells": occupied,
        "free_cells": free,
        "unknown_cells": unknown,
        "checks": checks,
        "evaluator_status": "passed" if all(checks.values()) else "failed",
    }


class NavigationProbe:
    def __init__(self, config: Mapping[str, Any]) -> None:
        import rospy
        import tf2_ros
        from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
        from nav_msgs.msg import OccupancyGrid, Odometry
        from sensor_msgs.msg import LaserScan

        self.config = config
        self.truth = None
        self.estimate = None
        self.scan = None
        self.map_message = None
        self.tf_buffer = tf2_ros.Buffer(cache_time=rospy.Duration(30.0))
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer)
        topics = config["topics"]
        self.command_publisher = rospy.Publisher(topics["command"], Twist, queue_size=1)
        self.initial_pose_publisher = rospy.Publisher("/initialpose", PoseWithCovarianceStamped, queue_size=1)
        self.subscribers = [
            rospy.Subscriber(topics["ground_truth"], Odometry, self._truth_callback, queue_size=20),
            rospy.Subscriber(topics["scan"], LaserScan, self._scan_callback, queue_size=5),
            rospy.Subscriber(topics["amcl_pose"], PoseWithCovarianceStamped, self._estimate_callback, queue_size=20),
            rospy.Subscriber(topics["map"], OccupancyGrid, self._map_callback, queue_size=1),
        ]

    def _truth_callback(self, message: Any) -> None:
        self.truth = message

    def _estimate_callback(self, message: Any) -> None:
        self.estimate = message

    def _scan_callback(self, message: Any) -> None:
        self.scan = message

    def _map_callback(self, message: Any) -> None:
        self.map_message = message

    def wait_for(self, attributes: Sequence[str], timeout: float = 30.0) -> None:
        import rospy

        started = time.monotonic()
        while time.monotonic() - started < timeout and not rospy.is_shutdown():
            if all(getattr(self, attribute) is not None for attribute in attributes):
                return
            time.sleep(0.05)
        missing = [attribute for attribute in attributes if getattr(self, attribute) is None]
        raise RuntimeError("timed out waiting for: " + ", ".join(missing))

    def stop(self) -> None:
        from geometry_msgs.msg import Twist

        self.command_publisher.publish(Twist())
        time.sleep(0.25)

    def reset(self) -> None:
        import rospy
        from std_srvs.srv import Empty

        service = "/qrs_anymal/e11/reset_pose"
        rospy.wait_for_service(service, timeout=10.0)
        rospy.ServiceProxy(service, Empty)()
        self.stop()
        time.sleep(0.75)

    def publish_initial_pose(self, x: float, y: float, yaw: float) -> None:
        import rospy
        from geometry_msgs.msg import PoseWithCovarianceStamped

        message = PoseWithCovarianceStamped()
        message.header.stamp = rospy.Time.now()
        message.header.frame_id = self.config["frames"]["map"]
        message.pose.pose.position.x = x
        message.pose.pose.position.y = y
        qx, qy, qz, qw = yaw_to_quaternion(yaw)
        message.pose.pose.orientation.x = qx
        message.pose.pose.orientation.y = qy
        message.pose.pose.orientation.z = qz
        message.pose.pose.orientation.w = qw
        message.pose.covariance[0] = 0.04
        message.pose.covariance[7] = 0.04
        message.pose.covariance[35] = math.radians(10.0) ** 2
        self.initial_pose_publisher.publish(message)

    def poses(self) -> Tuple[Dict[str, float], Dict[str, float]]:
        if self.truth is None or self.estimate is None:
            raise RuntimeError("truth and estimate are required")
        truth_pose = self.truth.pose.pose
        estimate_pose = self.estimate.pose.pose
        truth = {
            "x": float(truth_pose.position.x),
            "y": float(truth_pose.position.y),
            "yaw": quaternion_to_yaw(truth_pose.orientation.x, truth_pose.orientation.y, truth_pose.orientation.z, truth_pose.orientation.w),
        }
        estimate = {
            "x": float(estimate_pose.position.x),
            "y": float(estimate_pose.position.y),
            "yaw": quaternion_to_yaw(estimate_pose.orientation.x, estimate_pose.orientation.y, estimate_pose.orientation.z, estimate_pose.orientation.w),
        }
        return truth, estimate

    def validate_tf_chain(self) -> Dict[str, Any]:
        import rospy

        transforms = {}
        for parent, child in (("map", "odom"), ("odom", "base_footprint"), ("map", "base_footprint")):
            transform = self.tf_buffer.lookup_transform(
                parent, child, rospy.Time(0), rospy.Duration(3.0)
            )
            transforms[parent + "_to_" + child] = {
                "stamp": transform.header.stamp.to_sec(),
                "translation": [
                    transform.transform.translation.x,
                    transform.transform.translation.y,
                    transform.transform.translation.z,
                ],
            }
        return transforms

    def run_actions(self, actions: Sequence[Mapping[str, float]], collect: bool) -> List[Dict[str, float]]:
        import rospy
        from geometry_msgs.msg import Twist

        samples: List[Dict[str, float]] = []
        for action in actions:
            command = Twist()
            command.linear.x = float(action["linear_x"])
            command.angular.z = float(action["angular_z"])
            started = time.monotonic()
            while time.monotonic() - started < float(action["duration_seconds"]) and not rospy.is_shutdown():
                self.command_publisher.publish(command)
                if collect and self.truth is not None and self.estimate is not None:
                    truth, estimate = self.poses()
                    samples.append(
                        {
                            "truth_x": truth["x"], "truth_y": truth["y"], "truth_yaw": truth["yaw"],
                            "estimated_x": estimate["x"], "estimated_y": estimate["y"], "estimated_yaw": estimate["yaw"],
                        }
                    )
                time.sleep(0.1)
        self.stop()
        return samples


def run_exploration(config: Mapping[str, Any], output_path: Path) -> Dict[str, Any]:
    import rospy

    rospy.init_node("qrs_e11_mapping_exploration", anonymous=True)
    probe = NavigationProbe(config)
    probe.wait_for(("truth", "scan", "map_message"))
    probe.reset()
    started = time.monotonic()
    probe.run_actions(config["mapping_actions"], collect=False)
    map_message = probe.map_message
    tf_chain = probe.validate_tf_chain()
    known = sum(value >= 0 for value in map_message.data)
    report = {
        "experiment_id": config["experiment_id"],
        "mode": "mapping_exploration",
        "execution_status": "succeeded",
        "duration_seconds": time.monotonic() - started,
        "published_map_width": int(map_message.info.width),
        "published_map_height": int(map_message.info.height),
        "published_known_cells": known,
        "tf_chain": tf_chain,
    }
    output_path.write_text(json.dumps(report, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    return report


def run_localization(config: Mapping[str, Any], output_path: Path) -> Dict[str, Any]:
    import rospy

    rospy.init_node("qrs_e11_localization_validation", anonymous=True)
    probe = NavigationProbe(config)
    probe.wait_for(("truth", "estimate", "scan", "map_message"), timeout=45.0)
    thresholds = config["thresholds"]
    route_reports = {}
    all_samples: List[Mapping[str, float]] = []
    for name, actions in config["routes"].items():
        probe.reset()
        truth, _ = probe.poses()
        probe.publish_initial_pose(truth["x"], truth["y"], truth["yaw"])
        time.sleep(2.0)
        samples = probe.run_actions(actions, collect=True)
        summary = summarize_pose_errors(samples)
        summary["minimum_samples_passed"] = summary["sample_count"] >= int(thresholds["minimum_route_samples"])
        route_reports[name] = summary
        all_samples.extend(samples)

    relocalization = []
    spin_actions = [{"linear_x": 0.0, "angular_z": 0.8, "duration_seconds": 4.0}]
    for offset in config["relocalization_offsets"]:
        probe.reset()
        truth, _ = probe.poses()
        probe.publish_initial_pose(
            truth["x"] + float(offset["x_m"]),
            truth["y"] + float(offset["y_m"]),
            truth["yaw"] + math.radians(float(offset["yaw_deg"])),
        )
        time.sleep(0.5)
        probe.run_actions(spin_actions, collect=False)
        time.sleep(1.0)
        truth, estimate = probe.poses()
        position_error = math.hypot(estimate["x"] - truth["x"], estimate["y"] - truth["y"])
        heading_error = abs(math.degrees(normalize_angle(estimate["yaw"] - truth["yaw"])))
        passed = position_error <= float(thresholds["relocalization_position_tolerance_m"]) and heading_error <= float(thresholds["relocalization_heading_tolerance_deg"])
        relocalization.append({
            "requested_offset": dict(offset),
            "position_error_m": position_error,
            "heading_error_deg": heading_error,
            "passed": passed,
        })

    overall = summarize_pose_errors(all_samples)
    success_rate = sum(item["passed"] for item in relocalization) / len(relocalization)
    tf_chain = probe.validate_tf_chain()
    checks = {
        "all_routes_sampled": all(item["minimum_samples_passed"] for item in route_reports.values()),
        "mean_position_error": overall["mean_position_error_m"] <= float(thresholds["maximum_mean_position_error_m"]),
        "mean_heading_error": overall["mean_heading_error_deg"] <= float(thresholds["maximum_mean_heading_error_deg"]),
        "relocalization_success_rate": success_rate >= float(thresholds["minimum_relocalization_success_rate"]),
        "map_received": probe.map_message.info.width > 0 and probe.map_message.info.height > 0,
        "complete_tf_chain": set(tf_chain) == {
            "map_to_odom", "odom_to_base_footprint", "map_to_base_footprint"
        },
    }
    report = {
        "experiment_id": config["experiment_id"],
        "mode": "localization",
        "execution_status": "succeeded",
        "evaluator_status": "passed" if all(checks.values()) else "failed",
        "routes": route_reports,
        "overall": overall,
        "relocalization_trials": relocalization,
        "relocalization_success_rate": success_rate,
        "tf_chain": tf_chain,
        "checks": checks,
        "thresholds": thresholds,
        "capability_boundary": "M0 uses bounded noisy simulator truth odometry; M1 legged state estimation is not claimed.",
    }
    output_path.write_text(json.dumps(report, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    return report


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mode", choices=("explore", "localize", "map-audit"), required=True)
    parser.add_argument("--config", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--map-yaml", type=Path)
    args = parser.parse_args(argv)
    if args.output.exists():
        print(json.dumps({"status": "error", "error": "output already exists: " + str(args.output)}), file=sys.stderr)
        return 1
    try:
        config = json.loads(args.config.read_text(encoding="utf-8"))
        args.output.parent.mkdir(parents=True, exist_ok=True)
        if args.mode == "explore":
            report = run_exploration(config, args.output)
        elif args.mode == "localize":
            report = run_localization(config, args.output)
        else:
            if args.map_yaml is None:
                raise ValueError("--map-yaml is required for map-audit")
            report = audit_saved_map(args.map_yaml, config["thresholds"])
            args.output.write_text(json.dumps(report, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    except (KeyError, OSError, RuntimeError, ValueError) as exc:
        print(json.dumps({"status": "error", "error": str(exc)}), file=sys.stderr)
        return 1
    print(json.dumps(report, sort_keys=True))
    return 0 if report.get("evaluator_status", "passed") == "passed" else 1


if __name__ == "__main__":
    raise SystemExit(main())
