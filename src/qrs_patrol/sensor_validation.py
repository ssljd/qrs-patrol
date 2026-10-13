"""P01 E10 live and rosbag-replay validation for TF, time and sensors."""

from __future__ import annotations

import argparse
from collections import defaultdict
import json
import math
from pathlib import Path
import statistics
import struct
import sys
import time
from typing import Any, DefaultDict, Dict, Iterable, List, Mapping, Optional, Sequence, Tuple


def percentile(values: Sequence[float], fraction: float) -> float:
    if not values:
        raise ValueError("percentile requires at least one value")
    ordered = sorted(float(value) for value in values)
    position = fraction * (len(ordered) - 1)
    lower = int(math.floor(position))
    upper = int(math.ceil(position))
    if lower == upper:
        return ordered[lower]
    weight = position - lower
    return ordered[lower] * (1.0 - weight) + ordered[upper] * weight


def summarize_timestamps(
    stamps: Sequence[float], delays: Sequence[float]
) -> Dict[str, float]:
    if len(stamps) < 2:
        raise ValueError("timestamp summary requires at least two messages")
    span = float(stamps[-1]) - float(stamps[0])
    if span <= 0.0:
        frequency = 0.0
    else:
        frequency = (len(stamps) - 1) / span
    regressions = sum(
        current < previous for previous, current in zip(stamps, stamps[1:])
    )
    finite_delays = [float(value) for value in delays if math.isfinite(value)]
    if not finite_delays:
        raise ValueError("timestamp summary requires finite delays")
    window = max(1, len(finite_delays) // 4)
    delay_growth = statistics.median(finite_delays[-window:]) - statistics.median(
        finite_delays[:window]
    )
    return {
        "message_count": len(stamps),
        "stamp_span_seconds": span,
        "frequency_hz": frequency,
        "timestamp_regressions": regressions,
        "delay_p95_seconds": percentile(finite_delays, 0.95),
        "delay_growth_seconds": delay_growth,
    }


def analyze_tf_graph(edges: Iterable[Tuple[str, str]]) -> Dict[str, Any]:
    parents: DefaultDict[str, set] = defaultdict(set)
    nodes = set()
    for parent, child in edges:
        if not parent or not child:
            continue
        nodes.update((parent, child))
        parents[child].add(parent)
    duplicate_parents = {
        child: sorted(parent_set)
        for child, parent_set in parents.items()
        if len(parent_set) > 1
    }
    roots = sorted(nodes - set(parents))
    cycle_nodes = set()
    visiting = set()
    visited = set()

    def visit(frame: str, trail: Tuple[str, ...]) -> None:
        if frame in visiting:
            cycle_nodes.update(trail[trail.index(frame):])
            return
        if frame in visited:
            return
        visiting.add(frame)
        for parent in parents.get(frame, ()):
            visit(parent, trail + (parent,))
        visiting.remove(frame)
        visited.add(frame)

    for start in nodes:
        visit(start, (start,))
    return {
        "frame_count": len(nodes),
        "edge_count": sum(len(value) for value in parents.values()),
        "roots": roots,
        "duplicate_parents": duplicate_parents,
        "cycle_frames": sorted(cycle_nodes),
    }


def quaternion_angle(a: Sequence[float], b: Sequence[float]) -> float:
    dot = abs(sum(float(x) * float(y) for x, y in zip(a, b)))
    return 2.0 * math.acos(min(1.0, max(-1.0, dot)))


def rotate_vector(quaternion: Sequence[float], vector: Sequence[float]) -> Tuple[float, float, float]:
    x, y, z, w = (float(value) for value in quaternion)
    vx, vy, vz = (float(value) for value in vector)
    tx = 2.0 * (y * vz - z * vy)
    ty = 2.0 * (z * vx - x * vz)
    tz = 2.0 * (x * vy - y * vx)
    return (
        vx + w * tx + (y * tz - z * ty),
        vy + w * ty + (z * tx - x * tz),
        vz + w * tz + (x * ty - y * tx),
    )


def _stamp(message: Any) -> float:
    if hasattr(message, "header"):
        return float(message.header.stamp.to_sec())
    return float(message.clock.to_sec())


class RosCollector:
    def __init__(self, topics: Mapping[str, Mapping[str, Any]]) -> None:
        import rospy
        from nav_msgs.msg import Path as RosPath
        from rosgraph_msgs.msg import Clock
        from sensor_msgs.msg import Image, Imu, JointState, LaserScan, PointCloud2
        from tf2_msgs.msg import TFMessage

        types = {
            "clock": Clock,
            "joint_state": JointState,
            "imu": Imu,
            "scan": LaserScan,
            "rgb": Image,
            "depth": Image,
            "point_cloud": PointCloud2,
            "path": RosPath,
        }
        self.stamps: DefaultDict[str, List[float]] = defaultdict(list)
        self.delays: DefaultDict[str, List[float]] = defaultdict(list)
        self.latest: Dict[str, Any] = {}
        self.tf_edges = set()
        self.tf_samples: DefaultDict[Tuple[str, str], List[Tuple[Tuple[float, ...], Tuple[float, ...]]]] = defaultdict(list)
        self.subscribers = []
        for topic, specification in topics.items():
            kind = str(specification["kind"])
            self.subscribers.append(
                rospy.Subscriber(topic, types[kind], self._topic_callback, callback_args=topic, queue_size=200)
            )
        self.subscribers.append(rospy.Subscriber("/tf", TFMessage, self._tf_callback, queue_size=500))
        self.subscribers.append(rospy.Subscriber("/tf_static", TFMessage, self._tf_callback, queue_size=100))

    def _topic_callback(self, message: Any, topic: str) -> None:
        import rospy

        stamp = _stamp(message)
        now = float(rospy.Time.now().to_sec())
        self.stamps[topic].append(stamp)
        self.delays[topic].append(max(0.0, now - stamp))
        self.latest[topic] = message

    def _tf_callback(self, message: Any) -> None:
        for transform in message.transforms:
            parent = transform.header.frame_id.lstrip("/")
            child = transform.child_frame_id.lstrip("/")
            translation = transform.transform.translation
            rotation = transform.transform.rotation
            edge = (parent, child)
            self.tf_edges.add(edge)
            self.tf_samples[edge].append(
                (
                    (translation.x, translation.y, translation.z),
                    (rotation.x, rotation.y, rotation.z, rotation.w),
                )
            )


def _tf_jump_metrics(samples: Mapping[Tuple[str, str], Sequence[Any]]) -> Dict[str, float]:
    maximum_translation = 0.0
    maximum_rotation = 0.0
    for transforms in samples.values():
        for previous, current in zip(transforms, transforms[1:]):
            previous_translation, previous_rotation = previous
            current_translation, current_rotation = current
            maximum_translation = max(
                maximum_translation,
                math.sqrt(sum((a - b) ** 2 for a, b in zip(previous_translation, current_translation))),
            )
            maximum_rotation = max(maximum_rotation, quaternion_angle(previous_rotation, current_rotation))
    return {
        "maximum_translation_jump_m": maximum_translation,
        "maximum_rotation_jump_rad": maximum_rotation,
    }


def _depth_at_center(message: Any) -> float:
    row = int(message.height) // 2
    column = int(message.width) // 2
    offset = row * int(message.step) + column * (4 if message.encoding == "32FC1" else 2)
    if message.encoding == "32FC1":
        return float(struct.unpack_from("<f" if not message.is_bigendian else ">f", message.data, offset)[0])
    if message.encoding in ("16UC1", "mono16"):
        raw = struct.unpack_from("<H" if not message.is_bigendian else ">H", message.data, offset)[0]
        return float(raw) / 1000.0
    raise ValueError("unsupported depth encoding: " + str(message.encoding))


def _sensor_semantics(collector: RosCollector, thresholds: Mapping[str, float]) -> Tuple[Dict[str, Any], Dict[str, bool]]:
    from sensor_msgs import point_cloud2

    scan = collector.latest["/qrs_anymal/scan"]
    center_index = min(
        range(len(scan.ranges)),
        key=lambda index: abs(float(scan.angle_min) + index * float(scan.angle_increment)),
    )
    sector = [
        float(value)
        for value in scan.ranges[max(0, center_index - 2): center_index + 3]
        if math.isfinite(float(value))
    ]
    forward_scan = min(sector) if sector else math.inf
    depth = _depth_at_center(collector.latest["/qrs_anymal/front_camera/depth/image_raw"])
    cloud = collector.latest["/qrs_anymal/front_camera/depth/points"]
    cloud_depths = [
        float(point[2])
        for point in point_cloud2.read_points(cloud, field_names=("x", "y", "z"), skip_nans=True)
        if math.isfinite(float(point[2])) and float(point[2]) > 0.0
    ]
    rgb = collector.latest["/qrs_anymal/front_camera/rgb/image_raw"]
    path = collector.latest["/qrs_anymal/e10_reference_path"]
    metrics = {
        "forward_scan_range_m": forward_scan,
        "center_depth_m": depth,
        "point_cloud_valid_points": len(cloud_depths),
        "point_cloud_minimum_forward_depth_m": min(cloud_depths) if cloud_depths else math.inf,
        "rgb_dimensions": [int(rgb.width), int(rgb.height)],
        "depth_dimensions": [int(collector.latest["/qrs_anymal/front_camera/depth/image_raw"].width), int(collector.latest["/qrs_anymal/front_camera/depth/image_raw"].height)],
        "path_pose_count": len(path.poses),
    }
    checks = {
        "scan_faces_forward_landmark": thresholds["minimum_forward_obstacle_range_m"] <= forward_scan <= thresholds["maximum_forward_obstacle_range_m"],
        "depth_faces_forward_landmark": math.isfinite(depth) and thresholds["minimum_forward_depth_m"] <= depth <= thresholds["maximum_forward_depth_m"],
        "point_cloud_faces_forward": bool(cloud_depths) and thresholds["minimum_point_cloud_forward_depth_m"] <= min(cloud_depths) <= thresholds["maximum_point_cloud_forward_depth_m"],
        "rgb_depth_dimensions_match": metrics["rgb_dimensions"] == metrics["depth_dimensions"] == [320, 240],
        "reference_path_available": len(path.poses) >= 2,
    }
    return metrics, checks


def _publisher_map() -> Dict[str, List[str]]:
    import rosgraph

    publishers, _, _ = rosgraph.Master("/qrs_e10_sensor_validation").getSystemState()
    return {topic: sorted(nodes) for topic, nodes in publishers}


def run(config_path: Path, output_path: Path, mode: str) -> Dict[str, Any]:
    if output_path.exists():
        raise FileExistsError("E10 output already exists: " + str(output_path))
    config = json.loads(config_path.read_text(encoding="utf-8"))
    thresholds = config["thresholds"]

    import rospy
    import tf2_ros

    rospy.init_node("qrs_e10_sensor_validation", anonymous=True)
    if not bool(rospy.get_param("/use_sim_time", False)):
        raise RuntimeError("E10 requires /use_sim_time=true")
    collector = RosCollector(config["topics"])
    tf_buffer = tf2_ros.Buffer(cache_time=rospy.Duration(30.0))
    tf_listener = tf2_ros.TransformListener(tf_buffer)
    duration = float(config["sample_seconds"] if mode == "live" else config["replay_sample_seconds"])
    started = time.monotonic()
    observed_publishers: DefaultDict[str, set] = defaultdict(set)
    next_publisher_sample = started
    while time.monotonic() - started < duration and not rospy.is_shutdown():
        if time.monotonic() >= next_publisher_sample:
            for topic, nodes in _publisher_map().items():
                observed_publishers[topic].update(nodes)
            next_publisher_sample = time.monotonic() + 0.5
        time.sleep(0.05)

    missing = sorted(set(config["topics"]) - set(collector.latest))
    if missing:
        raise RuntimeError("E10 did not receive topics: " + ", ".join(missing))
    topic_metrics = {}
    topic_checks = {}
    tolerance = float(thresholds["maximum_frequency_tolerance_fraction"])
    for topic, specification in config["topics"].items():
        summary = summarize_timestamps(collector.stamps[topic], collector.delays[topic])
        topic_metrics[topic] = summary
        checks = {
            "minimum_messages": summary["message_count"] >= int(thresholds["minimum_messages_per_topic"]),
            "timestamps_monotonic": summary["timestamp_regressions"] <= int(thresholds["maximum_timestamp_regressions"]),
            "delay_bounded": summary["delay_p95_seconds"] <= float(
                specification.get(
                    "maximum_delay_p95_seconds",
                    thresholds["maximum_delay_p95_seconds"],
                )
            ),
            "delay_not_growing": summary["delay_growth_seconds"] <= float(thresholds["maximum_delay_growth_seconds"]),
        }
        if "minimum_hz" in specification:
            checks["frequency"] = (
                float(specification["minimum_hz"]) * (1.0 - tolerance)
                <= summary["frequency_hz"]
                <= float(specification["maximum_hz"]) * (1.0 + tolerance)
            )
        topic_checks[topic] = checks

    graph = analyze_tf_graph(collector.tf_edges)
    jumps = _tf_jump_metrics(collector.tf_samples)
    publishers = {
        topic: sorted(nodes) for topic, nodes in observed_publishers.items()
    }
    transforms = {}
    for frame in config["sensor_frames"]:
        transform = tf_buffer.lookup_transform("base_link", frame, rospy.Time(0), rospy.Duration(2.0))
        q = transform.transform.rotation
        transforms[frame] = {
            "translation": [transform.transform.translation.x, transform.transform.translation.y, transform.transform.translation.z],
            "rotation_xyzw": [q.x, q.y, q.z, q.w],
        }
    optical_forward = rotate_vector(transforms["camera_depth_optical_frame"]["rotation_xyzw"], (0.0, 0.0, 1.0))
    semantic_metrics, semantic_checks = _sensor_semantics(collector, thresholds)
    tf_checks = {
        "single_expected_root": graph["roots"] == [config["expected_tf_root"]],
        "no_cycles": not graph["cycle_frames"],
        "no_duplicate_parents": not graph["duplicate_parents"],
        "no_translation_jumps": jumps["maximum_translation_jump_m"] <= float(thresholds["maximum_tf_translation_jump_m"]),
        "no_rotation_jumps": jumps["maximum_rotation_jump_rad"] <= float(thresholds["maximum_tf_rotation_jump_rad"]),
        "single_tf_publisher": len(publishers.get("/tf", [])) == 1,
        "single_tf_static_publisher": len(publishers.get("/tf_static", [])) == 1,
        "camera_optical_axis_faces_robot_forward": optical_forward[0] >= 0.999 and abs(optical_forward[1]) <= 0.001 and abs(optical_forward[2]) <= 0.001,
    }
    acceptance = {
        "topics": all(all(checks.values()) for checks in topic_checks.values()),
        "tf": all(tf_checks.values()),
        "sensor_directions": all(semantic_checks.values()),
    }
    report = {
        "experiment_id": config["experiment_id"],
        "mode": mode,
        "execution_status": "succeeded",
        "evaluator_status": "passed" if all(acceptance.values()) else "failed",
        "sample_wall_seconds": time.monotonic() - started,
        "topic_metrics": topic_metrics,
        "topic_checks": topic_checks,
        "tf_graph": graph,
        "tf_jumps": jumps,
        "tf_publishers": {topic: publishers.get(topic, []) for topic in ("/tf", "/tf_static")},
        "sensor_transforms": transforms,
        "camera_optical_forward_in_base_link": optical_forward,
        "sensor_metrics": semantic_metrics,
        "tf_checks": tf_checks,
        "sensor_checks": semantic_checks,
        "acceptance": acceptance,
        "thresholds": thresholds,
    }
    output_path.parent.mkdir(parents=True, exist_ok=True)
    output_path.write_text(json.dumps(report, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    return report


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", required=True, type=Path)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--mode", choices=("live", "replay"), default="live")
    args = parser.parse_args(argv)
    try:
        report = run(args.config, args.output, args.mode)
    except (FileExistsError, KeyError, OSError, RuntimeError, ValueError) as exc:
        print(json.dumps({"status": "error", "error": str(exc)}), file=sys.stderr)
        return 1
    print(json.dumps(report, sort_keys=True))
    return 0 if report["evaluator_status"] == "passed" else 1


if __name__ == "__main__":
    raise SystemExit(main())
