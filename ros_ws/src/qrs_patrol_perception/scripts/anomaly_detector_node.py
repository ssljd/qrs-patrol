#!/usr/bin/env python3
"""ROS adapter for the replaceable QRS visual anomaly detector."""

import json
import math
from pathlib import Path
import threading

import cv2
from cv_bridge import CvBridge
from gazebo_msgs.msg import ModelStates
import rospy
from sensor_msgs.msg import Image
from std_msgs.msg import String

from qrs_patrol.algorithms.anomaly_detection import (
    NORMAL_CLASS,
    TemporalConfirmer,
    build_event,
    detect_bgr,
    load_protocol,
)


def yaw_from_quaternion(quaternion):
    return math.atan2(
        2.0 * (quaternion.w * quaternion.z + quaternion.x * quaternion.y),
        1.0 - 2.0 * (quaternion.y * quaternion.y + quaternion.z * quaternion.z),
    )


class AnomalyDetectorNode:
    def __init__(self):
        self.protocol = load_protocol(Path(rospy.get_param("~protocol")))
        self.evidence_dir = Path(rospy.get_param("~evidence_dir"))
        self.camera_topic = str(
            rospy.get_param("~camera_topic", "/qrs_anymal/front_camera/rgb/image_raw")
        )
        if self.evidence_dir.exists():
            raise FileExistsError("refusing to overwrite anomaly evidence: " + str(self.evidence_dir))
        self.evidence_dir.mkdir(parents=True)
        settings = self.protocol["detector"]
        self.confirmer = TemporalConfirmer(
            int(settings["temporal_window"]),
            int(settings["minimum_confirmations"]),
            int(settings["release_normal_frames"]),
        )
        self.bridge = CvBridge()
        self.lock = threading.Lock()
        self.robot_pose = None
        self.event_count = 0
        self.events_path = self.evidence_dir / "events.jsonl"
        self.event_publisher = rospy.Publisher(
            "/p01/anomaly_events", String, queue_size=10, latch=True
        )
        self.status_publisher = rospy.Publisher(
            "/p01/anomaly_detection", String, queue_size=1, latch=True
        )
        rospy.Subscriber("/gazebo/model_states", ModelStates, self.model_callback, queue_size=1)
        rospy.Subscriber(
            self.camera_topic, Image, self.image_callback, queue_size=1
        )

    def model_callback(self, message):
        try:
            index = message.name.index("qrs_anymal")
        except ValueError:
            return
        pose = message.pose[index]
        with self.lock:
            self.robot_pose = {
                "x": float(pose.position.x),
                "y": float(pose.position.y),
                "z": float(pose.position.z),
                "yaw": yaw_from_quaternion(pose.orientation),
            }

    def image_callback(self, message):
        image = self.bridge.imgmsg_to_cv2(message, desired_encoding="bgr8")
        result = detect_bgr(image, self.protocol)
        status = {
            "label": result["label"],
            "confidence": result["confidence"],
            "confirmed": False,
        }
        confirmed = self.confirmer.update(result["label"], result["confidence"])
        if confirmed is not None:
            self.event_count += 1
            event_id = "anomaly-{:06d}".format(self.event_count)
            evidence_path = self.evidence_dir / (event_id + ".png")
            annotated = image.copy()
            if result["bounding_box"] is not None:
                x, y, width, height = result["bounding_box"]
                cv2.rectangle(annotated, (x, y), (x + width, y + height), (255, 255, 255), 2)
            cv2.putText(
                annotated,
                "{} {:.2f}".format(result["label"], result["confidence"]),
                (8, 24),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.55,
                (255, 255, 255),
                1,
                cv2.LINE_AA,
            )
            if not cv2.imwrite(str(evidence_path), annotated):
                rospy.logerr("failed to write anomaly evidence: %s", evidence_path)
                return
            with self.lock:
                robot_pose = dict(self.robot_pose) if self.robot_pose is not None else None
            event = build_event(
                event_id,
                result["label"],
                confirmed["confidence"],
                message.header.stamp.to_sec(),
                robot_pose,
                str(evidence_path),
            )
            with self.events_path.open("a", encoding="utf-8") as stream:
                stream.write(json.dumps(event, sort_keys=True) + "\n")
            event_message = String()
            event_message.data = json.dumps(event, sort_keys=True)
            self.event_publisher.publish(event_message)
            status["confirmed"] = True
            status["event_id"] = event_id
        status_message = String()
        status_message.data = json.dumps(status, sort_keys=True)
        self.status_publisher.publish(status_message)


def main():
    rospy.init_node("anomaly_detector")
    try:
        AnomalyDetectorNode()
        rospy.logwarn(
            "Visual anomaly classes are controlled Gazebo proxies and do not represent real hazard detection."
        )
        rospy.spin()
    except Exception as exc:
        rospy.logfatal("anomaly detector failed: %s", exc)
        raise


if __name__ == "__main__":
    main()
