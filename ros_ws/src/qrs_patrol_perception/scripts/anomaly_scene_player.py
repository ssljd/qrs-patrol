#!/usr/bin/env python3
"""Play controlled visual anomaly scenes and optionally capture a dataset."""

import json
import math
from pathlib import Path
import threading

from cv_bridge import CvBridge
from gazebo_msgs.msg import ModelStates
from gazebo_msgs.srv import DeleteModel, SpawnModel
from geometry_msgs.msg import Pose
import rospy
from sensor_msgs.msg import Image
from std_msgs.msg import String

from qrs_patrol.algorithms.anomaly_detection import (
    ANOMALY_CLASSES,
    NORMAL_CLASS,
    load_protocol,
    write_json,
    write_jsonl,
)


TARGET_MODEL = "qrs_anomaly_target"
BACKGROUND_MODEL = "qrs_anomaly_background"
OCCLUDER_MODEL = "qrs_anomaly_occluder"


def yaw_from_quaternion(quaternion):
    return math.atan2(
        2.0 * (quaternion.w * quaternion.z + quaternion.x * quaternion.y),
        1.0 - 2.0 * (quaternion.y * quaternion.y + quaternion.z * quaternion.z),
    )


def box_sdf(name, size, color):
    return """<?xml version='1.0'?>
<sdf version='1.6'>
  <model name='{name}'>
    <static>true</static>
    <link name='body'>
      <collision name='collision'><geometry><box><size>{sx} {sy} {sz}</size></box></geometry></collision>
      <visual name='visual'>
        <geometry><box><size>{sx} {sy} {sz}</size></box></geometry>
        <material><ambient>{r} {g} {b} 1</ambient><diffuse>{r} {g} {b} 1</diffuse>
          <emissive>{er} {eg} {eb} 1</emissive></material>
      </visual>
    </link>
  </model>
</sdf>""".format(
        name=name,
        sx=size[0],
        sy=size[1],
        sz=size[2],
        r=color[0],
        g=color[1],
        b=color[2],
        er=color[0] * 0.18,
        eg=color[1] * 0.18,
        eb=color[2] * 0.18,
    )


class ScenePlayer:
    def __init__(self):
        self.protocol_path = Path(rospy.get_param("~protocol"))
        self.protocol = load_protocol(self.protocol_path)
        self.mode = str(rospy.get_param("~mode", "demo"))
        if self.mode not in {"demo", "capture"}:
            raise ValueError("anomaly scene mode must be demo or capture")
        output_value = str(rospy.get_param("~output_dir", "")).strip()
        self.output_dir = Path(output_value) if output_value else None
        if self.mode == "capture":
            if self.output_dir is None:
                raise ValueError("capture mode requires output_dir")
            if self.output_dir.exists():
                raise FileExistsError("refusing to overwrite anomaly dataset: " + str(self.output_dir))
        self.bridge = CvBridge()
        self.lock = threading.Lock()
        self.latest_image = None
        self.latest_stamp = None
        self.robot_pose = None
        self.spawned = []
        self.state_publisher = rospy.Publisher(
            "/p01/anomaly_scene", String, queue_size=1, latch=True
        )
        rospy.Subscriber(
            "/qrs_anymal/front_camera/rgb/image_raw", Image, self.image_callback, queue_size=1
        )
        rospy.Subscriber("/gazebo/model_states", ModelStates, self.model_callback, queue_size=1)
        for service in ("/gazebo/spawn_sdf_model", "/gazebo/delete_model"):
            rospy.wait_for_service(service, timeout=60.0)
        self.spawn_model = rospy.ServiceProxy("/gazebo/spawn_sdf_model", SpawnModel)
        self.delete_model = rospy.ServiceProxy("/gazebo/delete_model", DeleteModel)

    def image_callback(self, message):
        image = self.bridge.imgmsg_to_cv2(message, desired_encoding="bgr8")
        with self.lock:
            self.latest_image = image.copy()
            self.latest_stamp = message.header.stamp.to_sec()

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

    def wait_for_camera(self):
        started = rospy.Time.now()
        rate = rospy.Rate(20.0)
        while not rospy.is_shutdown():
            with self.lock:
                ready = self.latest_image is not None and self.robot_pose is not None
            if ready:
                return
            if (rospy.Time.now() - started).to_sec() > 45.0:
                raise RuntimeError("timed out waiting for anomaly camera and robot pose")
            rate.sleep()

    def delete_scene(self):
        for name in reversed(self.spawned):
            try:
                self.delete_model(name)
            except (rospy.ServiceException, rospy.ROSInterruptException) as exc:
                if not rospy.is_shutdown():
                    rospy.logwarn("could not delete anomaly model %s: %s", name, exc)
        self.spawned = []

    def spawn_box(self, name, pose_values, size, color):
        pose = Pose()
        pose.position.x, pose.position.y, pose.position.z = pose_values
        pose.orientation.w = 1.0
        response = self.spawn_model(name, box_sdf(name, size, color), "", pose, "world")
        if not response.success:
            raise RuntimeError("failed to spawn {}: {}".format(name, response.status_message))
        self.spawned.append(name)

    def color_for_label(self, label, intensity):
        for rule in self.protocol["detector"]["color_rules"]:
            if rule["label"] == label:
                return [min(1.0, float(value) * intensity) for value in rule["display_rgb"]]
        raise ValueError("missing display color for " + label)

    def show(self, label, batch):
        self.delete_scene()
        distance = float(batch["distance_m"])
        lateral = float(batch["lateral_m"])
        background = list(batch["background_rgb"])
        self.spawn_box(
            BACKGROUND_MODEL,
            (distance + 0.10, 0.0, 0.85),
            (0.04, 3.0, 1.7),
            background,
        )
        anomaly_position = None
        if label != NORMAL_CLASS:
            color = self.color_for_label(label, float(batch["intensity"]))
            size = (0.06, 0.78, 0.82)
            z = 0.68
            if label == "foreign_object":
                size = (0.48, 0.55, 0.55)
                z = 0.275
            self.spawn_box(TARGET_MODEL, (distance, lateral, z), size, color)
            anomaly_position = {"x": distance, "y": lateral, "z": z}
            occlusion = float(batch["occlusion_fraction"])
            if occlusion > 0.0:
                width = max(0.08, size[1] * occlusion)
                offset = -size[1] / 2.0 + width / 2.0
                self.spawn_box(
                    OCCLUDER_MODEL,
                    (distance - 0.08, lateral + offset, z),
                    (0.05, width, size[2] * 0.92),
                    background,
                )
        state = {
            "label": label,
            "batch_id": batch["id"],
            "split": batch["split"],
            "conditions": {
                "distance_m": distance,
                "lateral_m": lateral,
                "intensity": batch["intensity"],
                "occlusion_fraction": batch["occlusion_fraction"],
                "background_id": batch["background_id"],
            },
            "anomaly_position": anomaly_position,
        }
        self.state_publisher.publish(json.dumps(state, sort_keys=True))
        return state

    def snapshot(self):
        with self.lock:
            if self.latest_image is None or self.robot_pose is None:
                raise RuntimeError("camera snapshot is unavailable")
            return self.latest_image.copy(), float(self.latest_stamp), dict(self.robot_pose)

    def run_capture(self):
        import cv2

        self.output_dir.mkdir(parents=True)
        samples = []
        frame_count = int(self.protocol["frames_per_class_per_batch"])
        for batch in self.protocol["capture_batches"]:
            for label in ANOMALY_CLASSES:
                if rospy.is_shutdown():
                    raise RuntimeError("capture interrupted")
                state = self.show(label, batch)
                rospy.sleep(0.8)
                for frame_index in range(1, frame_count + 1):
                    image, stamp, robot_pose = self.snapshot()
                    sample_id = "{}-{}-{:02d}".format(batch["id"], label, frame_index)
                    relative_path = Path(batch["split"]) / batch["id"] / label / (sample_id + ".png")
                    image_path = self.output_dir / relative_path
                    image_path.parent.mkdir(parents=True, exist_ok=True)
                    if not cv2.imwrite(str(image_path), image):
                        raise RuntimeError("failed to write anomaly image: " + str(image_path))
                    samples.append(
                        {
                            "sample_id": sample_id,
                            "batch_id": batch["id"],
                            "split": batch["split"],
                            "label": label,
                            "sequence_index": frame_index,
                            "simulation_time": stamp,
                            "image_path": str(relative_path),
                            "robot_pose": robot_pose,
                            "anomaly_position": state["anomaly_position"],
                            "conditions": state["conditions"],
                        }
                    )
                    rospy.sleep(0.12)
        write_jsonl(self.output_dir / "samples.jsonl", samples)
        write_json(
            self.output_dir / "dataset-summary.json",
            {
                "experiment_id": "P01-E14-M0",
                "dataset_id": self.protocol["dataset_id"],
                "sample_count": len(samples),
                "batch_count": len(self.protocol["capture_batches"]),
                "classes": list(ANOMALY_CLASSES),
                "proxy_boundary": self.protocol["proxy_boundary"],
            },
        )
        write_json(self.output_dir / "COMPLETE.json", {"status": "complete", "samples": len(samples)})
        self.state_publisher.publish("FINISHED")

    def run_demo(self):
        test_batches = [item for item in self.protocol["capture_batches"] if item["split"] == "test"]
        index = 0
        while not rospy.is_shutdown():
            batch = test_batches[index % len(test_batches)]
            label = ANOMALY_CLASSES[index % len(ANOMALY_CLASSES)]
            self.show(label, batch)
            rospy.sleep(4.0)
            index += 1

    def run(self):
        self.wait_for_camera()
        try:
            if self.mode == "capture":
                self.run_capture()
            else:
                self.run_demo()
        finally:
            self.delete_scene()


def main():
    rospy.init_node("anomaly_scene_player")
    try:
        ScenePlayer().run()
    except rospy.ROSInterruptException:
        pass
    except Exception as exc:
        rospy.logfatal("anomaly scene player failed: %s", exc)
        raise


if __name__ == "__main__":
    main()
