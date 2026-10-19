# Visual-anomaly contract

The five visual states and their launch command are indexed in
[`docs/SCENARIOS.md`](../docs/SCENARIOS.md).

The perception architecture separates the replaceable image algorithm from ROS transport and the
experiment harness. `qrs_patrol.perception.anomaly.detect_bgr` is the
current lightweight baseline; `anomaly_detector_node.py` only converts camera
messages, applies temporal confirmation, writes evidence, and publishes the
stable event contract. A later detector may replace the algorithm without
changing the ROS topic or downstream mission code.

## Inputs and outputs

- Image input: `/qrs_anymal/front_camera/rgb/image_raw`, `sensor_msgs/Image`,
  BGR8 after `cv_bridge` conversion.
- Robot pose input: `/gazebo/model_states` for the M0 simulation adapter.
- Per-frame status: `/p01/anomaly_detection`, JSON in `std_msgs/String`.
- Confirmed events: `/p01/anomaly_events`, JSON in `std_msgs/String`.
- Demonstration scene state: `/p01/anomaly_scene`; this is ground truth for
  display and dataset labels and is never consumed by the detector.

Every confirmed event uses schema version 1 and contains:

```json
{
  "schema_version": 1,
  "event_id": "anomaly-000001",
  "class": "status_change",
  "confidence": 0.91,
  "simulation_time": 12.34,
  "robot_pose": {"x": 0.0, "y": 0.0, "z": 0.55, "yaw": 0.0},
  "anomaly_position": null,
  "evidence_image_path": "/absolute/path/anomaly-000001.png"
}
```

`robot_pose` is the inspection location available to the live RGB-only M0
detector. `anomaly_position` is optional online because one RGB image does not
provide a defensible world coordinate. The offline controlled experiment
records the known Gazebo target position in this field; a future RGB-D
localizer may populate it online without changing the schema.

## Frozen experiment

`configs/runtime/perception.yaml` defines the five classes `normal`,
`foreign_object`, `status_change`, `gauge_out_of_range`, and
`smoke_fire_proxy`. Seven independent capture batches cover distance, off-axis
view, reduced light, partial occlusion, and unseen backgrounds. Entire batches,
not adjacent video frames, are assigned to train, validation, or test. Each
batch contains three frames for each class, for 105 images total and 30 held-out
test images.

The independent evaluator reports per-class precision, recall and F1, the full
confusion matrix, Macro-F1, and a JSONL false-positive/false-negative library.
It also rejects batch leakage, missing frames, duplicate sample IDs, incomplete
predictions, incomplete event fields, or a Macro-F1 below 0.80.

The baseline detects frozen HSV ranges and requires three matching results in a
five-frame window. Three normal frames release the active event so a persistent
target produces one event rather than one event per frame.

## Extension points

To replace the baseline, preserve the `detect_bgr(image, protocol)` result
fields: `label`, `confidence`, `bounding_box`, `pixel_ratio`, and `ratios`.
Training and model-loading code belongs under `src/qrs_patrol/perception/`, not
inside the ROS node. Dataset capture and acceptance remain independent so a new
algorithm cannot silently alter labels or test thresholds.

Controlled colored objects are only simulation proxies. The controlled baseline does not claim
generalization to real smoke, fire, gauges, factories, or outdoor imagery.
