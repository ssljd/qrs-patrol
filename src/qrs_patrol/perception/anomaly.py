"""Rule-based visual anomaly baseline and E14 evaluation helpers.

The detector is intentionally independent from ROS. ROS nodes adapt camera
messages into images and publish the stable event contract; experiments and
tests can call the same algorithm directly.
"""

from __future__ import annotations

from collections import Counter, deque
from dataclasses import dataclass
import json
import math
from pathlib import Path
from typing import Any, Deque, Dict, Iterable, List, Mapping, Optional, Sequence, Tuple


NORMAL_CLASS = "normal"
ANOMALY_CLASSES = (
    NORMAL_CLASS,
    "foreign_object",
    "status_change",
    "gauge_out_of_range",
    "smoke_fire_proxy",
)
SPLITS = ("train", "validation", "test")


def _finite(value: Any, field: str) -> float:
    number = float(value)
    if not math.isfinite(number):
        raise ValueError(field + " must be finite")
    return number


@dataclass(frozen=True)
class ColorRule:
    label: str
    hsv_ranges: Tuple[Tuple[int, int, int, int, int, int], ...]
    minimum_pixel_ratio: float


def validate_protocol(document: Mapping[str, Any]) -> Dict[str, Any]:
    if document.get("runtime_profile") != "p01-perception":
        raise ValueError("runtime_profile must be p01-perception")
    if document.get("dataset_id") != "p01-anomaly-gazebo-v1":
        raise ValueError("dataset_id must be p01-anomaly-gazebo-v1")
    classes = tuple(str(item) for item in document.get("classes", []))
    if classes != ANOMALY_CLASSES:
        raise ValueError("classes must use the frozen P01 E14 order")

    detector_raw = document.get("detector", {})
    rules_raw = detector_raw.get("color_rules")
    if not isinstance(rules_raw, list) or len(rules_raw) != len(ANOMALY_CLASSES) - 1:
        raise ValueError("detector requires one color rule per anomaly class")
    rules = []
    labels = set()
    for raw in rules_raw:
        label = str(raw.get("label", ""))
        if label not in ANOMALY_CLASSES[1:] or label in labels:
            raise ValueError("invalid or duplicate anomaly color rule: " + label)
        labels.add(label)
        ranges = []
        for values in raw.get("hsv_ranges", []):
            if not isinstance(values, Sequence) or len(values) != 6:
                raise ValueError("HSV ranges must be [h0,h1,s0,s1,v0,v1]")
            normalized = tuple(int(value) for value in values)
            h0, h1, s0, s1, v0, v1 = normalized
            if not (0 <= h0 <= h1 <= 179 and 0 <= s0 <= s1 <= 255 and 0 <= v0 <= v1 <= 255):
                raise ValueError("invalid HSV range for " + label)
            ranges.append(normalized)
        minimum_ratio = _finite(raw.get("minimum_pixel_ratio"), label + ".minimum_pixel_ratio")
        display_rgb_raw = raw.get("display_rgb")
        if not isinstance(display_rgb_raw, Sequence) or len(display_rgb_raw) != 3:
            raise ValueError("display_rgb must contain three values for " + label)
        display_rgb = [_finite(value, label + ".display_rgb") for value in display_rgb_raw]
        if any(not 0.0 <= value <= 1.0 for value in display_rgb):
            raise ValueError("display_rgb values must be in [0, 1] for " + label)
        if not ranges or not 0.0 < minimum_ratio < 1.0:
            raise ValueError("invalid color rule threshold for " + label)
        rules.append(
            {
                "label": label,
                "hsv_ranges": [list(item) for item in ranges],
                "minimum_pixel_ratio": minimum_ratio,
                "display_rgb": display_rgb,
            }
        )

    window = int(detector_raw.get("temporal_window", 0))
    confirmations = int(detector_raw.get("minimum_confirmations", 0))
    release_frames = int(detector_raw.get("release_normal_frames", 0))
    if window < 1 or confirmations < 1 or confirmations > window:
        raise ValueError("temporal confirmation must satisfy 1 <= confirmations <= window")
    if release_frames < 1:
        raise ValueError("release_normal_frames must be positive")

    batches_raw = document.get("capture_batches")
    if not isinstance(batches_raw, list) or not batches_raw:
        raise ValueError("capture_batches must be a non-empty list")
    batch_ids = set()
    batches = []
    for raw in batches_raw:
        batch_id = str(raw.get("id", "")).strip()
        split = str(raw.get("split", ""))
        if not batch_id or batch_id in batch_ids:
            raise ValueError("capture batch ids must be non-empty and unique")
        if split not in SPLITS:
            raise ValueError("invalid capture split for " + batch_id)
        batch_ids.add(batch_id)
        background_rgb = raw.get("background_rgb")
        if not isinstance(background_rgb, Sequence) or len(background_rgb) != 3:
            raise ValueError("background_rgb must have three values for " + batch_id)
        batch = {
            "id": batch_id,
            "split": split,
            "distance_m": _finite(raw.get("distance_m"), batch_id + ".distance_m"),
            "lateral_m": _finite(raw.get("lateral_m"), batch_id + ".lateral_m"),
            "intensity": _finite(raw.get("intensity"), batch_id + ".intensity"),
            "occlusion_fraction": _finite(
                raw.get("occlusion_fraction"), batch_id + ".occlusion_fraction"
            ),
            "background_id": str(raw.get("background_id", "")).strip(),
            "background_rgb": [
                _finite(value, batch_id + ".background_rgb") for value in background_rgb
            ],
        }
        if batch["distance_m"] <= 0.5:
            raise ValueError("capture distance must exceed 0.5 m")
        if not 0.25 <= batch["intensity"] <= 1.0:
            raise ValueError("capture intensity must be in [0.25, 1.0]")
        if not 0.0 <= batch["occlusion_fraction"] <= 0.45:
            raise ValueError("occlusion_fraction must be in [0, 0.45]")
        if not batch["background_id"] or any(not 0.0 <= value <= 1.0 for value in batch["background_rgb"]):
            raise ValueError("invalid background for " + batch_id)
        batches.append(batch)
    if {item["split"] for item in batches} != set(SPLITS):
        raise ValueError("capture batches must include train, validation, and test")
    if len({item["background_id"] for item in batches}) < 3:
        raise ValueError("E14 requires at least three backgrounds")
    if not any(abs(item["lateral_m"]) >= 0.15 for item in batches):
        raise ValueError("E14 requires off-axis views")
    if not any(item["occlusion_fraction"] > 0.0 for item in batches):
        raise ValueError("E14 requires an occluded batch")
    if not any(item["intensity"] < 0.75 for item in batches):
        raise ValueError("E14 requires a reduced-light batch")

    frames_per_class = int(document.get("frames_per_class_per_batch", 0))
    if frames_per_class < 3:
        raise ValueError("E14 requires at least three frames per class and batch")
    thresholds_raw = document.get("thresholds", {})
    macro_f1 = _finite(thresholds_raw.get("macro_f1_min"), "thresholds.macro_f1_min")
    if not 0.0 <= macro_f1 <= 1.0:
        raise ValueError("macro_f1_min must be in [0, 1]")
    return {
        "runtime_profile": "p01-perception",
        "experiment_id": "P01-E14-M0",
        "dataset_id": "p01-anomaly-gazebo-v1",
        "classes": list(ANOMALY_CLASSES),
        "frames_per_class_per_batch": frames_per_class,
        "detector": {
            "color_rules": rules,
            "temporal_window": window,
            "minimum_confirmations": confirmations,
            "release_normal_frames": release_frames,
        },
        "thresholds": {"macro_f1_min": macro_f1},
        "capture_batches": batches,
        "proxy_boundary": str(document.get("proxy_boundary", "")),
    }


def load_protocol(path: Path) -> Dict[str, Any]:
    import yaml

    document = yaml.safe_load(path.read_text(encoding="utf-8"))
    if not isinstance(document, Mapping):
        raise ValueError("anomaly protocol root must be a mapping")
    protocol = validate_protocol(document)
    protocol["source"] = str(path)
    return protocol


def color_rules(protocol: Mapping[str, Any]) -> Tuple[ColorRule, ...]:
    return tuple(
        ColorRule(
            label=str(raw["label"]),
            hsv_ranges=tuple(tuple(int(value) for value in item) for item in raw["hsv_ranges"]),
            minimum_pixel_ratio=float(raw["minimum_pixel_ratio"]),
        )
        for raw in protocol["detector"]["color_rules"]
    )


def detect_bgr(image: Any, protocol: Mapping[str, Any]) -> Dict[str, Any]:
    """Classify one BGR image and return confidence plus evidence bounds."""

    import cv2
    import numpy as np

    if image is None or len(image.shape) != 3 or image.shape[2] != 3:
        raise ValueError("detector requires a non-empty BGR image")
    hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
    pixel_count = float(image.shape[0] * image.shape[1])
    candidates = []
    ratios = {}
    for rule in color_rules(protocol):
        mask = np.zeros(image.shape[:2], dtype=np.uint8)
        for h0, h1, s0, s1, v0, v1 in rule.hsv_ranges:
            mask = cv2.bitwise_or(
                mask,
                cv2.inRange(hsv, (h0, s0, v0), (h1, s1, v1)),
            )
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), dtype=np.uint8))
        ratio = float(cv2.countNonZero(mask)) / pixel_count
        ratios[rule.label] = ratio
        if ratio >= rule.minimum_pixel_ratio:
            points = cv2.findNonZero(mask)
            bounding_box = list(cv2.boundingRect(points)) if points is not None else None
            score = ratio / rule.minimum_pixel_ratio
            confidence = min(0.999, 0.5 + 0.25 * min(score, 2.0))
            candidates.append((score, rule.label, confidence, bounding_box, ratio))
    if not candidates:
        strongest = max(
            (
                ratios[rule.label] / rule.minimum_pixel_ratio
                for rule in color_rules(protocol)
            ),
            default=0.0,
        )
        return {
            "label": NORMAL_CLASS,
            "confidence": max(0.5, 1.0 - 0.5 * min(1.0, strongest)),
            "bounding_box": None,
            "pixel_ratio": 0.0,
            "ratios": ratios,
        }
    _, label, confidence, bounding_box, ratio = max(candidates, key=lambda item: item[0])
    return {
        "label": label,
        "confidence": confidence,
        "bounding_box": bounding_box,
        "pixel_ratio": ratio,
        "ratios": ratios,
    }


class TemporalConfirmer:
    """Confirm repeated detections and suppress duplicate events until release."""

    def __init__(self, window: int, confirmations: int, release_normal_frames: int):
        if window < 1 or confirmations < 1 or confirmations > window:
            raise ValueError("invalid temporal confirmer window")
        self.history: Deque[Tuple[str, float]] = deque(maxlen=window)
        self.confirmations = confirmations
        self.release_normal_frames = release_normal_frames
        self.active_label: Optional[str] = None
        self.normal_run = 0

    def update(self, label: str, confidence: float) -> Optional[Dict[str, Any]]:
        self.history.append((label, float(confidence)))
        if label == NORMAL_CLASS:
            self.normal_run += 1
            if self.normal_run >= self.release_normal_frames:
                self.active_label = None
                self.history.clear()
            return None
        self.normal_run = 0
        matches = [score for observed, score in self.history if observed == label]
        if len(matches) < self.confirmations or self.active_label == label:
            return None
        self.active_label = label
        return {
            "label": label,
            "confidence": sum(matches) / len(matches),
            "confirmations": len(matches),
            "window_size": len(self.history),
        }


def build_event(
    event_id: str,
    label: str,
    confidence: float,
    simulation_time: float,
    robot_pose: Optional[Mapping[str, float]],
    evidence_image_path: str,
    anomaly_position: Optional[Mapping[str, float]] = None,
) -> Dict[str, Any]:
    if label not in ANOMALY_CLASSES[1:]:
        raise ValueError("events require an anomaly class")
    if not evidence_image_path:
        raise ValueError("events require an evidence image path")
    return {
        "schema_version": 1,
        "event_id": str(event_id),
        "class": label,
        "confidence": float(confidence),
        "simulation_time": float(simulation_time),
        "robot_pose": dict(robot_pose) if robot_pose is not None else None,
        "anomaly_position": dict(anomaly_position) if anomaly_position is not None else None,
        "evidence_image_path": str(evidence_image_path),
    }


def classification_metrics(
    records: Sequence[Mapping[str, Any]], classes: Sequence[str] = ANOMALY_CLASSES
) -> Dict[str, Any]:
    if not records:
        raise ValueError("classification metrics require records")
    confusion = {truth: {predicted: 0 for predicted in classes} for truth in classes}
    for record in records:
        truth = str(record["truth"])
        predicted = str(record["predicted"])
        if truth not in confusion or predicted not in confusion[truth]:
            raise ValueError("classification record contains an unknown class")
        confusion[truth][predicted] += 1
    per_class = {}
    for label in classes:
        true_positive = confusion[label][label]
        false_positive = sum(confusion[truth][label] for truth in classes if truth != label)
        false_negative = sum(confusion[label][predicted] for predicted in classes if predicted != label)
        precision = true_positive / (true_positive + false_positive) if true_positive + false_positive else 0.0
        recall = true_positive / (true_positive + false_negative) if true_positive + false_negative else 0.0
        f1 = 2.0 * precision * recall / (precision + recall) if precision + recall else 0.0
        per_class[label] = {
            "support": sum(confusion[label].values()),
            "true_positive": true_positive,
            "false_positive": false_positive,
            "false_negative": false_negative,
            "precision": precision,
            "recall": recall,
            "f1": f1,
        }
    return {
        "sample_count": len(records),
        "accuracy": sum(confusion[label][label] for label in classes) / len(records),
        "macro_f1": sum(per_class[label]["f1"] for label in classes) / len(classes),
        "per_class": per_class,
        "confusion_matrix": confusion,
    }


def audit_dataset(
    protocol: Mapping[str, Any],
    samples: Sequence[Mapping[str, Any]],
    predictions: Sequence[Mapping[str, Any]],
    events: Sequence[Mapping[str, Any]],
) -> Dict[str, Any]:
    expected_batches = {
        str(item["id"]): str(item["split"]) for item in protocol["capture_batches"]
    }
    expected_frames = int(protocol["frames_per_class_per_batch"])
    split_by_batch: Dict[str, set] = {}
    sample_counts = Counter()
    sequence_indices: Dict[Tuple[str, str], set] = {}
    for sample in samples:
        batch_id = str(sample["batch_id"])
        split = str(sample["split"])
        label = str(sample["label"])
        split_by_batch.setdefault(batch_id, set()).add(split)
        sample_counts[(batch_id, label)] += 1
        sequence_indices.setdefault((batch_id, label), set()).add(
            int(sample.get("sequence_index", -1))
        )
    test_samples = [item for item in samples if item.get("split") == "test"]
    test_ids = {str(item["sample_id"]) for item in test_samples}
    test_predictions = [item for item in predictions if str(item["sample_id"]) in test_ids]
    metrics = classification_metrics(test_predictions, protocol["classes"])
    expected_test_classes = {str(item["label"]) for item in test_samples}
    sample_ids = {str(item["sample_id"]) for item in samples}
    prediction_ids = {str(item["sample_id"]) for item in predictions}
    expected_groups = {
        (batch_id, label) for batch_id in expected_batches for label in protocol["classes"]
    }
    expected_sequences = set(range(1, expected_frames + 1))
    event_fields = {
        "schema_version",
        "event_id",
        "class",
        "confidence",
        "simulation_time",
        "robot_pose",
        "anomaly_position",
        "evidence_image_path",
    }
    checks = {
        "batch_split_isolation": all(len(splits) == 1 for splits in split_by_batch.values()),
        "all_splits_present": {str(item["split"]) for item in samples} == set(SPLITS),
        "protocol_batches_exact": set(split_by_batch) == set(expected_batches)
        and all(
            splits == {expected_batches[batch_id]}
            for batch_id, splits in split_by_batch.items()
        ),
        "class_batch_counts_exact": set(sample_counts) == expected_groups
        and all(sample_counts[group] == expected_frames for group in expected_groups),
        "sequence_indices_exact": set(sequence_indices) == expected_groups
        and all(sequence_indices[group] == expected_sequences for group in expected_groups),
        "sample_ids_unique": len(sample_ids) == len(samples),
        "test_classes_complete": expected_test_classes == set(protocol["classes"]),
        "dataset_predictions_complete": len(predictions) == len(samples)
        and prediction_ids == sample_ids,
        "test_predictions_complete": len(test_predictions) == len(test_samples)
        and {str(item["sample_id"]) for item in test_predictions} == test_ids,
        "macro_f1": metrics["macro_f1"] >= protocol["thresholds"]["macro_f1_min"],
        "event_contract_complete": bool(events)
        and all(
            event_fields.issubset(event)
            and event.get("schema_version") == 1
            and event.get("robot_pose") is not None
            and event.get("anomaly_position") is not None
            and bool(event.get("evidence_image_path"))
            for event in events
        ),
        "events_match_anomaly_predictions": len(events)
        == sum(str(item["predicted"]) != NORMAL_CLASS for item in predictions),
        "normal_has_no_events": all(event.get("class") != NORMAL_CLASS for event in events),
    }
    return {
        "experiment_id": "P01-E14-M0",
        "dataset_id": protocol["dataset_id"],
        "evaluator_status": "passed" if all(checks.values()) else "failed",
        "checks": checks,
        "sample_count": len(samples),
        "test_sample_count": len(test_samples),
        "metrics": metrics,
        "batch_splits": {key: sorted(value) for key, value in sorted(split_by_batch.items())},
    }


def load_jsonl(path: Path) -> List[Dict[str, Any]]:
    records = []
    for line_number, line in enumerate(path.read_text(encoding="utf-8").splitlines(), 1):
        if not line.strip():
            continue
        value = json.loads(line)
        if not isinstance(value, dict):
            raise ValueError("JSONL record must be an object at line " + str(line_number))
        records.append(value)
    return records


def write_json(path: Path, value: Mapping[str, Any]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(value, indent=2, sort_keys=True) + "\n", encoding="utf-8")


def write_jsonl(path: Path, records: Iterable[Mapping[str, Any]]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", encoding="utf-8") as stream:
        for record in records:
            stream.write(json.dumps(dict(record), sort_keys=True) + "\n")
