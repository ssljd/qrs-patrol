"""Independent image evaluation and audit CLI for the anomaly detector."""

from __future__ import annotations

import argparse
from pathlib import Path
import sys
from typing import Optional, Sequence

from qrs_patrol.algorithms.anomaly_detection import (
    NORMAL_CLASS,
    audit_dataset,
    build_event,
    detect_bgr,
    load_jsonl,
    load_protocol,
    write_json,
    write_jsonl,
)


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = argparse.ArgumentParser(description="Evaluate and audit a P01 anomaly dataset")
    parser.add_argument("--protocol", type=Path, required=True)
    parser.add_argument("--dataset", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--predictions", type=Path, required=True)
    parser.add_argument("--events", type=Path, required=True)
    parser.add_argument("--errors", type=Path, required=True)
    arguments = parser.parse_args(argv)
    outputs = (arguments.output, arguments.predictions, arguments.events, arguments.errors)
    existing = [str(path) for path in outputs if path.exists()]
    if existing:
        parser.error("refusing to overwrite anomaly outputs: " + ", ".join(existing))
    try:
        import cv2

        protocol = load_protocol(arguments.protocol)
        manifest = arguments.dataset / "samples.jsonl"
        samples = load_jsonl(manifest)
        predictions = []
        events = []
        errors = []
        for sample in samples:
            image_path = arguments.dataset / str(sample["image_path"])
            image = cv2.imread(str(image_path), cv2.IMREAD_COLOR)
            if image is None:
                raise ValueError("could not load evidence image: " + str(image_path))
            result = detect_bgr(image, protocol)
            prediction = {
                "sample_id": sample["sample_id"],
                "batch_id": sample["batch_id"],
                "split": sample["split"],
                "truth": sample["label"],
                "predicted": result["label"],
                "confidence": result["confidence"],
                "pixel_ratio": result["pixel_ratio"],
                "bounding_box": result["bounding_box"],
                "image_path": sample["image_path"],
            }
            predictions.append(prediction)
            if result["label"] != NORMAL_CLASS:
                events.append(
                    build_event(
                        event_id="{}-{}".format(protocol["dataset_id"], sample["sample_id"]),
                        label=result["label"],
                        confidence=result["confidence"],
                        simulation_time=float(sample["simulation_time"]),
                        robot_pose=sample.get("robot_pose"),
                        anomaly_position=sample.get("anomaly_position"),
                        evidence_image_path=str(image_path),
                    )
                )
            if result["label"] != sample["label"]:
                error_type = (
                    "false_positive"
                    if sample["label"] == NORMAL_CLASS
                    else "false_negative"
                    if result["label"] == NORMAL_CLASS
                    else "misclassification"
                )
                errors.append(dict(prediction, error_type=error_type))
        audit = audit_dataset(protocol, samples, predictions, events)
        write_jsonl(arguments.predictions, predictions)
        write_jsonl(arguments.events, events)
        write_jsonl(arguments.errors, errors)
        write_json(arguments.output, audit)
        print(
            '{{"status": "{}", "macro_f1": {:.6f}, "test_samples": {}}}'.format(
                audit["evaluator_status"],
                audit["metrics"]["macro_f1"],
                audit["test_sample_count"],
            )
        )
        return 0 if audit["evaluator_status"] == "passed" else 1
    except (FileNotFoundError, ValueError) as exc:
        print("ERROR: " + str(exc), file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
