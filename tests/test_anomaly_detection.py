import tempfile
import unittest
from pathlib import Path

from qrs_patrol.algorithms.anomaly_detection import (
    ANOMALY_CLASSES,
    TemporalConfirmer,
    audit_dataset,
    build_event,
    classification_metrics,
    load_protocol,
)


ROOT = Path(__file__).resolve().parents[1]


class AnomalyDetectionTest(unittest.TestCase):
    def setUp(self):
        self.protocol = load_protocol(ROOT / "configs" / "anomaly_detection.yaml")

    def test_protocol_covers_classes_splits_and_generalization_conditions(self):
        self.assertEqual(tuple(self.protocol["classes"]), ANOMALY_CLASSES)
        batches = self.protocol["capture_batches"]
        self.assertEqual({item["split"] for item in batches}, {"train", "validation", "test"})
        self.assertGreaterEqual(len({item["background_id"] for item in batches}), 3)
        self.assertTrue(any(item["occlusion_fraction"] > 0 for item in batches))
        self.assertTrue(any(abs(item["lateral_m"]) >= 0.15 for item in batches))
        self.assertTrue(any(item["intensity"] < 0.75 for item in batches))

    def test_temporal_confirmation_suppresses_single_frames_and_duplicates(self):
        confirmer = TemporalConfirmer(window=5, confirmations=3, release_normal_frames=2)
        self.assertIsNone(confirmer.update("status_change", 0.8))
        self.assertIsNone(confirmer.update("normal", 0.9))
        self.assertIsNone(confirmer.update("status_change", 0.8))
        event = confirmer.update("status_change", 0.9)
        self.assertEqual(event["label"], "status_change")
        self.assertIsNone(confirmer.update("status_change", 0.9))
        self.assertIsNone(confirmer.update("normal", 0.9))
        self.assertIsNone(confirmer.update("normal", 0.9))
        self.assertIsNone(confirmer.update("status_change", 0.9))

    def test_metrics_are_macro_averaged_across_all_classes(self):
        records = []
        for label in ANOMALY_CLASSES:
            records.append({"truth": label, "predicted": label})
        records.append({"truth": "foreign_object", "predicted": "normal"})
        metrics = classification_metrics(records)
        self.assertEqual(metrics["sample_count"], 6)
        self.assertLess(metrics["per_class"]["foreign_object"]["recall"], 1.0)
        self.assertGreater(metrics["macro_f1"], 0.8)

    def test_audit_rejects_batch_leakage_and_accepts_complete_events(self):
        samples = []
        predictions = []
        events = []
        index = 0
        for batch in self.protocol["capture_batches"]:
            for label in ANOMALY_CLASSES:
                for sequence_index in range(
                    1, self.protocol["frames_per_class_per_batch"] + 1
                ):
                    sample = {
                        "sample_id": "s" + str(index),
                        "batch_id": batch["id"],
                        "split": batch["split"],
                        "label": label,
                        "sequence_index": sequence_index,
                    }
                    samples.append(sample)
                    predictions.append(
                        {
                            "sample_id": sample["sample_id"],
                            "truth": label,
                            "predicted": label,
                        }
                    )
                    if label != "normal":
                        events.append(
                            build_event(
                                "event-" + str(index),
                                label,
                                0.9,
                                1.0,
                                {"x": 0, "y": 0, "yaw": 0},
                                "image.png",
                                {"x": 1, "y": 0, "z": 1},
                            )
                        )
                    index += 1
        audit = audit_dataset(self.protocol, samples, predictions, events)
        self.assertEqual(audit["evaluator_status"], "passed")
        samples[-1]["batch_id"] = self.protocol["capture_batches"][0]["id"]
        leaked = audit_dataset(self.protocol, samples, predictions, events)
        self.assertFalse(leaked["checks"]["batch_split_isolation"])


if __name__ == "__main__":
    unittest.main()
