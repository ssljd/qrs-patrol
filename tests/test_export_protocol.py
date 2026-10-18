from pathlib import Path
import json
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from qrs_patrol.locomotion.contract import (
    ACTION_COUNT,
    EXPORT_SEED,
    OBSERVATION_COUNT,
    contract_record,
    observation_scale_vector,
    percentile,
    select_median_seed,
    validate_export_arguments,
)
from qrs_patrol.training.export import split_export_arguments


class ExportProtocolTest(unittest.TestCase):
    def test_frozen_config_selects_median_e07_seed(self):
        path = Path(__file__).resolve().parents[1] / "configs/experiments/e08_policy_export.json"
        config = json.loads(path.read_text(encoding="utf-8"))
        scores = {int(key): value for key, value in config["source"]["candidate_scores"].items()}
        self.assertEqual(select_median_seed(scores), EXPORT_SEED)
        self.assertEqual(config["source"]["selected_seed"], EXPORT_SEED)

    def test_e15_downstream_selection_is_separate_from_e08(self):
        path = Path(__file__).resolve().parents[1] / "configs/experiments/e15_policy_selection.json"
        config = json.loads(path.read_text(encoding="utf-8"))
        self.assertEqual(config["downstream_gate"]["selected_seed"], 0)
        self.assertEqual(config["source"]["phase"], "dr2")
        self.assertEqual(config["export"]["expected_checkpoint_sha256"], "79b829faf384e77ba51f8378eb1cd7098f90c7797a19af4780ff74b8faea8786")
        self.assertEqual(EXPORT_SEED, 2)

    def test_export_budget_and_source_are_frozen(self):
        validate_export_arguments(
            "anymal_c_flat", "dr2", 2, 300, 42, 4, 64, True
        )
        with self.assertRaisesRegex(ValueError, "E08"):
            validate_export_arguments(
                "anymal_c_flat", "dr3", 2, 300, 42, 4, 64, True
            )

    def test_e15_candidate_flag_is_explicit_and_not_forwarded(self):
        arguments, passthrough = split_export_arguments(
            [
                "--training-log-root", "/tmp/training",
                "--output", "/tmp/output",
                "--fixed-samples", "/tmp/samples.json",
                "--source-phase", "dr2",
                "--source-seed", "0",
                "--sample-count", "64",
                "--e15-candidate",
                "--task", "anymal_c_flat",
            ]
        )
        self.assertTrue(arguments.e15_candidate)
        self.assertEqual(arguments.source_seed, 0)
        self.assertEqual(passthrough, ["--task", "anymal_c_flat"])

    def test_contract_has_complete_vectors_and_order(self):
        self.assertEqual(len(observation_scale_vector()), OBSERVATION_COUNT)
        names = [f"joint_{index}" for index in range(ACTION_COUNT)]
        record = contract_record(names, [0.0] * ACTION_COUNT)
        self.assertEqual(record["raw_observation_count"], OBSERVATION_COUNT)
        self.assertEqual(record["joint_order"], names)
        self.assertEqual(record["control_frequency_hz"], 50.0)

    def test_percentile_is_deterministic(self):
        self.assertEqual(percentile([4, 1, 3, 2], 0.5), 3.0)
        self.assertEqual(percentile([4, 1, 3, 2], 0.95), 4.0)
        with self.assertRaises(ValueError):
            percentile([], 0.5)


if __name__ == "__main__":
    unittest.main()
