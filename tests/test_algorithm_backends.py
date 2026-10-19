import json
from pathlib import Path
from types import SimpleNamespace
import tempfile
import unittest

from qrs_patrol.training.backends import (
    apply_algorithm_spec,
    available_algorithms,
    load_algorithm_spec,
)
from qrs_patrol.training.backends.ppo import PPO
from qrs_patrol.training.backends.ppo_lstm import PPOLSTM
from qrs_patrol.training.visualize import (
    format_algorithm_list,
    resolve_training_checkpoint,
    split_visualization_arguments,
)


ROOT = Path(__file__).resolve().parents[1]


class AlgorithmBackendTest(unittest.TestCase):
    def test_registry_exposes_implemented_algorithms(self):
        self.assertEqual(
            available_algorithms(ROOT), ("a2c", "ppo", "ppo_lstm", "sac")
        )
        listing = format_algorithm_list(ROOT)
        for name in available_algorithms(ROOT):
            self.assertIn(name, listing)

    def test_unknown_algorithm_is_rejected_with_available_names(self):
        with self.assertRaisesRegex(ValueError, "unknown algorithm td3"):
            load_algorithm_spec("td3", ROOT)

    def test_profile_is_applied_without_mutating_registered_config(self):
        original = SimpleNamespace(
            runner_class_name="OnPolicyRunner",
            runner=SimpleNamespace(
                policy_class_name="ActorCritic",
                algorithm_class_name="PPO",
            ),
            policy=SimpleNamespace(
                rnn_type="lstm", rnn_hidden_size=256, rnn_num_layers=1
            ),
            algorithm=SimpleNamespace(
                num_learning_epochs=5,
                num_mini_batches=4,
                schedule="adaptive",
                desired_kl=0.01,
                use_clipped_value_loss=True,
            ),
        )
        configured = apply_algorithm_spec(
            original, load_algorithm_spec("a2c", ROOT)
        )

        self.assertEqual(configured.runner.algorithm_class_name, "A2C")
        self.assertEqual(configured.algorithm.num_learning_epochs, 1)
        self.assertEqual(configured.algorithm.schedule, "fixed")
        self.assertIsNone(configured.algorithm.desired_kl)
        self.assertEqual(original.runner.algorithm_class_name, "PPO")
        self.assertEqual(original.algorithm.num_learning_epochs, 5)

    def test_recurrent_profile_declares_non_exportable_runtime_contract(self):
        spec = load_algorithm_spec("ppo_lstm", ROOT)
        self.assertEqual(spec.policy_class_name, "ActorCriticRecurrent")
        self.assertEqual(spec.algorithm_class_name, "PPOLSTM")
        self.assertEqual(
            spec.provider,
            "qrs_patrol.training.backends.ppo_lstm:PPOLSTM",
        )
        self.assertEqual(spec.runtime_interface, "recurrent_48x12")
        self.assertFalse(spec.export_supported)

    def test_ppo_uses_the_project_local_algorithm(self):
        spec = load_algorithm_spec("ppo", ROOT)
        self.assertEqual(spec.algorithm_class_name, "PPO")
        self.assertEqual(spec.provider, "qrs_patrol.training.backends.ppo:PPO")
        self.assertTrue(issubclass(PPOLSTM, PPO))

    def test_sac_uses_a_native_off_policy_runner(self):
        spec = load_algorithm_spec("sac", ROOT)
        self.assertEqual(spec.family, "off_policy")
        self.assertEqual(spec.runner_class_name, "SACRunner")
        self.assertEqual(spec.runtime_interface, "stateless_48x12")
        self.assertFalse(spec.export_supported)

    def test_backend_directory_contains_family_adapters(self):
        backend_root = ROOT / "src/qrs_patrol/training/backends"
        for name in ("base.py", "registry.py", "ppo.py", "ppo_lstm.py", "sac.py"):
            self.assertTrue((backend_root / name).is_file(), name)

    def test_recurrent_profile_adds_options_missing_from_legacy_base_config(self):
        original = SimpleNamespace(
            runner_class_name="OnPolicyRunner",
            runner=SimpleNamespace(
                policy_class_name="ActorCritic",
                algorithm_class_name="PPO",
            ),
            policy=SimpleNamespace(),
            algorithm=SimpleNamespace(),
        )
        configured = apply_algorithm_spec(
            original, load_algorithm_spec("ppo_lstm", ROOT)
        )

        self.assertEqual(configured.policy.rnn_type, "lstm")
        self.assertEqual(configured.policy.rnn_hidden_size, 128)
        self.assertFalse(hasattr(original.policy, "rnn_type"))

    def test_visualizer_accepts_algorithm_and_training_root(self):
        known, passthrough = split_visualization_arguments(
            [
                "--algorithm",
                "a2c",
                "--training-log-root",
                "/tmp/qrs-a2c",
                "--scenario",
                "push",
                "--sim_device",
                "cuda:0",
            ]
        )
        self.assertEqual(known.algorithm, "a2c")
        self.assertEqual(known.training_log_root, Path("/tmp/qrs-a2c"))
        self.assertEqual(passthrough, ["--sim_device", "cuda:0"])

    def test_training_result_is_the_stable_viewer_checkpoint_index(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            checkpoint = root / "run" / "model_5.pt"
            checkpoint.parent.mkdir()
            checkpoint.write_bytes(b"checkpoint")
            (root / "training-result.json").write_text(
                json.dumps(
                    {
                        "status": "passed",
                        "algorithm": "sac",
                        "checkpoint": str(checkpoint),
                    }
                ),
                encoding="utf-8",
            )
            self.assertEqual(resolve_training_checkpoint(root, "sac"), checkpoint)
            with self.assertRaisesRegex(ValueError, "does not match"):
                resolve_training_checkpoint(root, "ppo")

    def test_makefile_has_one_parameterized_train_and_visual_validation_path(self):
        makefile = (ROOT / "Makefile").read_text(encoding="utf-8")
        for target in (
            "rl-algorithms:",
            "rl-train:",
            "rl-validate-dry-run:",
            "rl-validate:",
        ):
            self.assertIn(target, makefile)
        self.assertIn('--algorithm "$(or $(ALGORITHM),ppo)"', makefile)

    def test_manual_uses_uniform_outer_budgets_for_algorithm_comparisons(self):
        manual = (ROOT / "docs/USER_MANUAL.md").read_text(encoding="utf-8")
        smoke = manual.split("### 4.2 统一链路检查", 1)[1].split(
            "### 4.3 统一公平对比", 1
        )[0]
        comparison = manual.split("### 4.3 统一公平对比", 1)[1].split(
            "### 4.4 算法专属调优", 1
        )[0]
        for algorithm in ("ppo", "ppo_lstm", "a2c", "sac"):
            command_fragment = "ALGORITHM=" + algorithm + " " + chr(92)
            self.assertIn(command_fragment, smoke)
            self.assertIn(command_fragment, comparison)
        self.assertEqual(smoke.count("TASK=anymal_c_flat"), 4)
        self.assertEqual(smoke.count("NUM_ENVS=64 ITERATIONS=5 SEED=0"), 4)
        self.assertEqual(comparison.count("TASK=anymal_c_flat"), 5)
        self.assertEqual(
            comparison.count("NUM_ENVS=512 ITERATIONS=300 SEED=0"), 4
        )


if __name__ == "__main__":
    unittest.main()
