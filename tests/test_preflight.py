from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from qrs_patrol.environment.preflight import collect_git_state, run_preflight


class PreflightTest(unittest.TestCase):
    def test_collect_git_state_records_commit_and_dirty_state(self):
        with tempfile.TemporaryDirectory() as temp_dir:
            repository = Path(temp_dir) / "repo"
            repository.mkdir()
            subprocess.run(["git", "init", "-q", str(repository)], check=True)
            subprocess.run(
                ["git", "-C", str(repository), "symbolic-ref", "HEAD", "refs/heads/main"],
                check=True,
            )
            tracked = repository / "tracked.txt"
            tracked.write_text("baseline\n", encoding="utf-8")
            subprocess.run(["git", "-C", str(repository), "add", "tracked.txt"], check=True)
            subprocess.run(
                [
                    "git",
                    "-C",
                    str(repository),
                    "-c",
                    "user.name=QRS Test",
                    "-c",
                    "user.email=qrs-test@example.invalid",
                    "commit",
                    "-q",
                    "-m",
                    "fixture",
                ],
                check=True,
            )
            state = collect_git_state(repository)
            self.assertEqual(state["branch"], "main")
            self.assertEqual(len(state["commit"]), 40)
            self.assertTrue(state["matches_expected"])
            self.assertFalse(state["dirty"])

            tracked.write_text("changed\n", encoding="utf-8")
            self.assertTrue(collect_git_state(repository)["dirty"])

    def test_refuses_to_overwrite_evidence_directory(self):
        with tempfile.TemporaryDirectory() as temp_dir:
            root = Path(temp_dir)
            output = root / "evidence"
            output.mkdir()
            with self.assertRaisesRegex(FileExistsError, "already exists"):
                run_preflight(
                    output=output,
                    project_root=root,
                    isaac_gym_root=root,
                    legged_gym_root=root,
                    rsl_rl_root=root,
                )


if __name__ == "__main__":
    unittest.main()
