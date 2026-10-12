import io
import json
from pathlib import Path
import sys
import unittest
from contextlib import redirect_stdout

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from qrs_patrol.cli import COMMANDS, main


class EntrypointTest(unittest.TestCase):
    def test_smoke_contract_is_ready(self):
        output = io.StringIO()
        with redirect_stdout(output):
            self.assertEqual(main(["smoke"]), 0)
        self.assertEqual(json.loads(output.getvalue())["status"], "ready")

    def test_all_declared_entrypoints_exist(self):
        for command in COMMANDS:
            with self.subTest(command=command):
                output = io.StringIO()
                with redirect_stdout(output):
                    self.assertEqual(main([command]), 0)
                self.assertEqual(json.loads(output.getvalue())["command"], command)


if __name__ == "__main__":
    unittest.main()
