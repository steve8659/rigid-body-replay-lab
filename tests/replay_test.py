"""Verify the replay CLI through its public commands."""

import subprocess
import sys
import tempfile
import unittest
from pathlib import Path


class ReplayTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        scratch = tempfile.TemporaryDirectory()
        cls.addClassCleanup(scratch.cleanup)
        cls.directory = Path(scratch.name)
        cls.trace = cls.directory / "first.trace"
        cls.command("record", cls.trace).check_returncode()

    @staticmethod
    def command(operation, path):
        return subprocess.run(
            [str(executable), operation, str(path)],
            capture_output=True,
            text=True,
            timeout=20,
            check=False,
        )

    def test_two_fresh_recordings_match_byte_for_byte(self):
        second = self.directory / "second.trace"
        result = self.command("record", second)
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(self.trace.read_bytes(), second.read_bytes())

    def test_a_fresh_process_replays_the_original_trace(self):
        result = self.command("verify", self.trace)
        self.assertEqual(result.returncode, 0, result.stderr)

    def test_an_altered_tick_reports_the_first_divergence(self):
        altered = self.directory / "altered.trace"
        rows = self.trace.read_text(encoding="ascii").splitlines()
        index = next(i for i, row in enumerate(rows) if row.startswith("tick 137 "))
        original = rows[index].split()[2]
        replacement = "0" * 16 if original != "0" * 16 else "f" * 16
        rows[index] = f"tick 137 {replacement}"
        altered.write_text("\n".join(rows) + "\n", encoding="ascii")
        result = self.command("verify", altered)
        self.assertNotEqual(result.returncode, 0)
        self.assertIn("diverged at tick 137", result.stderr.lower())

    def test_a_truncated_trace_is_rejected(self):
        truncated = self.directory / "truncated.trace"
        rows = self.trace.read_text(encoding="ascii").splitlines()
        truncated.write_text("\n".join(rows[:-1]) + "\n", encoding="ascii")
        result = self.command("verify", truncated)
        self.assertNotEqual(result.returncode, 0)
        self.assertTrue(result.stderr)


if __name__ == "__main__":
    if len(sys.argv) != 2:
        raise SystemExit("Usage: replay_test.py PATH_TO_RIGID_REPLAY")
    executable = Path(sys.argv.pop()).resolve()
    unittest.main(verbosity=2)
