"""Exercise the check selector without running the underlying checks."""

import os
from pathlib import Path
import subprocess
import tempfile
import unittest

SCRIPT = Path(__file__).resolve().parents[1] / ".github" / "scripts" / "python-checks.sh"


class PythonChecksSelectionTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.directory = Path(self.temp.name)
        self.log = self.directory / "calls"
        stub = """#!/bin/sh
echo "${0##*/}" >> "$CHECK_CALLS"
if [ "${0##*/}" = "${CHECK_FAIL:-}" ]; then
  exit 7
fi
"""
        for name in ("ruff", "mypy", "python"):
            command = self.directory / name
            command.write_text(stub, encoding="utf-8")
            command.chmod(0o755)
        self.env = os.environ.copy()
        self.env.pop("VALTORYN_COVERAGE_XML", None)
        self.env["PATH"] = str(self.directory) + os.pathsep + self.env["PATH"]
        self.env["CHECK_CALLS"] = str(self.log)
        self.env.pop("CHECK_FAIL", None)

    def run_checks(self, *args):
        return subprocess.run(
            ["bash", str(SCRIPT), *args],
            env=self.env,
            capture_output=True,
            text=True,
            check=False,
        )

    def test_list_names_without_running_checks(self):
        result = self.run_checks("--list")
        self.assertEqual(result.returncode, 0, result.stderr)
        names = result.stdout.splitlines()
        self.assertIn("Lint (ruff, pyflakes rules)", names)
        self.assertIn("Offline unit tests + coverage gate", names)
        self.assertEqual(len(names), len(set(names)))
        self.assertFalse(self.log.exists())

    def test_only_runs_matching_checks_and_reports_partial_result(self):
        result = self.run_checks("--only", "lint")
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(self.log.read_text(encoding="utf-8").splitlines(), ["ruff"])
        self.assertIn("Partial run passed (1 check(s) ran).", result.stdout)
        self.assertNotIn("All Python checks passed.", result.stdout)

    def test_only_propagates_check_failure(self):
        self.env["CHECK_FAIL"] = "ruff"
        result = self.run_checks("--only", "Lint")
        self.assertEqual(result.returncode, 1)
        self.assertIn("Check failed", result.stdout)
        self.assertTrue(result.stderr.rstrip().endswith("Partial run failed (1 check(s) ran)."))

    def test_only_runs_every_matching_name(self):
        names = self.run_checks("--list").stdout.splitlines()
        expected = [name for name in names if "benchmark" in name.lower()]
        result = self.run_checks("--only", "benchmark")
        self.assertEqual(result.returncode, 0, result.stderr)
        groups = [line.removeprefix("::group::") for line in result.stdout.splitlines()
                  if line.startswith("::group::")]
        self.assertEqual(groups, expected)
        self.assertGreater(len(groups), 1)
        self.assertIn(f"Partial run passed ({len(groups)} check(s) ran).", result.stdout)

    def test_invalid_selection_runs_nothing(self):
        for args in (("--only", "no such check"), ("--only", ""), ("--bad",), ("--list", "extra")):
            with self.subTest(args=args):
                result = self.run_checks(*args)
                self.assertEqual(result.returncode, 2)
                self.assertFalse(self.log.exists())

    def test_no_options_runs_all_checks(self):
        result = self.run_checks()
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn("All Python checks passed.", result.stdout)
        names = self.run_checks("--list").stdout.splitlines()
        groups = [line.removeprefix("::group::") for line in result.stdout.splitlines()
                  if line.startswith("::group::")]
        self.assertEqual(groups, names)
        self.assertIn("ruff", self.log.read_text(encoding="utf-8").splitlines())
        self.assertIn("mypy", self.log.read_text(encoding="utf-8").splitlines())
        self.assertIn("python", self.log.read_text(encoding="utf-8").splitlines())


if __name__ == "__main__":
    unittest.main()
