#!/usr/bin/env python3
"""Smoke test for the stereo-calibration compiled procedure (no robot needed)."""

from __future__ import annotations

import json
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
RUNNER = ROOT / "scripts" / "task_procedure.py"
TASK = "stereo-calibration"


def call(*args: str) -> dict:
    out = subprocess.check_output(
        [sys.executable, str(RUNNER), *args], text=True, cwd=ROOT)
    return json.loads(out)


class StereoCalibrationTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.state = Path(self.tmp.name) / "state.json"

    def tearDown(self):
        self.tmp.cleanup()

    def done(self, obs: dict, ok: bool = True) -> dict:
        obs = dict({"status":"enabled=True arm_status=0 err=0 age=10ms",
                    "width_m":.078,"ready":True,"cameras_ok":True,"workspace_clear":True},**obs)
        args = ["done", TASK, "--state", str(self.state),
                "--ok" if ok else "--fail", "--obs", json.dumps(obs)]
        return call(*args)

    def test_smoke_path(self):
        a = call("reset", TASK, "--state", str(self.state))
        self.assertEqual(a["phase"], "preflight")
        self.assertEqual(a["action"], "check_ready")

        a = self.done({"ready": True, "cameras_ok": True,
                       "workspace_clear": True})
        self.assertEqual(a["phase"], "observe")

        a = self.done({"square_mm":30,"thickness_mm":5})
        self.assertEqual(a["phase"], "act")

        a = self.done({"views":14,"directory":"observations/test"})
        self.assertEqual(a["phase"], "verify")

        a = self.done({"verified": True,"holdout_checked":True})
        self.assertEqual(a["phase"], "log")

        a = self.done({"recorded": True})
        self.assertEqual(a["phase"], "complete")


if __name__ == "__main__":
    unittest.main()
