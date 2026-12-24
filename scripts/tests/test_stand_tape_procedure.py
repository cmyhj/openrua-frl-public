#!/usr/bin/env python3
"""Smoke test for the stand-tape compiled procedure (no robot needed)."""

from __future__ import annotations

import json
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
RUNNER = ROOT / "scripts" / "task_procedure.py"
TASK = "stand-tape"


def call(*args: str) -> dict:
    out = subprocess.check_output(
        [sys.executable, str(RUNNER), *args], text=True, cwd=ROOT)
    return json.loads(out)


class StandTapeTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.state = Path(self.tmp.name) / "state.json"

    def tearDown(self):
        self.tmp.cleanup()

    def done(self, obs: dict, ok: bool = True) -> dict:
        args = ["done", TASK, "--state", str(self.state),
                "--ok" if ok else "--fail", "--obs", json.dumps(obs)]
        return call(*args)

    def test_smoke_path(self):
        a = call("reset", TASK, "--state", str(self.state))
        for phase in ("preflight","observe","plan","align","grip","lift","turn","lower",
                      "loosen","open","withdraw","verify"):
            self.assertEqual(a["phase"],phase)
            w = .0163 if phase in ("grip","lift","turn","lower") else .026 if phase=="loosen" else .078
            obs = dict(cameras_ok=True, workspace_clear=True, widths=[w]*5,
                       status=f"enabled=True arm_status=0 err=0 age=20ms width_m={w}",
                       outer_mm=109,bore_mm=81,height_mm=43)
            obs[a["checks"][0]]=True
            a=self.done(obs)
        self.assertEqual(a["phase"],"complete")

    def test_slip(self):
        import runpy
        mod=runpy.run_path(str(ROOT/".agents/procedures/stand_tape.py"))
        obs=dict(cameras_ok=True,workspace_clear=True,vertical=True,
                 status="enabled=True arm_status=0 err=0 age=20ms width_m=0.006")
        self.assertEqual(mod["validate_result"](dict(phase="turn",reference=.016),obs),"grip changed")
