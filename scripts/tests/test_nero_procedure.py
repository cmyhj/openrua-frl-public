#!/usr/bin/env python3
"""Offline tests for the compiled NERO task procedure (no robot needed)."""

from __future__ import annotations

import json
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
SCRIPT = ROOT / "scripts" / "nero_procedure.py"
RUNNER = ROOT / "scripts" / "task_procedure.py"


def call(*args):
    out = subprocess.check_output(
        [sys.executable, str(SCRIPT), *args], text=True, cwd=ROOT)
    return json.loads(out)


def call_runner(*args):
    out = subprocess.check_output(
        [sys.executable, str(RUNNER), *args], text=True, cwd=ROOT)
    return json.loads(out)


def status(width_m=0.0796, age=12, enabled="True", arm_status=0, err=0):
    return (f"enabled={enabled} arm_status={arm_status} err={err} age={age}ms "
            f"joints_deg=[0.0, -85.0, 0.0, 105.0, 0.0, 0.0, 70.0] "
            f"width_m={width_m}")


STAND = {
    "cameras_ok": True, "workspace_clear": True,
    "block": {"x": -0.365, "y": -0.191, "top_z": 0.050, "table_z": 0.005,
              "yaw_deg": -23.0, "face_up": "blank", "target_face": "barcode",
              "flips_required": 2},
}


class NeroProcedureTest(unittest.TestCase):
    def test_pipeline(self):
        import runpy
        mod = runpy.run_path(str(ROOT / ".agents/procedures/pick_place_block_face_up.py"))
        duration = mod["segment_seconds"]
        self.assertAlmostEqual(duration(.592, 115), 2)
        self.assertAlmostEqual(duration(.52, 80), 2)
        self.assertEqual(duration(.01, 120), .65)
        home_duration = mod["home_segment_seconds"]
        self.assertAlmostEqual(home_duration(1.04, 68), 2)
        self.assertAlmostEqual(home_duration(1.04, 115), 2)
        self.assertAlmostEqual(home_duration(.52, 115), 1)
        self.assertEqual(home_duration(.01, 68), .325)
        self.assertFalse(mod["settled_joints"](.01, .004))
        self.assertFalse(mod["settled_joints"](.02, 0))
        self.assertTrue(mod["settled_joints"](.001, .0003))
        pair = mod["fresh_pair"]
        self.assertTrue(pair([10.02,10.06,10.03],10,10.07))
        self.assertFalse(pair([9.99,10.03],10,10.07))
        self.assertFalse(pair([10.02,10.25],10,10.27))
        self.assertFalse(pair([10.02,10.03],10,10.7))

    def test_initial_open_recheck(self):
        import runpy
        check = runpy.run_path(str(ROOT / ".agents/procedures/pick_place_block_face_up.py"))["initial_open_recheck"]
        self.assertTrue(check(0.074707))
        self.assertFalse(check(0.077741))
        self.assertFalse(check(0.046605))

    def test_practice(self):
        import runpy
        mod = runpy.run_path(str(ROOT / ".agents/procedures/pick_place_block_face_up.py"))
        fit = mod["practice_fit_action"]
        self.assertEqual(fit(-41), "refit")
        self.assertEqual(fit(-41, True), "stop")
        self.assertEqual(fit(-39, True), "withdrawn_seed")
        self.assertEqual(fit(-30), "standard_seed")
        self.assertEqual(mod["practice_gain"](100,100), 0)
        self.assertLess(mod["practice_gain"](100,101), 0)

    def test_independent_place_yaw(self):
        call("--state", str(self.state), "reset", "--target-face", "barcode")
        obs = dict(status=status(), cameras_ok=True, workspace_clear=True)
        self.done(obs)
        self.done(dict(obs, block=dict(STAND["block"], yaw_deg=-7, place_yaw_deg=-23)))
        plan = json.loads(self.state.read_text())["plan"]
        self.assertEqual(plan["grasp"]["yaw_deg"], -7)
        for key in ("orient", "place"):
            self.assertEqual(plan[key]["yaw_deg"], -23)

    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.state = Path(self.tmp.name) / "state.json"

    def tearDown(self):
        self.tmp.cleanup()

    def done(self, obs, ok=True, reason=""):
        args = ["--state", str(self.state), "done", "--ok" if ok else "--fail",
                "--obs", json.dumps(obs)]
        if reason:
            args += ["--reason", reason]
        return call(*args)

    def test_happy_path_two_flip_and_plan_values(self):
        a = call("--state", str(self.state), "reset", "--target-face", "barcode")
        self.assertEqual(a["phase"], "preflight")
        self.assertEqual(a["action"], "check_ready")

        a = self.done({"status": status(), "cameras_ok": True,
                       "workspace_clear": True})
        self.assertEqual(a["phase"], "locate")
        self.assertEqual(a["action"], "observe_block")

        obs = {"status": status(), "cameras_ok": True, "workspace_clear": True,
               **STAND}
        a = self.done(obs)
        self.assertEqual(a["phase"], "pregrasp")
        plan = a["params"]["pre_grasp"]
        self.assertAlmostEqual(plan["x"], -0.365)
        self.assertAlmostEqual(plan["z"], 0.140)   # top 0.050 + 0.090
        self.assertAlmostEqual(a["params"]["lift_after_grasp"]["z"], 0.130)

        # pregrasp -> grasp
        a = self.done({"status": status(0.078), "width_m": 0.078})
        self.assertEqual(a["phase"], "grasp")
        self.assertAlmostEqual(a["params"]["grasp_pose"]["z"], 0.040)

        # grasp -> lift (measured width is authoritative)
        a = self.done({"status": status(0.0467), "width_m": 0.0467})
        self.assertEqual(a["phase"], "lift")
        a = self.done({"status": status(0.0467), "width_m": 0.0467})
        self.assertEqual(a["phase"], "orient")
        self.assertEqual(a["params"]["orientation"]["mode"], "flip_sequence")
        self.assertEqual(a["params"]["orientation"]["pitch_deg"],
                         [210.0, 240.0, 262.0])
        a = self.done({"status": status(0.0467), "width_m": 0.0467})
        self.assertEqual(a["phase"], "place")
        self.assertAlmostEqual(a["params"]["place_pose"]["z_ref_m"], 0.033)
        a = self.done({"status": status(0.0467), "width_m": 0.0467})
        self.assertEqual(a["phase"], "release")
        self.assertEqual(a["params"]["stages_m"], [0.056, 0.078])

        # release -> withdraw -> verify; first flip exposes intermediate face
        a = self.done({"status": status(0.078), "width_m": 0.078})
        self.assertEqual(a["phase"], "withdraw")
        a = self.done({"status": status(0.078), "width_m": 0.078,
                       "holding": False})
        self.assertEqual(a["phase"], "verify")
        a = self.done({"status": status(0.078), "width_m": 0.078,
                       "face_up": "r"})
        self.assertEqual(a["phase"], "locate")

        # second flip reaches target face -> log -> complete
        obs2 = {**obs, "block": {**STAND["block"], "x": -0.36,
                                 "y": -0.19, "yaw_deg": -9.0,
                                 "face_up": "r"}}
        a = self.done(obs2)
        self.assertEqual(a["phase"], "pregrasp")
        for width, holding in ((0.078, False), (0.047, True), (0.047, True),
                               (0.047, True), (0.047, True), (0.078, False),
                               (0.078, False)):
            a = self.done({"status": status(width), "width_m": width,
                           "holding": holding})
        self.assertEqual(a["phase"], "verify")
        a = self.done({"status": status(0.078), "width_m": 0.078,
                       "face_up": "barcode"})
        self.assertEqual(a["phase"], "log")
        a = self.done({"status": status(0.078), "width_m": 0.078,
                       "recorded": True})
        self.assertEqual(a["phase"], "complete")

    def test_grasp_miss_aborts(self):
        call("--state", str(self.state), "reset", "--target-face", "barcode")
        self.done({"status": status(), "cameras_ok": True,
                   "workspace_clear": True})
        self.done({"status": status(), "cameras_ok": True,
                   "workspace_clear": True, **STAND})
        self.done({"status": status(0.078), "width_m": 0.078})
        a = self.done({"status": status(0.010), "width_m": 0.010})
        self.assertEqual(a["phase"], "abort")
        self.assertIn("missed", a["message"])

    def test_stale_status_aborts(self):
        call("--state", str(self.state), "reset", "--target-face", "barcode")
        a = self.done({"status": status(age=200), "cameras_ok": True,
                       "workspace_clear": True})
        self.assertEqual(a["phase"], "abort")
        self.assertIn("stale", a["message"])

    def test_person_in_workspace_aborts(self):
        call("--state", str(self.state), "reset", "--target-face", "barcode")
        a = self.done({"status": status(), "cameras_ok": True,
                       "workspace_clear": False})
        self.assertEqual(a["phase"], "abort")
        self.assertIn("workspace_clear", a["message"])

    def test_target_already_up_skips_flip(self):
        call("--state", str(self.state), "reset", "--target-face", "barcode")
        self.done({"status": status(), "cameras_ok": True,
                   "workspace_clear": True})
        a = self.done({"status": status(), "cameras_ok": True,
                       "workspace_clear": True,
                       "block": {**STAND["block"], "face_up": "barcode",
                                 "target_face": "barcode"}})
        self.assertEqual(a["phase"], "pregrasp")
        self.assertEqual(a["params"]["pre_grasp"]["z"], 0.14)
        a = self.done({"status": status(0.078), "width_m": 0.078})
        self.assertEqual(a["phase"], "grasp")
        a = self.done({"status": status(0.047), "width_m": 0.047})
        self.assertEqual(a["phase"], "lift")
        a = self.done({"status": status(0.047), "width_m": 0.047})
        self.assertEqual(a["phase"], "orient")
        # flips_required 0 -> orient action mode none, still goes on to place
        self.assertEqual(a["params"]["orientation"]["mode"], "none")
        a = self.done({"status": status(0.047), "width_m": 0.047})
        self.assertEqual(a["phase"], "place")

    def test_failed_phase_aborts_without_motion(self):
        call("--state", str(self.state), "reset", "--target-face", "barcode")
        self.done({"status": status(), "cameras_ok": True,
                   "workspace_clear": True})
        a = self.done({"status": status()}, ok=False, reason="stop requested")
        self.assertEqual(a["phase"], "abort")
        self.assertIn("stop requested", a["message"])

    def test_generic_runner_lists_and_runs_procedure(self):
        listing = call_runner("list")
        tasks = [item["task"] for item in listing["procedures"]]
        self.assertIn("pick-place-block-face-up", tasks)
        a = call_runner("reset", "pick-place-block-face-up",
                        "--state", str(self.state),
                        "--params", json.dumps({"target_face": "barcode"}))
        self.assertEqual(a["phase"], "preflight")
        a = call_runner("done", "pick-place-block-face-up",
                        "--state", str(self.state), "--ok",
                        "--obs", json.dumps({"status": status(),
                                             "cameras_ok": True,
                                             "workspace_clear": True}))
        self.assertEqual(a["phase"], "locate")
        self.assertEqual(a["action"], "observe_block")

    def test_proficient_review_gating(self):
        import runpy
        check = runpy.run_path(
            str(ROOT / ".agents/procedures/pick_place_block_face_up.py")
        )["review_skippable"]
        self.assertFalse(check(2, geometry_unchanged=True, programmatic_ok=True))
        self.assertTrue(check(3, geometry_unchanged=True, programmatic_ok=True))
        self.assertFalse(check(5, geometry_unchanged=False, programmatic_ok=True))
        self.assertFalse(check(5, geometry_unchanged=True, programmatic_ok=False))
        self.assertFalse(check(5, geometry_unchanged=True, programmatic_ok=True,
                               last_error=True))


if __name__ == "__main__":
    unittest.main()
