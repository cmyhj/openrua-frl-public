import csv, runpy, tempfile, unittest
from pathlib import Path
from scripts.nero_timeline import Timeline, moving
from scripts.nero_review import release_motion
import numpy as np

rules = runpy.run_path(
    str(
        Path(__file__).resolve().parents[2]
        / ".agents/procedures/pick_place_block_face_up.py"
    )
)


class TimelineTest(unittest.TestCase):
    def test_edge_fit(self):
        checked = rules["checked_edge_yaw"]
        angles = [-38.7, -41.2, -42.1, -41.3]
        lengths = [42.5, 43.4, 40.7, 46]
        self.assertEqual(checked(-42, -41, angles, lengths), -40.8)
        with self.assertRaises(ValueError):
            checked(-42, -41, angles, [10] * 4)
        with self.assertRaises(ValueError):
            checked(-42, -41, [0] * 4, lengths)

    def test_motion(self):
        rows = [
            (i * 0.02, [0.0] * 7 + [v])
            for i, v in enumerate([0.077, 0.077, 0.056, 0.047, 0.047])
        ]
        self.assertEqual(moving(rows, True), (0.02, 0.06))
        self.assertIsNone(moving(rows, False))
        rows.append((0.10, [0.0] * 7 + [0.04731]))
        self.assertEqual(moving(rows, True), (0.02, 0.06))
        self.assertIsNone(moving([(0, rows[0][1]), (1, rows[-1][1])], True))

    def test_grip(self):
        self.assertTrue(rules["measured_grasp"]([0.047, 0.0471, 0.047]))
        for x in (0, 0.015, 0.034, 0.044, 0.055, 0.078):
            self.assertFalse(rules["measured_grasp"]([0.047, 0.0471, x]))

    def test_timeline(self):
        with tempfile.TemporaryDirectory() as root:
            tr = Timeline(root, "test")
            t = tr.origin
            tr.add("程序", "b", t + 1, t + 2)
            tr.add("控制器", "a", t, t + 3)
            tr.export()
            with (tr.path / "timeline.csv").open(encoding="utf-8-sig") as f:
                rows = list(csv.reader(f))
            self.assertEqual([r[2] for r in rows[1:]], ["a", "b"])
            self.assertEqual(float(rows[2][7]), 1.0)

    def test_handoff(self):
        state = dict(
            phase="verify",
            cycles_done=0,
            target_face="barcode",
            plan=dict(target_face="barcode", flips_required=2),
        )
        obs = dict(
            workspace_clear=True,
            cameras_ok=True,
            face_up="R",
            block=dict(
                x=-0.38,
                y=-0.17,
                top_z=0.051,
                table_z=0.004,
                yaw_deg=-28,
                flips_required=1,
            ),
        )
        self.assertEqual(rules["transition"](state.copy(), obs), "locate")
        obs["release_motion"] = dict(tracks=10, shift_px=1.0, spread_px=0.5)
        self.assertEqual(rules["transition"](state, obs), "pregrasp")
        self.assertEqual(state["plan"]["grasp"]["x"], -0.38)

    def test_shift(self):
        a = np.zeros((480, 640, 3), np.uint8)
        a[291:345, 322:382] = (10, 190, 224)
        for y in (299, 318, 333):
            for x in (330, 344, 359):
                a[y : y + 6, x : x + 6] = 0
        m = release_motion(a, np.roll(a, 5, axis=1))
        self.assertAlmostEqual(m["dx_px"], 5, delta=0.25)
        self.assertFalse(rules["stable_release"](m))
        self.assertFalse(rules["stable_release"](release_motion(a * 0, a)))
