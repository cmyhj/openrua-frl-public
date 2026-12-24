import json
from pathlib import Path
import runpy
import unittest
import numpy as np
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[2]
driver = runpy.run_path(str(ROOT / "driver/stereo.launch.py"))
cfg = json.loads(driver["CONFIG"].read_text())


class StereoDriver(unittest.TestCase):
    def test_replacements(self):
        source = "def generate_launch_description():\n"
        for name in driver["FRAMES"]:
            source += f"    {name} = Node(executable='static_transform_publisher', arguments=[], condition=True)\n"
        source += "    return base_cam_tf, wrist_cam_tf, 123\n"
        tree = driver["calibrated_tree"](source, "fixture", cfg)
        ns = {"Node": dict}
        exec(compile(tree, "fixture", "exec"), ns)
        base, wrist, other = ns["generate_launch_description"]()
        self.assertEqual(other, 123)
        for name, node in zip(driver["FRAMES"], (base, wrist)):
            args = node["arguments"]
            self.assertEqual((args[1], args[3]), driver["FRAMES"][name])
            self.assertTrue(node["condition"])
            self.assertEqual(list(map(float,args[5::2])),cfg[name]["xyz_m"]+cfg[name]["xyzw"])
        with self.assertRaises(ValueError):
            driver["calibrated_tree"]("pass", "fixture", cfg)

    def test_export(self):
        path = ROOT / cfg["source"]
        if not path.exists():
            self.skipTest("local capture unavailable")
        src = json.loads(path.read_text())
        self.assertEqual(cfg["table"], src["table"])
        for name,key in zip(driver["FRAMES"],("base_from_fixed","gripper_from_wrist")):
            m = np.array(src[key])
            np.testing.assert_allclose(cfg[name]["xyz_m"],m[:3,3])
            np.testing.assert_allclose(Rotation.from_quat(cfg[name]["xyzw"]).as_matrix(),m[:3,:3],atol=1e-12)

    def test_timeout_scope(self):
        import ast
        for timeout, expected in [(0, 8.), (2., 2.)]:
            tree = ast.parse("""
bridge = Node(executable='nero_ethercat_node', parameters=[{'gripper_timeout_s':8.,'bus':1}])
camera = Node(executable='camera', parameters=[])
""")
            ns = {"Node": dict}
            exec(compile(driver["configure_gripper"](tree, timeout), "fixture", "exec"), ns)
            params = ns["bridge"]["parameters"]
            self.assertEqual(params[-1]["gripper_timeout_s"], expected)
            self.assertEqual(params[0]["bus"], 1)
            self.assertFalse(ns["camera"]["parameters"])
        with self.assertRaises(ValueError):
            driver["configure_gripper"](tree, .1)
