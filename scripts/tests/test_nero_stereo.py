"""Offline transform checks for the measured stereo export."""
import unittest
import json
import numpy as np
from pathlib import Path


class StereoResult(unittest.TestCase):
    def test_export(self):
        root = Path(__file__).resolve().parents[2]/'observations'
        files = sorted(root.glob('*-stereo/calibration.json'))
        if not files:
            self.skipTest('no recorded calibration')
        data = json.loads(files[-1].read_text())
        self.assertGreaterEqual(len(data['views']), 5)
        for m in [data['base_from_fixed'], data['gripper_from_wrist']] + [
                v['fixed_from_wrist'] for v in data['views'].values()]:
            a = np.array(m)
            np.testing.assert_allclose(a[3], [0,0,0,1])
            np.testing.assert_allclose(a[:3,:3].T@a[:3,:3],np.eye(3),atol=1e-8)
            self.assertAlmostEqual(np.linalg.det(a[:3,:3]),1.)
        self.assertAlmostEqual(np.linalg.norm(data['table']['normal']),1.)
        self.assertTrue(data['center_z_range_m'][0] <= data['table']['point_m'][2]
                        <= data['center_z_range_m'][1])
