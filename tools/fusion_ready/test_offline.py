"""Offline tests: rigid fit, independent held-out points, bad geometry and CSV output."""
import csv
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
import numpy as np
from pair_calibration import fit


class CalibrationTests(unittest.TestCase):
    def setUp(self):
        self.back = np.random.default_rng(317).uniform(-1, 1, (12, 3))
        angle = 0.72
        self.rotation = np.array([[np.cos(angle), -np.sin(angle), 0],
                                  [np.sin(angle), np.cos(angle), 0], [0, 0, 1]])
        self.translation = np.array([0.7, -0.3, 1.2])
        self.front = self.back @ self.rotation.T + self.translation

    def test_fit_and_held_out(self):
        rotation, translation = fit(self.back[:8], self.front[:8])
        np.testing.assert_allclose(rotation, self.rotation, atol=1e-12)
        np.testing.assert_allclose(translation, self.translation, atol=1e-12)
        np.testing.assert_allclose(self.back[8:] @ rotation.T + translation, self.front[8:], atol=1e-12)
        self.assertAlmostEqual(np.linalg.det(rotation), 1)

    def test_bad_geometry(self):
        with self.assertRaises(ValueError):
            fit([[i, 0, 0] for i in range(4)], [[i, 0, 0] for i in range(4)])
        with self.assertRaises(ValueError):
            fit([[0, 0, 0]] * 3, [[0, 0, 0]] * 3)
        broken = self.back.copy(); broken[0, 0] = np.nan
        with self.assertRaises(ValueError):
            fit(broken, self.front)

    def test_csv_cli(self):
        with tempfile.TemporaryDirectory() as temp:
            source, out = Path(temp)/'points.csv', Path(temp)/'result.json'
            with source.open('w', newline='') as stream:
                writer = csv.writer(stream)
                writer.writerow(['point_id','split','front_x','front_y','front_z','back_x','back_y','back_z'])
                for i, (front, back) in enumerate(zip(self.front, self.back)):
                    writer.writerow([str(i), 'fit' if i < 8 else 'check', *front, *back])
            script = str(Path(__file__).with_name('pair_calibration.py'))
            run = subprocess.run([sys.executable, script, str(source), '--out', str(out)], capture_output=True, text=True)
            self.assertEqual(run.returncode, 0, run.stderr)
            data = json.loads(out.read_text())
            self.assertLess(max(data['check_errors_m']), 1e-12)
            repeat = subprocess.run([sys.executable, script, str(source), '--out', str(out)], capture_output=True, text=True)
            self.assertNotEqual(repeat.returncode, 0)


if __name__ == '__main__':
    unittest.main()
