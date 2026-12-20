# Unit tests for the axes check (measure.py).  They need numpy and are
# skipped without it (the nightly run uses the klippy environment):
#   python3 -m unittest tests/test_checks.py
import math
import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from _pc import load  # noqa: E402

try:
    import numpy as np
except ImportError:
    np = None

if np is not None:
    measure = load("measure")

PERIOD = 0.8
FS = 3200.0


def stroke(v, along, across, z, u=(1.0, 0.0), seconds=1.0, noise=0.0,
           seed=1):
    """Accelerations of a stroke at motor speed v whose H1 displacement is
    along/across/z um in those directions; u: motor direction (XY)."""
    rng = np.random.RandomState(seed)
    t = np.arange(0, seconds, 1.0 / FS)
    theta = 2 * math.pi * v * t / PERIOD
    w = 2 * math.pi * v / PERIOD
    e = np.array(u, dtype=float) / np.linalg.norm(u)
    p = np.array([-e[1], e[0]])

    def acc(um):      # x(t) = um sin(theta) -> a = -w^2 x  (mm/s^2)
        return -w * w * um / 1000.0 * np.sin(theta)
    a_al, a_ac, a_z = acc(along), acc(across), acc(z)
    xyz = np.stack([a_al * e[0] + a_ac * p[0], a_al * e[1] + a_ac * p[1],
                    a_z], axis=1)
    xyz += rng.normal(0.0, noise, xyz.shape)
    return xyz, theta


@unittest.skipIf(np is None, "numpy not installed")
class AxesLockin(unittest.TestCase):
    def test_components(self):
        for u in ((1.0, 0.0), (1.0, 1.0), (0.3, -1.0)):
            xyz, th = stroke(40.0, 3.0, 1.0, 0.5, u=u)
            r = measure.axes_lockin(xyz, th, list(u) + [0.0], [1, 2, 4, 8],
                                    40.0, PERIOD, 1200.0)
            self.assertAlmostEqual(r["along"], 3.0, places=2)
            self.assertAlmostEqual(r["across"], 1.0, places=2)
            self.assertAlmostEqual(r["z"], 0.5, places=2)
            self.assertLess(r["along_noise"], 0.01)

    def test_swapped_corexy_axis_sign(self):
        # CoreXY motor A runs along (1, 1); an axes_map with one sign wrong
        # reports the motion along (1, -1): all of it "across"
        xyz, th = stroke(40.0, 2.0, 0.2, 0.1, u=(1.0, 1.0))
        xyz[:, 1] *= -1
        r = measure.axes_lockin(xyz, th, [1.0, 1.0, 0.0], [1, 2, 4, 8],
                                40.0, PERIOD, 1200.0)
        self.assertGreater(r["across"], 5 * r["along"])


@unittest.skipIf(np is None, "numpy not installed")
class AxesVerdict(unittest.TestCase):
    def pts(self, along, across, z, n=5, noise=0.05):
        return [{"along": along, "across": across, "z": z,
                 "along_noise": noise, "across_noise": noise,
                 "z_noise": noise} for _ in range(n)]

    def test_ok(self):
        r = measure.axes_verdict(self.pts(3.0, 0.8, 0.5))
        self.assertEqual(r["warn"], [])
        self.assertEqual(r["points"], 5)

    def test_across_and_z(self):
        self.assertEqual(measure.axes_verdict(self.pts(0.5, 3.0, 0.2))
                         ["warn"], ["across"])
        self.assertEqual(measure.axes_verdict(self.pts(0.5, 0.2, 3.0))
                         ["warn"], ["z"])

    def test_weighted_by_amplitude(self):
        # strong motor harmonics at low speed decide, not the weak
        # resonance-dominated strokes at high speed
        pts = self.pts(9.0, 4.0, 5.0, n=3) + self.pts(1.0, 1.0, 2.0, n=3)
        r = measure.axes_verdict(pts)
        self.assertEqual(r["warn"], [])
        self.assertLess(r["z_ratio"], 1.0)

    def test_too_few_or_noise(self):
        self.assertIsNone(measure.axes_verdict(self.pts(3, 1, 1, n=2)))
        self.assertIsNone(measure.axes_verdict(
            self.pts(0.01, 0.05, 0.01, noise=0.1)))


if __name__ == "__main__":
    unittest.main()
