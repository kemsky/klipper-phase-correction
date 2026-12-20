"""Weak H1 at low speed: probed once more with a larger probe on a longer
cruise (Calibration.weak_retry).

The real point_retry() / point_steps() / check_refine() run against a
linear plant (run_at replaced) whose noise falls with the stroke length.

    python -m unittest discover tests
"""
import cmath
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
    calibrate = load("calibrate")

HS = [1, 2, 4, 8]
V = 20.0            # H1 at 25 Hz: 12.4 mm/s^2 is 0.5 um
SHORT, LONG = 10.0, 30.0
NOISE = 3.0         # at the short stroke; falls with sqrt(length)


class M:
    name, label, period = "stepper_x", "stepper_x", 0.8

    def measurable(self, h, v):
        return True


class Pc:
    def idle(self):
        pass

    class store:
        @staticmethod
        def set_constant(name, cs):
            pass


def make(g1=1000.0, e1=0.02):
    """H1: |G| * 10 mrad = 10 < 4 * 3 (weak on the short stroke); with
    25 mrad on the long one 25 > 4 * 1.73."""
    cal = calibrate.Calibration.__new__(calibrate.Calibration)
    cal.pc, cal.hs = Pc(), list(HS)
    cal.lines = []
    cal.info = cal.lines.append
    cal.runs = []
    err = {1: cmath.rect(e1, 1.0), 2: cmath.rect(0.006, 2.0),
           4: cmath.rect(0.004, -1.0), 8: cmath.rect(0.003, 0.5)}
    G = {1: cmath.rect(g1, 0.7), 2: cmath.rect(4000, -0.4),
         4: cmath.rect(6000, 2.2), 8: cmath.rect(8000, -2.5)}

    def run_at(m, v, sgn, delta, cs, active, kind=None):
        cal.runs.append((kind, delta))
        nz = NOISE * (SHORT / delta) ** 0.5
        return {h: G[h] * (err[h] + cs.get(h, 0j)) for h in HS}, nz
    cal.run_at = run_at
    cal.plan = lambda m, v, cruise_s=1.0: (LONG, None)
    return cal, err


@unittest.skipIf(np is None, "numpy needed")
class WeakRetry(unittest.TestCase):
    def run_point(self, cal):
        m = M()
        return cal.drive(m, V, SHORT, {1: cal.point_retry(m, V, 1, SHORT)})[1]

    def test_weak_h1_measured_on_long_cruise(self):
        cal, err = make()
        res = self.run_point(cal)
        self.assertTrue(res[1]["ok"], res[1]["why"])
        self.assertIs(res[1]["weak_retry"], True)
        self.assertLess(abs(res[1]["c"] + err[1]), 0.05 * abs(err[1]))
        for h in (2, 4, 8):
            self.assertTrue(res[h]["ok"])
            self.assertNotIn("weak_retry", res[h])
        # 4 probes + check on the short stroke, then the retry: 4 probes +
        # check on the long one
        self.assertEqual([d for k, d in cal.runs if k == "probe"],
                         [SHORT] * 4 + [LONG] * 4)
        self.assertTrue(all(d == LONG for _, d in cal.runs[5:]))
        self.assertTrue(any("25 mrad" in x for x in cal.lines))

    def test_tiny_h1_not_retried(self):
        # 0.002 rad * 1000 = 2 mm/s^2 = 0.08 um: does not matter
        cal, _ = make(e1=0.002)
        res = self.run_point(cal)
        self.assertFalse(res[1]["ok"])
        self.assertNotIn("weak_retry", res[1])
        self.assertNotIn(LONG, [d for _, d in cal.runs])

    def test_failed_retry_marked(self):
        # far too weak even with the larger probe: still skipped
        cal, _ = make(g1=200.0, e1=0.1)
        res = self.run_point(cal)
        self.assertFalse(res[1]["ok"])
        self.assertEqual(res[1]["why"], "weak probe response")
        self.assertEqual(res[1]["weak_retry"], "failed")


@unittest.skipIf(np is None, "numpy not installed")
class HighPlanNote(unittest.TestCase):
    def test_note(self):
        # 0.8 mm: tables may be held down from 80 mm/s at most
        f = calibrate.high_plan_note
        self.assertIsNone(f(M, [10, 20, 40, 140]))
        self.assertIsNone(f(M, [80, 120]))
        self.assertIsNone(f(M, []))
        n = f(M, [150, 200, 300])
        self.assertIn("start at 150 mm/s", n)
        self.assertIn("below about 130 mm/s", n)
        self.assertNotIn("reaches down", n)
        cur = {0: {1: [(15, .01, .1), (140, .01, .1)], 4: []},
               1: {1: [(10, 0.0, .1), (20, .01, .1)]}}
        self.assertIn("now it reaches down to 15 mm/s",
                      f(M, [150, 200], cur))


if __name__ == "__main__":
    unittest.main()
