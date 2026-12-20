"""An accepted point that leaves most of a large displacement is not kept
("little improvement", Calibration.check_refine): the table interpolates
there instead.  pc-report PC-HH7Z-X5U4 (H2 frame resonance near 30 mm/s).

    python -m unittest discover tests
"""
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
    models, calibrate = load("models", "calibrate")

V, H, PERIOD = 30.0, 2, 0.8


class M:
    name, period = "stepper_x", PERIOD


def z_of(um):
    """The accelerometer reading of a displacement of um at V, H."""
    f = H * V / PERIOD
    return um * (2 * 3.141592653589793 * f) ** 2 / 1000.0 + 0j


@unittest.skipIf(np is None, "numpy missing")
class LittleImprovement(unittest.TestCase):
    def judge(self, before, after):
        cal = calibrate.Calibration.__new__(calibrate.Calibration)
        d = z_of(before)
        res = {H: {"d": d, "G": 1000.0 + 0j, "c": 0.03 + 0j, "ok": True,
                   "why": None, "refined": False}}
        gen = cal.check_refine(M(), V, [H], res, {H: 0.03 + 0j},
                               lambda z: z)
        out = None
        try:
            gen.send(None)
            while True:
                gen.send(({H: z_of(after)}, 0.0))
        except StopIteration as e:
            out = e.value
        return out[H]

    def test_resonance_point_dropped(self):
        # X 31 mm/s+ of the report: 12.35 -> 9.37 um
        r = self.judge(12.35, 9.37)
        self.assertFalse(r["ok"])
        self.assertEqual(r["why"], "little improvement")
        self.assertTrue(models._failed(r["why"]))
        self.assertIn(r["why"], calibrate.RETRY_WHY)

    def test_small_residual_kept(self):
        # below the absolute floor: kept however little it gained
        r = self.judge(2.07, 1.25)
        self.assertTrue(r["ok"], r["why"])

    def test_good_reduction_kept(self):
        r = self.judge(12.0, 0.6)
        self.assertTrue(r["ok"], r["why"])

    def test_half_kept(self):
        # 8 -> 3.9 um: just under half of the displacement
        r = self.judge(8.0, 3.9)
        self.assertTrue(r["ok"], r["why"])

    def test_worse_stays_no_improvement(self):
        r = self.judge(5.0, 6.0)
        self.assertEqual(r["why"], "no improvement")


@unittest.skipIf(np is None, "numpy missing")
class WeakRetryKeepsMeasuredFailure(unittest.TestCase):
    """The long probe of weak_retry fitted a correction whose measured
    result failed: the point stays a failed correction (the table ramps in
    from zero), not "weak probe response" (held across)."""

    def run_retry(self, why2):
        cal = calibrate.Calibration.__new__(calibrate.Calibration)
        cal.info = lambda *a: None
        cal.plan = lambda m, v, cruise_s=None: (30.0, None)
        h = 1
        d = z_of(8.0) * (h * h) / (H * H)    # 8 um at H1
        res = {h: {"d": d, "G": 0j, "c": 0j, "ok": False,
                   "why": "weak probe response", "refined": False}}
        r2 = {"d": d, "G": 1000.0 + 0j, "c": 0.03 + 0j, "ok": False,
              "why": why2, "refined": False, "resid": d / 2}

        def steps(*a, **k):
            return {h: dict(r2)}
            yield
        cal.point_steps = steps

        class Mo(M):
            pass
        gen = cal.weak_retry(Mo(), 20.0, 1, res)
        try:
            gen.send(None)
        except StopIteration as e:
            return e.value[h]
        self.fail("weak_retry yielded")

    def test_little_improvement_kept(self):
        r = self.run_retry("little improvement")
        self.assertEqual(r["why"], "little improvement")
        self.assertEqual(r["weak_retry"], "failed")
        self.assertTrue(models._failed(r["why"]))

    def test_no_improvement_kept(self):
        self.assertEqual(self.run_retry("no improvement")["why"],
                         "no improvement")

    def test_weak_again_stays_weak(self):
        r = self.run_retry("weak probe response")
        self.assertEqual(r["why"], "weak probe response")
        self.assertEqual(r["weak_retry"], "failed")


@unittest.skipIf(np is None, "numpy missing")
class NoShortRetryAfterLongProbe(unittest.TestCase):
    """point_retry: a measured failure of the long probe is not retried on
    the short stroke (its baseline is the long stroke's)."""

    def test_not_retried(self):
        cal = calibrate.Calibration.__new__(calibrate.Calibration)
        cal.info = lambda *a: None
        h = 1
        d = z_of(8.0) / (H * H)
        first = {h: {"d": d, "G": 0j, "c": 0j, "ok": False,
                     "why": "weak probe response", "refined": False}}
        calls = []

        def steps(*a, **k):
            calls.append(k.get("targets"))
            if len(calls) == 1:
                return {x: dict(r) for x, r in first.items()}
            return {h: {"d": d, "G": 1000.0 + 0j, "c": 0.03 + 0j,
                        "ok": False, "why": "little improvement",
                        "refined": False, "resid": d / 2}}
            yield
        cal.point_steps = steps
        cal.plan = lambda m, v, cruise_s=None: (30.0, None)
        gen = cal.point_retry(M(), 20.0, 1, 1.0)
        try:
            gen.send(None)
            self.fail("point_retry yielded")
        except StopIteration as e:
            r = e.value[h]
        self.assertEqual(len(calls), 2)     # first run, long probe; no retry
        self.assertEqual(r["why"], "little improvement")
        self.assertFalse(r["ok"])


@unittest.skipIf(np is None, "numpy missing")
class H4Cap(unittest.TestCase):
    """models.CAP[4] = 0.06 (0.045 until 0.15.1).  Issue #39, Y H4 at
    10 mm/s on 0.9 deg motors (period 0.4 mm): d and G of the report give
    0.0473 rad for 8.56 um, rejected as "correction too large" before any
    run measured it."""

    def test_cap(self):
        self.assertEqual(calibrate.CAP[4], 0.06)
        self.assertIs(calibrate.CAP, models.CAP)


if __name__ == "__main__":
    unittest.main()
