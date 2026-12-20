"""measure.harmonic_lockin(): harmonics below WINDOW_BELOW_HZ read with a
detrend + Hann window (same amplitude scale, slow drift rejected), the rest
detrended and rectangular (audit #19: the offset - gravity on Z - leaked
into a lock-in over a non-integer number of periods).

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
    measure = load("measure")


@unittest.skipIf(np is None, "numpy needed")
class Window(unittest.TestCase):
    def signal(self, drift):
        n = 2000
        th = np.linspace(0.0, 2 * np.pi * 23.3, n)   # 23.3 cycles
        x = np.linspace(-1.0, 1.0, n)
        a = 2.0 * np.cos(th + 0.6) + 0.5 * np.cos(2 * th - 1.0) \
            + drift * (x + 0.8 * np.cos(np.pi * x))
        return a, th

    def test_amplitude_and_drift(self):
        a, th = self.signal(30.0)
        z = measure.harmonic_lockin(a, th, [1, 2], 25.0)   # H1 25, H2 50 Hz
        self.assertAlmostEqual(abs(z[1]), 2.0, delta=0.15)
        self.assertAlmostEqual(np.angle(z[1]), 0.6, delta=0.05)
        rect = 2.0 * np.mean(a * np.exp(-1j * th))
        # the slow drift leaks into the rectangular H1, not the windowed one
        self.assertGreater(abs(rect - 2.0 * np.exp(0.6j)),
                           5 * abs(z[1] - 2.0 * np.exp(0.6j)))
        # H2 at 50 Hz: rectangular over the detrended samples
        self.assertEqual(z[2], 2.0 * np.mean(measure.detrend(a)
                                             * np.exp(-2j * th)))

    def test_three_axes(self):
        a, th = self.signal(5.0)
        z = measure.harmonic_lockin(np.c_[a, -a, 2 * a], th, [1], 25.0)
        z1 = measure.harmonic_lockin(a, th, [1], 25.0)[1]
        np.testing.assert_allclose(z[1], [z1, -z1, 2 * z1], rtol=1e-12)

    def test_fast_offset_rejected(self):
        # 100 Hz, 23.3 periods: a gravity offset (Z) does not leak in
        a, th = self.signal(0.0)
        z = measure.harmonic_lockin(a + 9810.0, th, [1, 2], 100.0)
        self.assertAlmostEqual(abs(z[1]), 2.0, delta=0.01)
        # (H2 carries the usual rectangular leakage of H1, not the offset)
        z0 = measure.harmonic_lockin(a, th, [2], 100.0)[2]
        self.assertAlmostEqual(abs(z[2] - z0), 0.0, delta=1e-6)
        rect = 2.0 * np.mean((a + 9810.0) * np.exp(-1j * th))
        self.assertGreater(abs(rect - z[1]), 10.0)    # it did before



@unittest.skipIf(np is None, "numpy needed")
class StepHistory(unittest.TestCase):
    """Kalico bleeding-edge reports the nearest step, mainline the last one
    emitted (tests/history_probe.py); past_positions() gives the last one
    on both."""

    class Stepper:
        def __init__(self, nearest, interval=1e-4, sdir=1):
            self.nearest, self.i, self.sdir = nearest, interval, sdir

        def get_step_dist(self):
            return 0.003125

        def get_past_mcu_position(self, t):
            k = t / self.i                  # steps at 0, i, 2i, ...
            n = int(np.floor(k + 0.5)) if self.nearest else int(np.floor(k))
            return self.sdir * (n + 1)

    def test_both_conventions_give_the_last_step(self):
        v = 0.003125 / 1e-4                 # motor mm/s: a step per 100 us
        t = 0.0101037 + np.arange(977) * 1.0031e-5    # off the step grid
        for sdir in (1, -1):
            last = measure.past_positions(self.Stepper(False, sdir=sdir), t,
                                          v, "last-edge")
            raw = measure.past_positions(self.Stepper(True, sdir=sdir), t,
                                         v, "last-edge")
            fixed = measure.past_positions(self.Stepper(True, sdir=sdir), t,
                                           v, "nearest-edge")
            self.assertGreater(np.mean(raw != last), 0.4)    # half ahead
            np.testing.assert_array_equal(fixed, last)


@unittest.skipIf(np is None, "numpy needed")
class AccelIntegrity(unittest.TestCase):
    """Kalico review: lost samples."""

    def test_sample_gap(self):
        t = np.arange(0.0, 1.0, 1 / 3200.0)
        gap, med = measure.sample_gap(t, 0.1, 0.9)
        self.assertAlmostEqual(med, 1 / 3200.0)
        self.assertLess(gap, 2 * med)
        t = np.concatenate([t[:1000], t[1100:]])     # 31 ms lost
        gap, med = measure.sample_gap(t, 0.1, 0.9)
        self.assertGreater(gap, 0.03)
        self.assertEqual(measure.sample_gap(t, 2.0, 3.0), (0.0, 0.0))

if __name__ == "__main__":
    unittest.main()
