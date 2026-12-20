# Regression tests for the code audit of 11 Dec 2026 (0.16.0-beta.2):
#   python3 -m unittest tests/test_audit_20261211.py
import math
import os
import re
import sys
import types
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
if "chelper" not in sys.modules:              # core imports it (klippy)
    sys.modules["chelper"] = types.ModuleType("chelper")
from _pc import load  # noqa: E402

profiles = load("profiles")
HS = [1, 2, 4]
PTS = [(20.0, 0.02, 0.5), (100.0, 0.02, 0.5)]


def tabs(pts=PTS, h=2):
    t = profiles.empty_tables(HS)
    for d in (0, 1):
        t[d][h] = list(pts)
    return t


class GainRamp(unittest.TestCase):
    """A gain that changes while the motor moves (a correction that ends or
    starts mid-print; the TRIM gain of the full plugin): the shift moves by
    at most a quarter of a microstep per step generation (a jump shut
    klippy down)."""

    def test_small_steps_to_the_target(self):
        stepper = load("stepper")
        st = stepper.CorrectedStepper.__new__(stepper.CorrectedStepper)
        dist = 40.0 / 200 / 256
        k = 2 * math.pi / 0.8
        st.pc = types.SimpleNamespace(harmonics=HS)
        st.stepper = types.SimpleNamespace(get_step_dist=lambda: dist)
        t = tabs([(20.0, 0.10, 0.0)], 1)
        t[0][2] = [(20.0, 0.04, 0.0)]
        for start, want in ((0.7, 1.3), (1.3, 0.7), (1.0, 1.001)):
            st.pushed_gain, n = start, 0
            while st.pushed_gain != want:
                g = st.ramp_gain(t, want, k)
                self.assertLessEqual(abs(g - st.pushed_gain) * 0.14 / k,
                                     0.2501 * dist)
                st.pushed_gain, n = g, n + 1
                self.assertLess(n, 200)
        st.pushed_gain = None           # nothing in C yet: at once
        self.assertEqual(st.ramp_gain(t, 1.3, k), 1.3)
        st.pushed_gain = 1.0            # no tables: nothing to ramp
        self.assertEqual(st.ramp_gain(tabs([]), 1.3, k), 1.3)


class McuName(unittest.TestCase):
    def test_settings_are_lower_case(self):
        # [mcu EBB]: configfile keeps the settings under "mcu ebb"
        with open(os.path.join(os.path.dirname(os.path.abspath(__file__)),
                               "..", "phase_correction", "__init__.py"),
                  encoding="utf-8") as f:
            src = f.read()
        body = re.search(r"    def mcu_section\(.*?(?=\n    def )", src,
                         re.S).group(0)
        ns = {}
        exec("import logging\n" + re.sub(r"(?m)^    ", "", body), ns)
        cfg = types.SimpleNamespace(get_status=lambda t: {"settings": {
            "mcu": {"serial": "a"}, "mcu ebb": {"canbus_uuid": "1"}}})
        pc = types.SimpleNamespace(
            printer=types.SimpleNamespace(lookup_object=lambda n: cfg),
            reactor=types.SimpleNamespace(monotonic=lambda: 0.0))
        self.assertEqual(ns["mcu_section"](pc, "EBB"), {"canbus_uuid": "1"})
        self.assertEqual(ns["mcu_section"](pc, "mcu"), {"serial": "a"})
        self.assertEqual(ns["mcu_section"](pc, "other"), {})


if __name__ == "__main__":
    unittest.main()
