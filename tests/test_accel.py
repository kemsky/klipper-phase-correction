# Unit tests for phase_correction/accel.py (no klippy, no numpy):
#   python3 -m unittest tests/test_accel.py
import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from _pc import load  # noqa: E402

accel = load("accel")
PRESENT = ["adxl345 bed", "adxl345 toolhead"]


class Pick(unittest.TestCase):
    def test_order(self):
        rt = [("x", "adxl345 toolhead"), ("y", "adxl345 bed")]
        # command per motor > command all > setting per motor > all > auto
        for choices, want in (
                ([("a", "p_m"), ("b", "p_a"), ("c", "s_m"), ("d", "s_a")],
                 ("a", "p_m")),
                ([(None, "p_m"), ("b", "p_a"), ("c", "s_m"), ("d", "s_a")],
                 ("b", "p_a")),
                ([(None, "p_m"), (None, "p_a"), ("c", "s_m"), ("d", "s_a")],
                 ("c", "s_m")),
                ([(None, "p_m"), ("", "p_a"), (None, "s_m"), ("d", "s_a")],
                 ("d", "s_a"))):
            self.assertEqual(accel.pick("stepper_y", "y", choices, rt,
                                        PRESENT), want)

    def test_resonance_tester(self):
        rt = [("x", "adxl345 toolhead"), ("y", "adxl345 bed")]
        # bed slinger: the Y motor gets the bed chip
        self.assertEqual(accel.pick("stepper_y", "y", [], rt, PRESENT),
                         ("adxl345 bed", "[resonance_tester]"))
        self.assertEqual(accel.pick("stepper_x", "x", [], rt, PRESENT)[0],
                         "adxl345 toolhead")
        # CoreXY motor with separate X / Y chips: the X one
        self.assertEqual(accel.from_resonance_tester(rt, "xy"),
                         "adxl345 toolhead")
        self.assertEqual(accel.from_resonance_tester(
            [("xy", "adxl345")], "y"), "adxl345")
        # Kalico accel_chips: one ("xy", chip) per entry - the first wins,
        # the source says which others were possible
        rt = [("xy", "adxl345 bed"), ("xy", "adxl345 toolhead")]
        chip, source = accel.pick("stepper_x", "xy", [], rt, PRESENT)
        self.assertEqual(chip, "adxl345 bed")
        self.assertEqual(source, "[resonance_tester], also possible: "
                                 "adxl345 toolhead")
        self.assertTrue(accel.ambiguous(source))
        self.assertFalse(accel.ambiguous("accel_chip (panel)"))

    def test_fallbacks(self):
        chip, source = accel.pick("stepper_x", "x", [], [], PRESENT)
        self.assertEqual(chip, PRESENT[0])
        self.assertTrue(source.startswith("first accelerometer in the "
                                          "config, also present: "))
        self.assertTrue(accel.ambiguous(source))
        self.assertEqual(accel.pick("stepper_x", "x", [], [], PRESENT[:1]),
                         (PRESENT[0], "first accelerometer in the config"))
        self.assertEqual(accel.pick("stepper_x", "x", [], [], []),
                         (None, "none found"))

    def test_is_chip(self):
        for n, ok in (("adxl345", True), ("adxl345 toolhead", True),
                      ("beacon", True), ("beacon model default", False),
                      ("lis2dw", True), ("stepper_x", False), ("", False)):
            self.assertEqual(accel.is_chip(n), ok, n)

    def test_motor_axis(self):
        self.assertEqual(accel.motor_axis([0.7071, 0.7071, 0]), "xy")
        self.assertEqual(accel.motor_axis([0, 1, 0]), "y")


if __name__ == "__main__":
    unittest.main()
