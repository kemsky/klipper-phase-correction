"""Runner.kin_limits() (Kalico review): the limits the kinematics apply to
a calibration stroke, read through a trial Move like the toolhead does.
Kalico's limited_corexy treats max_velocity as a motor speed and uses
per-axis accelerations; a CoreXY single-motor stroke is a diagonal.

    python -m unittest discover tests
"""
import math
import os
import sys
import types
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from _pc import load  # noqa: E402

try:
    import numpy as np
except ImportError:
    np = None

if np is not None:
    measure = load("measure")

MOD = types.ModuleType("fake_toolhead_for_kin_limits")
sys.modules[MOD.__name__] = MOD


class Move:
    """klippy toolhead.Move (the part check_move uses)."""

    def __init__(self, toolhead, start_pos, end_pos, speed):
        self.toolhead = toolhead
        self.axes_d = [e - s for s, e in zip(start_pos, end_pos)]
        self.move_d = math.sqrt(sum(d * d for d in self.axes_d[:3]))
        self.is_kinematic_move = True
        self.accel = toolhead.max_accel
        self.max_cruise_v2 = min(speed, toolhead.max_velocity) ** 2

    def limit_speed(self, speed, accel):
        self.max_cruise_v2 = min(self.max_cruise_v2, speed * speed)
        self.accel = min(self.accel, accel)


class LimitedCoreXY:
    """Kalico kinematics/limited_corexy.py check_move (scale_xy_accel off)."""
    max_x_accel = max_y_accel = 6000.0

    def check_move(self, move):
        max_v, _ = move.toolhead.get_max_velocity()
        x, y = move.axes_d[:2]
        ab = max(abs(x + y), abs(x - y))
        max_v *= move.move_d / ab
        xo, yo = x / self.max_x_accel, y / self.max_y_accel
        move.limit_speed(max_v, move.move_d / max(abs(xo + yo),
                                                  abs(xo - yo)))


class Plain:
    def check_move(self, move):
        pass


class Broken:
    def check_move(self, move):
        raise RuntimeError("Must home axis first")


class Toolhead:
    max_velocity, max_accel = 300.0, 10000.0

    def __init__(self, kin):
        self.kin = kin

    def get_position(self):
        return [150.0, 150.0, 10.0, 0.0]

    def get_kinematics(self):
        return self.kin

    def get_max_velocity(self):
        return self.max_velocity, self.max_accel


Move.__module__ = Toolhead.__module__ = MOD.__name__
MOD.Move = Move


@unittest.skipIf(np is None, "numpy needed")
class KinLimits(unittest.TestCase):
    def runner(self, kin):
        r = measure.Runner.__new__(measure.Runner)
        r.machine_velocity, r.machine_accel = 300.0, 10000.0
        r.toolhead = Toolhead(kin)
        r.center = np.array([150.0, 150.0, 10.0])
        return r

    def motor(self, u):
        return types.SimpleNamespace(name="stepper_x", center=None,
                                     u=np.array(u, dtype=float))

    def test_limited_corexy_diagonal(self):
        # CoreXY motor A: (0.5, 0.5) per motor mm, a 45 deg diagonal
        v, a, limited = self.runner(LimitedCoreXY()).kin_limits(
            self.motor([0.5, 0.5, 0.0]))
        self.assertAlmostEqual(v, 300.0 / math.sqrt(2), places=6)
        self.assertAlmostEqual(a, 6000.0 / math.sqrt(2), places=6)
        self.assertTrue(limited)

    def test_limited_corexy_axis(self):
        v, a, limited = self.runner(LimitedCoreXY()).kin_limits(
            self.motor([1.0, 0.0, 0.0]))
        self.assertAlmostEqual(v, 300.0)
        self.assertAlmostEqual(a, 6000.0)
        self.assertTrue(limited)

    def test_plain_and_unreadable(self):
        for kin in (Plain(), Broken()):
            self.assertEqual(self.runner(kin).kin_limits(
                self.motor([0.5, 0.5, 0.0])), (300.0, 10000.0, False))


if __name__ == "__main__":
    unittest.main()
