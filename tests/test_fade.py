# A correction that ends or starts while the motor moves (reference lost
# mid-print): the shift fades in small steps, it never jumps (several steps
# on one clock tick: "Invalid sequence", klippy shuts down).
#   python3 -m unittest tests/test_fade.py
import ctypes
import math
import os
import sys
import types
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
if "chelper" not in sys.modules:              # core imports it (klippy)
    sys.modules["chelper"] = types.ModuleType("chelper")
from _pc import load  # noqa: E402
try:
    import test_phase_sk as tps
except ImportError:
    tps = None

stepper, profiles = load("stepper", "profiles")
DIST = 40.0 / 200 / 256


@unittest.skipIf(tps is None or not (tps.CC or tps.PREBUILT),
                 "no C compiler")
class Pending(unittest.TestCase):
    """phase_sk_pending(): the shift where step generation stands."""

    @classmethod
    def setUpClass(cls):
        cls.lib = lib = tps.build()
        d = ctypes.c_double
        for f in (lib.harness_pending, lib.harness_queue):
            f.argtypes = [ctypes.c_void_p, ctypes.c_int, ctypes.POINTER(d),
                          ctypes.POINTER(d), ctypes.POINTER(d), d,
                          ctypes.c_int, d]
            f.restype = d
        lib.phase_sk_set_mute.argtypes = [ctypes.c_void_p, ctypes.c_int]
        cls.sk = sk = lib.phase_sk_alloc()
        lib.phase_sk_attach(sk, lib.harness_inner())
        lib.phase_sk_set_params(sk, 0.0, 0.0, tps.K, 1.0, 5.0, 0., 0., 0.)
        lib.phase_sk_set_harmonics(sk, 1, (ctypes.c_int * 1)(1))
        arr = d * 1
        for k in (0, 1):
            lib.phase_sk_set_table(sk, k, 0, 1, arr(10.0), arr(tps.MAG),
                                   arr(0.3))

    # accelerate to 100 mm/s, cruise, stop
    # (after a second at rest: the inner kinematics' window is 0.5 s)
    MOVES = [(1.0, 0.0, 0.0), (0.05, 0.0, 2000.0), (0.1, 100.0, 0.0),
             (0.05, 100.0, -2000.0)]

    def call(self, f, idx, t):
        d = ctypes.c_double * len(self.MOVES)
        c = [d(*[m[k] for m in self.MOVES]) for k in range(3)]
        return f(self.sk, len(self.MOVES), *c, 5.0, idx, t)

    def test_shift_of_the_motion(self):
        seen = 0.0
        start = [5.0, 5.0, 7.5, 17.5]
        for i, (mt, v, a) in enumerate(self.MOVES):
            if not i:
                continue
            for k in range(20):
                t = mt * k / 20.0
                inner = start[i] + (v + a / 2 * t) * t
                want = abs(self.call(self.lib.harness_queue, i, t) - inner)
                got = self.call(self.lib.harness_pending, i, t)
                self.assertAlmostEqual(got, want, delta=1e-9, msg=(i, t))
                seen = max(seen, got)
        self.assertGreater(seen, 0.9 * tps.MAG)

    def test_none_at_rest(self):
        # past the last move (the state after a flush), and muted
        for t in (0.05, 0.06, 5.0):
            self.assertAlmostEqual(self.call(self.lib.harness_pending, 3, t),
                                   0.0, delta=1e-12)
        self.lib.phase_sk_set_mute(self.sk, 1)
        try:
            self.assertEqual(self.call(self.lib.harness_pending, 2, 0.03), 0)
        finally:
            self.lib.phase_sk_set_mute(self.sk, 0)

    def test_queue_too_short(self):
        # an input shaper reads its whole window back with no check for the
        # end of the list (0.16.0-beta.4 and beta.5 sent it there): not
        # known, never a number
        for t in (0.0, 0.3, 0.5, 0.500019):
            self.assertLess(self.call(self.lib.harness_pending, 0, t), 0.0, t)
        self.assertEqual(self.call(self.lib.harness_pending, 0, 0.50003), 0)
        # the first move after a long idle is still ahead: at rest
        for t in (-1e-6, -0.9):
            self.assertEqual(self.call(self.lib.harness_pending, 0, t), 0.0)


class Fake:
    """A CorrectedStepper over fakes: the C side keeps the gain it got, the
    shift is gain * PEAK while the motor moves.  The K1 series Klipper: the
    wrapper is the stepper's own kinematics (stepper._stepper_kinematics,
    set by set_stepper_kinematics); every kinematics sits on the
    toolhead's trap queue.  is_active stays True throughout: a lost angle
    reference (f.ref = None) has to take the correction off through
    wanted(), as it did before (reconcile: "wanted (enabled, reference
    known, on the toolhead's trap queue)")."""
    PEAK = 0.14             # rad

    def __init__(self):
        st = self.st = stepper.CorrectedStepper.__new__(
            stepper.CorrectedStepper)
        t = profiles.empty_tables([1])
        for d in (0, 1):
            t[d][1] = [(20.0, self.PEAK, 0.0)]
        self.moving, self.ref, self.c_gain = True, (0, 0.0), 0.0
        self.sk, self.jumps, self.shift_was = "inner", [], 0.0
        self.mute, self.unknown, self.angle = 0, 0, 0.0
        k = st.k = 2 * math.pi / 0.8

        def set_table(w, d, slot, n, v, m, p):
            self.c_gain = m[0] * k / self.PEAK
            return 0

        def set_sk(sk):
            # MCU_stepper.set_stepper_kinematics()
            self.sk = kin._stepper_kinematics = sk
        st.plib = types.SimpleNamespace(
            phase_sk_set_harmonics=lambda *a: 0, phase_sk_set_table=set_table,
            phase_sk_presync=lambda w: 0, phase_sk_detach=lambda w: None,
            phase_sk_attach=lambda w, i: None, phase_sk_lookback=lambda: 2e-5,
            phase_sk_set_params=lambda w, o, a, *r: setattr(
                self, "angle", a),
            phase_sk_set_mute=lambda w, m: setattr(self, "mute", m),
            phase_sk_pending=self.pending)
        kin = st.stepper = types.SimpleNamespace(
            _stepqueue="sc", _stepper_kinematics="inner",
            get_step_dist=lambda: DIST, get_trapq=lambda: "tq",
            mcu_to_commanded_position=lambda m: 0.0,
            set_stepper_kinematics=set_sk)
        # phase_sk_peek(): (trap queue, step queue, step distance,
        # commanded position, pre, post) - every kinematics is on the
        # toolhead's trap queue
        st.peek = lambda sk: ("tq", "sc", DIST, 0.0, 0.0, 0.0)
        st.flib = types.SimpleNamespace(
            itersolve_get_commanded_pos=lambda sk: 0.0)
        st.ffi = types.SimpleNamespace(NULL=None,
                                       new=lambda t, v: list(v))
        st.pc = types.SimpleNamespace(
            harmonics=[1], is_active=lambda n: True,
            steppers={"s": st}, homing_muted=lambda: False,
            link_error=lambda s: 0.0,
            store=types.SimpleNamespace(tables={"s": t}),
            toolhead=types.SimpleNamespace(get_trapq=lambda: "tq"),
            # _unstack(): no input_shaper object here
            printer=types.SimpleNamespace(lookup_object=lambda n, d=None: d))
        st.name, st.wrapper = "s", "wrapper"
        st.attached = st.fading = st.tables_dirty = False
        st.inner_ref = st.inner_last = st.pushed = st.pushed_k = None
        st.pushed_gain = st.pushed_mute = st.pushed_ref = None
        st.settling = False
        st.phases = lambda: 1024
        st.k_abs = lambda: k
        st.reference = lambda: self.ref
        st.dir_sign = lambda: 1
        st.speed_params = lambda: (0.0,) * 5
        st.set_max_error = lambda e: None
        st.peek_ok = st.layout_ok = lambda i: True

    def shift(self):
        if self.mute or not self.moving:
            return 0.0
        return self.c_gain * self.PEAK / self.st.k * math.cos(self.angle)

    def pending(self, w):
        if self.unknown and not self.mute:
            return -1.0
        return abs(self.shift())

    def step(self):
        """One step generation: how far does the motor jump?"""
        self.st.reconcile()
        shift = self.shift() if self.st.attached else 0.0
        self.unknown = max(0, self.unknown - 1)
        self.jumps.append(abs(shift - self.shift_was) / DIST)
        self.shift_was = shift


class Fade(unittest.TestCase):
    def test_lost_and_back_while_moving(self):
        f = Fake()
        f.moving = False
        f.step()                # put on at rest: whole at once
        self.assertTrue(f.st.attached)
        self.assertAlmostEqual(f.c_gain, 1.0)
        f.moving = True
        f.shift_was = f.PEAK / f.st.k
        f.jumps, f.ref = [], None
        for n in range(200):
            f.step()
            if not f.st.attached:
                break
        self.assertFalse(f.st.attached)
        self.assertGreater(n, 5)        # not at once
        self.assertEqual(f.sk, "inner")
        f.ref = (0, 0.0)                # and back, still moving
        for _ in range(200):
            f.step()
        self.assertTrue(f.st.attached)
        self.assertAlmostEqual(f.c_gain, 1.0)
        self.assertLessEqual(max(f.jumps), stepper.RAMP_STEPS + 1e-6)

    def test_shift_not_known_yet(self):
        # just attached in the middle of a move, the queue too short for the
        # shaper's window: no shift until it is known, then from nothing
        for n in (1, 3):
            f = Fake()
            f.unknown = n
            for i in range(200):
                f.step()
                self.assertTrue(f.st.attached)
                if i < n:
                    self.assertEqual(f.shift_was, 0.0)
            self.assertAlmostEqual(f.c_gain, 1.0)
            self.assertFalse(f.st.settling or f.mute)
            self.assertLessEqual(max(f.jumps), stepper.RAMP_STEPS + 1e-6)
        # lost again before it was known
        f = Fake()
        f.unknown = 5
        f.step()
        f.ref = None
        f.step()
        self.assertFalse(f.st.attached or f.st.settling)
        # a homing meanwhile: looked at after it
        f = Fake()
        muted = [True]
        f.st.pc.homing_muted = lambda: muted[0]
        f.step()
        self.assertTrue(f.st.settling and f.mute)
        muted[0] = False
        for _ in range(200):
            f.step()
        self.assertAlmostEqual(f.c_gain, 1.0)
        self.assertLessEqual(max(f.jumps), stepper.RAMP_STEPS + 1e-6)

    def test_not_known_while_fading(self):
        f = Fake()
        f.moving = False
        f.step()
        f.moving, f.ref, f.unknown = True, None, 1000
        for _ in range(200):
            f.step()
        self.assertFalse(f.st.attached)     # gone once it is down to nothing
        self.assertEqual(f.c_gain, 0.0)

    def test_other_angle_while_moving(self):
        # a driver reset: the reference comes back with another angle, in
        # the middle of the fade or at once
        for gone in (0, 5):
            f = Fake()
            f.moving = False
            f.step()
            f.moving = True
            f.shift_was = f.shift()
            f.jumps = []
            f.ref = None
            for _ in range(gone):
                f.step()
            f.ref = (0, math.pi)
            for _ in range(400):
                f.step()
            self.assertAlmostEqual(f.c_gain, 1.0)
            self.assertAlmostEqual(f.angle, math.pi)
            self.assertFalse(f.st.fading or f.st.tables_dirty)
            # a rest of up to RAMP_STEPS may change its sign at once
            self.assertLessEqual(max(f.jumps), 2 * stepper.RAMP_STEPS)

    def test_other_angle_where_the_old_shift_is_zero(self):
        # the shift is a sine: that it passes zero says nothing about the
        # one of the new angle
        f = Fake()
        f.moving, f.ref = False, (0, math.pi / 2)
        f.step()
        f.moving, f.ref, f.jumps = True, (0, 0.0), []
        for _ in range(400):
            f.step()
        self.assertAlmostEqual(f.c_gain, 1.0)
        self.assertLessEqual(max(f.jumps), 2 * stepper.RAMP_STEPS)

    def test_other_angle_at_rest(self):
        # every homing measures the sub-step offset again: at once, whole
        f = Fake()
        f.moving = False
        f.step()
        f.ref = (0, 1.0)
        f.step()
        self.assertTrue(f.st.attached and not f.st.fading)
        self.assertEqual((f.c_gain, f.angle), (1.0, 1.0))

    def test_same_angle_elsewhere(self):
        f = Fake()
        f.step()
        for ref, other in (((256, math.pi / 2), False), ((0, 0.005), False),
                           ((0, 2 * math.pi), False), ((256, 0.0), True)):
            f.ref = ref
            self.assertEqual(f.st.ref_changed(), other, ref)

    def test_back_before_it_is_gone(self):
        f = Fake()
        f.moving = False
        f.step()
        f.moving, f.ref = True, None
        for _ in range(5):
            f.step()
        self.assertTrue(f.st.attached and f.st.fading)
        low = f.c_gain
        f.ref = (0, 0.0)
        f.step()
        self.assertGreater(f.c_gain, low)
        for _ in range(100):
            f.step()
        self.assertFalse(f.st.fading or f.st.tables_dirty)
        self.assertAlmostEqual(f.c_gain, 1.0)

    def test_at_rest_at_once(self):
        # DISABLE, the arms of VERIFY: at a standstill nothing lingers, and
        # after a fade that was cut short the tables come back whole
        f = Fake()
        f.moving = False
        f.step()
        f.moving, f.ref = True, None
        for _ in range(5):
            f.step()
        f.moving = False
        f.step()
        self.assertFalse(f.st.attached)
        f.ref = (0, 0.0)
        f.step()
        self.assertTrue(f.st.attached)
        self.assertAlmostEqual(f.c_gain, 1.0)


if __name__ == "__main__":
    unittest.main()
