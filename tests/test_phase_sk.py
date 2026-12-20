# phase_sk.c (the step generation wrapper) built stand-alone against stub
# headers of the K1 series Klipper's layout (tests/csk) and driven through
# ctypes: the shift added to the position, no jump at the end of a very
# short move (audit of 0.12.2:
# a move under 20 us returned the uncorrected position at its end).
# Skipped without a C compiler, unless PC_TEST_HARNESS names a harness.so
# built elsewhere: one built for the K1's CPU (tests/README.md, "On the
# printer itself") runs these tests on the printer.
import cmath
import ctypes
import math
import os
import shutil
import subprocess
import sys
import tempfile
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from _pc import load  # noqa: E402

models = load("models")
PREBUILT = os.environ.get("PC_TEST_HARNESS")    # harness built elsewhere
CC = shutil.which("cc") or shutil.which("gcc")
K = 2 * math.pi / 0.8          # rad per motor mm (0.8 mm electrical period)
MAG = 0.01                     # mm


def build():
    out = PREBUILT
    if not out:
        out = os.path.join(tempfile.mkdtemp(), "harness.so")
        subprocess.run([CC, "-shared", "-fPIC", "-O2", "-Wall", "-o", out,
                        "-I", os.path.join(HERE, "csk"),
                        os.path.join(HERE, "csk", "harness.c"), "-lm"],
                       check=True, capture_output=True, text=True)
    lib = ctypes.CDLL(out)
    d = ctypes.c_double
    lib.phase_sk_alloc.restype = ctypes.c_void_p
    lib.harness_inner.restype = ctypes.c_void_p
    lib.phase_sk_attach.argtypes = [ctypes.c_void_p, ctypes.c_void_p]
    lib.phase_sk_set_params.argtypes = [ctypes.c_void_p] + [d] * 8
    lib.phase_sk_set_harmonics.argtypes = [ctypes.c_void_p, ctypes.c_int,
                                           ctypes.POINTER(ctypes.c_int)]
    lib.phase_sk_set_table.argtypes = [ctypes.c_void_p, ctypes.c_int,
                                       ctypes.c_int, ctypes.c_int,
                                       ctypes.POINTER(d), ctypes.POINTER(d),
                                       ctypes.POINTER(d)]
    lib.harness_pos.argtypes = [ctypes.c_void_p] + [d] * 5
    lib.harness_pos.restype = d
    lib.harness_queue.argtypes = [ctypes.c_void_p, ctypes.c_int,
                                  ctypes.POINTER(d), ctypes.POINTER(d),
                                  ctypes.POINTER(d), d, ctypes.c_int, d]
    lib.harness_queue.restype = d
    lib.phase_sk_lookback.restype = d
    lib.phase_sk_presync.argtypes = [ctypes.c_void_p]
    lib.phase_sk_presync.restype = ctypes.c_int
    return lib


class SkStruct(ctypes.Structure):
    """struct stepper_kinematics as tests/csk/itersolve.h defines it."""
    _fields_ = [("step_dist", ctypes.c_double), ("commanded_pos", ctypes.c_double),
                ("sc", ctypes.c_void_p), ("last_flush_time", ctypes.c_double),
                ("last_move_time", ctypes.c_double), ("tq", ctypes.c_void_p),
                ("active_flags", ctypes.c_int),
                ("gen_steps_pre_active", ctypes.c_double),
                ("gen_steps_post_active", ctypes.c_double),
                ("calc_position_cb", ctypes.c_void_p),
                ("post_cb", ctypes.c_void_p)]


def peek(lib, sk):
    """(trap queue, step queue, step distance, commanded position, pre,
    post) of a kinematics, read through phase_sk_peek."""
    d = ctypes.c_double
    tq, sc = ctypes.c_void_p(), ctypes.c_void_p()
    dist, pos, pre, post = d(), d(), d(), d()
    lib.phase_sk_peek.argtypes = [ctypes.c_void_p] + [ctypes.c_void_p] * 2 \
        + [ctypes.c_void_p] * 4
    lib.phase_sk_peek(sk, ctypes.byref(tq), ctypes.byref(sc),
                      ctypes.byref(dist), ctypes.byref(pos),
                      ctypes.byref(pre), ctypes.byref(post))
    return (tq.value, sc.value, dist.value, pos.value, pre.value, post.value)


def fields(sk):
    """The struct behind a stepper_kinematics pointer, writable."""
    return ctypes.cast(sk, ctypes.POINTER(SkStruct)).contents


@unittest.skipIf(not CC and not PREBUILT, "no C compiler")
class StateHandOver(unittest.TestCase):
    """In the K1 series Klipper the wrapper IS the stepper's kinematics:
    attach starts from the inner one's state, then klippy writes the step
    queue, the step distance, the trap queue and the commanded position
    onto the wrapper (and the step solver keeps the commanded position
    there), while the active axes and the generation windows come from
    the inner one (an input shaper changes them).  A stale inner commanded
    position would make the next set_stepper_kinematics() offset the whole
    difference at once ("Invalid sequence")."""

    def setUp(self):
        self.lib = lib = build()
        self.sk = lib.phase_sk_alloc()
        self.inner = fields(lib.harness_inner())
        lib.phase_sk_attach(self.sk, lib.harness_inner())
        self.w = fields(self.sk)
        lib.phase_sk_detach.argtypes = [ctypes.c_void_p]
        lib.phase_sk_adopt.argtypes = [ctypes.c_void_p, ctypes.c_void_p]

    def test_attach_takes_the_inner_state(self):
        w = self.w
        self.assertEqual((w.tq, w.sc, w.step_dist, w.commanded_pos),
                         (0x1234, 0x5678, 0.01, 12.5))
        self.assertEqual((w.gen_steps_pre_active, w.gen_steps_post_active),
                         (0.25, 0.5 + self.lib.phase_sk_lookback()))
        self.assertEqual((self.inner.commanded_pos, self.inner.tq),
                         (12.5, 0x1234))       # nothing moved yet

    def test_wrapper_state_flows_to_the_inner(self):
        # klippy set these on the wrapper (it is the stepper's kinematics);
        # the inner one still has the old values
        w, inner = self.w, self.inner
        w.step_dist, w.commanded_pos = 0.0125, 4321.5
        w.tq, w.sc = 0x4321, 0x8765
        w.last_flush_time, w.last_move_time = 7.5, 7.25
        self.assertEqual(self.lib.phase_sk_presync(self.sk), 0)  # same windows
        self.assertEqual((inner.step_dist, inner.commanded_pos,
                          inner.tq, inner.sc), (0.0125, 4321.5, 0x4321, 0x8765))
        self.assertEqual((inner.last_flush_time, inner.last_move_time),
                         (7.5, 7.25))

    def test_windows_and_axes_come_from_the_inner(self):
        # an input shaper changes its windows at run time
        self.inner.gen_steps_pre_active = 0.1
        self.inner.gen_steps_post_active = 0.05
        self.inner.active_flags = 3
        self.assertEqual(self.lib.phase_sk_presync(self.sk), 1)  # changed
        w = self.w
        self.assertAlmostEqual(w.gen_steps_pre_active, 0.1)
        self.assertAlmostEqual(w.gen_steps_post_active,
                               0.05 + self.lib.phase_sk_lookback())
        self.assertEqual(w.active_flags, 3)
        self.assertEqual(self.lib.phase_sk_presync(self.sk), 0)

    def test_detach_hands_the_progress_back(self):
        w, inner = self.w, self.inner
        w.commanded_pos = 99.0
        w.last_flush_time, w.last_move_time = 3.0, 2.5
        self.lib.phase_sk_detach(self.sk)
        self.assertEqual((inner.commanded_pos, inner.last_flush_time,
                          inner.last_move_time), (99.0, 3.0, 2.5))
        self.assertEqual(self.lib.phase_sk_presync(self.sk), 0)  # no inner

    def test_adopt_keeps_the_wrapper_state(self):
        # klippy put a new kinematics on the stepper (an input shaper
        # update): a fresh object, at position 0 and no generation time.
        # The wrapper knows where it is and hands that to the new inner.
        w = self.w
        w.commanded_pos, w.last_flush_time = 55.5, 9.0
        fresh = SkStruct()
        fresh.gen_steps_pre_active, fresh.gen_steps_post_active = 0.02, 0.2
        ptr = ctypes.addressof(fresh)
        self.lib.phase_sk_adopt(self.sk, ptr)
        self.assertEqual((fresh.commanded_pos, fresh.last_flush_time,
                          fresh.tq, fresh.sc, fresh.step_dist),
                         (55.5, 9.0, 0x1234, 0x5678, 0.01))
        self.assertEqual(peek(self.lib, self.sk)[4:],
                         (0.02, 0.2 + self.lib.phase_sk_lookback()))
        self.assertEqual((w.commanded_pos, w.last_flush_time), (55.5, 9.0))


@unittest.skipIf(not CC and not PREBUILT, "no C compiler")
class PhaseSk(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.lib = lib = build()
        sk = lib.phase_sk_alloc()
        lib.phase_sk_attach(sk, lib.harness_inner())
        # vmin 1, full gain from 5 mm/s, no fade, no direction band
        lib.phase_sk_set_params(sk, 0.0, 0.0, K, 1.0, 5.0, 0.0, 0.0, 0.0)
        hs = (ctypes.c_int * 1)(1)
        lib.phase_sk_set_harmonics(sk, 1, hs)
        arr = ctypes.c_double * 1
        for d in (0, 1):
            lib.phase_sk_set_table(sk, d, 0, 1, arr(10.0), arr(MAG),
                                   arr(0.3))
        cls.sk = sk

    def pos(self, start, move_t, v, a, t):
        return self.lib.harness_pos(self.sk, start, move_t, v, a, t)

    def shift(self, p):
        return MAG * math.sin(K * p + 0.3)

    def test_peek_reads_inner_without_writing(self):
        # the layout check reads the firmware's struct through this
        # build's layout before attach writes anything
        self.assertEqual(peek(self.lib, self.lib.harness_inner()),
                         (0x1234, 0x5678, 0.01, 12.5, 0.25, 0.5))

    def test_shift_in_a_long_move(self):
        for t in (0.0, 0.00001, 0.001, 0.05, 0.1):
            p = 1.0 + 100.0 * t
            self.assertAlmostEqual(self.pos(1.0, 0.1, 100.0, 0.0, t),
                                   p + self.shift(p), delta=1e-7)

    def test_short_move_is_corrected(self):
        # 10 us at 100 mm/s: before the fix its end was uncorrected
        for move_t in (0.000002, 0.00001, 0.000019, 0.00003):
            for t in (0.0, move_t / 2, move_t):
                p = 2.0 + 100.0 * t
                self.assertAlmostEqual(
                    self.pos(2.0, move_t, 100.0, 0.0, t),
                    p + self.shift(p), delta=1e-7, msg=(move_t, t))

    def test_no_jump_between_moves(self):
        # long - short - long at 150 mm/s, accelerating slightly: the
        # corrected position is continuous at both junctions
        a, v0, p0 = 2000.0, 150.0, 3.0
        moves = [(0.01, ), (0.000008, ), (0.01, )]
        start, v = p0, v0
        prev_end = None
        for (mt,) in moves:
            first = self.pos(start, mt, v, a, 0.0)
            if prev_end is not None:
                self.assertAlmostEqual(first, prev_end, delta=2e-6)
            prev_end = self.pos(start, mt, v, a, mt)
            start += (v + 0.5 * a * mt) * mt
            v += a * mt

    def test_standstill_and_slow(self):
        self.assertEqual(self.pos(1.0, 0.1, 0.0, 0.0, 0.05), 1.0)
        self.assertEqual(self.pos(1.0, 0.1, 0.5, 0.0, 0.05), 1.0 + 0.025)



USTEP256 = 0.04 / 256.0        # mm: a 256-microstep step on a 0.8 mm period


@unittest.skipIf(not CC and not PREBUILT, "no C compiler")
class QueuedMoves(unittest.TestCase):
    """Issue #9: moves linked in a queue like Klipper's trapq.  The velocity
    window must be the same on both sides of every junction, and a cruise
    piece of a few femtoseconds must keep its shift; else the position
    jumps by microsteps and two steps land on one clock tick
    (stepcompress "Invalid sequence")."""

    @classmethod
    def setUpClass(cls):
        cls.lib = lib = build()
        sk = lib.phase_sk_alloc()
        lib.phase_sk_attach(sk, lib.harness_inner())
        # speed dependent tables, different per direction, a direction band:
        # a different velocity estimate gives a different shift
        lib.phase_sk_set_params(sk, 0.0, 0.0, K, 1.0, 5.0, 0.0, 0.0, 2.0)
        hs = (ctypes.c_int * 2)(1, 2)
        lib.phase_sk_set_harmonics(sk, 2, hs)
        arr = ctypes.c_double * 3
        v = arr(10.0, 80.0, 250.0)
        for d, sign in ((0, 1.0), (1, -1.0)):
            lib.phase_sk_set_table(sk, d, 0, 3, v, arr(0.004, 0.012, 0.002),
                                   arr(0.3 * sign, 1.4, -2.0))
            lib.phase_sk_set_table(sk, d, 1, 3, v, arr(0.001, 0.003, 0.006),
                                   arr(-0.7, 0.2 * sign, 2.5))
        cls.sk = sk

    def test_full_table(self):
        # 32 speed points (16 until 9. 12. 2026): every interval and both
        # ends are found, as models.lookup does; one more is refused and
        # leaves the table as it was
        lib = self.lib
        sk = lib.phase_sk_alloc()
        lib.phase_sk_attach(sk, lib.harness_inner())
        lib.phase_sk_set_params(sk, 0.0, 0.0, K, 1.0, 5.0, 0.0, 0.0, 0.0)
        lib.phase_sk_set_harmonics(sk, 1, (ctypes.c_int * 1)(1))
        n = 32
        table = [(10.0 + 7.0 * i, 0.002 + 0.0003 * ((i * 5) % 7),
                  0.4 * ((i * 3) % 11) - 2.0) for i in range(n)]
        arr = ctypes.c_double * n
        cols = [arr(*[p[k] for p in table]) for k in range(3)]
        for d in (0, 1):
            self.assertEqual(
                lib.phase_sk_set_table(sk, d, 0, n, *cols), 0)
        more = ctypes.c_double * (n + 1)
        z = more(*range(n + 1))
        self.assertEqual(lib.phase_sk_set_table(sk, 1, 0, n + 1, z, z, z),
                         -1)
        speeds = [6.0, 10.0, 12.0] + [p[0] for p in table[1:]] + [
            p[0] + 3.5 for p in table] + [400.0]
        for v in speeds:
            t = 0.5
            got = lib.harness_pos(sk, 0.0, 1.0, v, 0.0, t) - v * t
            c = models.lookup(table, v)
            want = abs(c) * math.sin(K * v * t + cmath.phase(c))
            self.assertAlmostEqual(got, want, delta=2e-8, msg=v)

    def q(self, moves, idx, t, start=5.0):
        n = len(moves)
        d = ctypes.c_double * n
        return self.lib.harness_queue(
            self.sk, n, d(*[m[0] for m in moves]), d(*[m[1] for m in moves]),
            d(*[m[2] for m in moves]), start, idx, t)

    def junctions(self, moves):
        """|corrected end of move i - corrected start of move i+1|"""
        return [abs(self.q(moves, i, moves[i][0])
                    - self.q(moves, i + 1, 0.0))
                for i in range(len(moves) - 1)]

    def test_accel_into_cruise(self):
        # 0.05 s at 3000 mm/s^2 from 20 mm/s, then cruise at 170 mm/s
        moves = [(0.05, 20.0, 3000.0), (0.2, 170.0, 0.0)]
        for jump in self.junctions(moves):
            self.assertLess(jump, 1e-9)

    def test_femtosecond_cruise_piece(self):
        # the reporter's case: a 5 fs cruise piece between accel and cruise,
        # and a negative-duration piece as Klipper also makes them
        for tiny in (5e-15, 1e-18, -1e-18):
            moves = [(0.04, 30.0, 2500.0), (tiny, 130.0, 0.0),
                     (0.1, 130.0, 0.0)]
            for jump in self.junctions(moves):
                self.assertLess(jump, 1e-9, msg=tiny)
            mid = self.q(moves, 1, max(tiny, 0.0) / 2)
            self.assertAlmostEqual(mid, self.q(moves, 2, 0.0), delta=1e-9)

    def test_corner_velocity_kink(self):
        # a corner: the motor speed drops from 150 to 60 mm/s at the
        # junction (as a CoreXY motor does), then a short shaper-like piece
        moves = [(0.03, 150.0, 0.0), (0.000005, 60.0, 0.0),
                 (0.03, 60.0, 0.0)]
        for jump in self.junctions(moves):
            self.assertLess(jump, 1e-9)

    def test_direction_reversal(self):
        moves = [(0.02, 40.0, -4000.0), (0.02, -40.0, 0.0)]
        for jump in self.junctions(moves):
            self.assertLess(jump, 1e-9)

    def test_no_jump_inside_a_move(self):
        # the old code switched from a forward to a backward window 20 us
        # into every move
        moves = [(0.01, 150.0, 0.0), (0.05, 150.0, 2000.0)]
        lb = self.lib.phase_sk_lookback()
        a = self.q(moves, 1, lb - 1e-9)
        b = self.q(moves, 1, lb + 1e-9)
        self.assertLess(abs(a - b), 0.01 * USTEP256)

    def test_cruise_shift_matches_standalone(self):
        # in a steady cruise the queued and the stand-alone paths agree:
        # existing calibrations stay valid
        moves = [(0.05, 120.0, 0.0), (0.05, 120.0, 0.0)]
        for t in (0.0, 0.00001, 0.003):
            queued = self.q(moves, 1, t)
            alone = self.lib.harness_pos(self.sk, 5.0 + 120.0 * 0.05, 0.05,
                                         120.0, 0.0, t)
            self.assertAlmostEqual(queued, alone, delta=1e-9)

    def test_first_move_after_head(self):
        # nothing before the first move: clamped at the head sentinel, no
        # read outside the queue, finite result
        moves = [(0.02, 0.0, 3000.0)]
        for t in (0.0, 0.000005, 0.0001):
            self.assertTrue(math.isfinite(self.q(moves, 0, t)))

    def test_presync_extends_post_active(self):
        lib, d = self.lib, ctypes.c_double
        tq, pos, pre, post = ctypes.c_void_p(), d(), d(), d()
        tq, sc, dist, pos, pre, post = peek(self.lib, self.sk)
        self.assertEqual((tq, sc, dist, pos, pre),
                         (0x1234, 0x5678, 0.01, 12.5, 0.25))
        self.assertAlmostEqual(post, 0.5 + lib.phase_sk_lookback())
        self.assertEqual(lib.phase_sk_presync(self.sk), 0)   # no creep

if __name__ == "__main__":
    unittest.main()
