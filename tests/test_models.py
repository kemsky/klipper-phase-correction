# Unit tests for phase_correction/models.py (no klippy, no numpy):
#   python3 -m unittest tests/test_models.py
import cmath
import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from _pc import load  # noqa: E402

models = load("models")


def c(mag, pha):
    return cmath.rect(mag, pha)


class TableModel(unittest.TestCase):
    def test_rounded_point_is_not_below_itself(self):
        # the accepted speed 20.006 rounds to 20.01; the plan speed 20.006
        # must not become a zero ramp point at the same rounded speed
        t = models.table_model([(20.006, c(.01, .5))], [20.006, 40], 40)
        speeds = [p[0] for p in t]
        self.assertEqual(speeds, sorted(set(speeds)))
        self.assertGreater(t[0][1], 0.0)

    def test_ramp_and_taper(self):
        t = models.table_model([(40, c(.01, .5)), (80, c(.02, .6))],
                               [20, 30, 40, 80, 140], 140)
        self.assertEqual(t[0], (30, 0.0, 0.5))          # ramp from zero
        self.assertEqual([p[0] for p in t], [30, 40, 80, 92.0])
        self.assertEqual(t[-1][1], 0.0)                  # taper

    def test_low_hold_h1_h2(self):
        # H1/H2 skipped at the lowest speeds hold the lowest accepted value
        # (the runtime holds end values); H4 still ramps in from zero
        pts = [(40, c(.01, .5)), (80, c(.02, .6))]
        for h in (1, 2):
            t = models.table_model(pts, [20, 30, 40, 80, 140], 140, h)
            self.assertEqual(t[0], (40, 0.01, 0.5))
        t = models.table_model(pts, [20, 30, 40, 80, 140], 140, 4)
        self.assertEqual(t[0], (30, 0.0, 0.5))

    def test_build_low_hold(self):
        m = {(1, 1): [(40, c(.01, .5), 1.0), (80, c(.01, .5), 1.0)],
             (4, 1): [(40, c(.01, .5), 1.0), (80, c(.01, .5), 1.0)]}
        tabs, _ = models.build("table", m, [20, 30, 40, 80], 80)
        self.assertEqual(tabs[(1, 1)][0][0], 40)
        self.assertEqual(tabs[(4, 1)][0], (30, 0.0, 0.5))

    def test_h4_holds_on_the_stock_wave(self):
        # stock sine wave (or a driver without MSLUT): H4 is flat in speed
        # and holds too; a custom MSLUT keeps the ramp
        for fp in ({"wavetable": "default"}, {"driver": "tmc2209"}, None):
            self.assertEqual(models.low_hold(fp), (1, 2, 4))
        self.assertEqual(models.low_hold({"wavetable": "custom-1a2b3c4d"}),
                         (1, 2))
        m = {(4, 1): [(40, c(.01, .5), 1.0), (80, c(.01, .5), 1.0)],
             (8, 1): [(40, c(.01, .5), 1.0), (80, c(.01, .5), 1.0)]}
        tabs, _ = models.build("table", m, [20, 30, 40, 80], 80,
                               models.low_hold({"wavetable": "default"}))
        self.assertEqual(tabs[(4, 1)][0], (40, 0.01, 0.5))
        self.assertEqual(tabs[(8, 1)][0], (30, 0.0, 0.5))
        tabs, _ = models.build("table", m, [20, 30, 40, 80], 80,
                               models.low_hold({"wavetable": "custom-1"}))
        self.assertEqual(tabs[(4, 1)][0], (30, 0.0, 0.5))

    def test_hold_not_across_failed_speeds(self):
        # #35: H4 measured at 20-50 mm/s but its correction failed ("no
        # improvement"), accepted only at 60: no hold below 60, a ramp from
        # zero at the highest failed speed; a speed skipped as weak (20)
        # does not count
        pts = [(60, c(.021, 1.8)), (80, c(.012, 1.9))]
        plan = [20, 30, 40, 50, 60, 80]
        hold = (1, 2, 4)
        t = models.table_model(pts, plan, 80, 4, hold)
        self.assertEqual(t[0], (60, 0.021, 1.8))         # held as before
        t = models.table_model(pts, plan, 80, 4, hold, [30, 40, 50])
        self.assertEqual(t[0], (50, 0.0, 1.8))
        self.assertEqual(t[1], (60, 0.021, 1.8))
        # failed speeds above the first accepted one change nothing here
        t = models.table_model(pts, plan, 80, 4, hold, [70])
        self.assertEqual(t[0], (60, 0.021, 1.8))
        m = {(4, 0): [(80, c(.007, 2.0), 1.0)]}
        tabs, _ = models.build("table", m, plan, 80, hold,
                               {(4, 0): [20, 60], (4, 1): [30]})
        self.assertEqual(tabs[(4, 0)][0], (60, 0.0, 2.0))

    def test_hold_only_from_slow_speeds(self):
        # Discord 8. 12. 2026 (0.9 deg, 0.4 mm): a calibration of 150-300
        # mm/s only; Y H1 held from 150 mm/s made H1 at 31.8 mm/s 3.1 ->
        # 11.9 um.  Above hold_max (100 Hz: 40 mm/s here) nothing is held
        self.assertAlmostEqual(models.hold_max(0.4), 40.0)
        self.assertAlmostEqual(models.hold_max(0.8), 80.0)
        for p in (None, 0, "x", float("nan")):
            self.assertIsNone(models.hold_max(p))
        vh = models.hold_max(0.4)
        plan = [150, 160, 181, 219, 300]
        pts = [(150, c(.022, -.14)), (181, c(.013, -.4))]
        for h in (1, 2, 4):
            t = models.table_model(pts, plan, 300, h, (1, 2, 4), (), vh)
            self.assertEqual(t[0], (130.43, 0.0, -.14))   # 150 / TAPER
            self.assertEqual(t[1], (150, 0.022, -.14))
            # no limit (old callers): held as before
            t = models.table_model(pts, plan, 300, h, (1, 2, 4))
            self.assertEqual(t[0], (150, 0.022, -.14))
        # a high plan, first accepted above its start: a ramp from the
        # planned speed below it, held harmonic or not
        pts = [(181, c(.012, -.1)), (219, c(.02, 2.5))]
        t = models.table_model(pts, plan, 300, 2, (1, 2, 4), (), vh)
        self.assertEqual(t[0], (160, 0.0, -.1))
        # a plan starting low holds as before, also from far up (weak below)
        plan = [10, 20, 30, 50, 75, 90]
        pts = [(75, c(.005, .3)), (90, c(.005, .3))]
        t = models.table_model(pts, plan, 90, 1, (1, 2), (), vh)
        self.assertEqual(t[0], (75, 0.005, .3))
        pts = [(40, c(.008, 3.0)), (90, c(.009, 3.1))]
        t = models.table_model(pts, plan, 90, 1, (1, 2), (), vh)
        self.assertEqual(t[0], (40, 0.008, 3.0))
        # a full table keeps NSPD points: the first one becomes the zero
        pts = [(150 + 5 * i, c(.01, .2)) for i in range(models.NSPD)]
        t = models.table_model(pts, [v for v, _ in pts], 300, 1, (1, 2), (),
                               vh)
        self.assertEqual(len(t), models.NSPD)
        self.assertEqual(t[0], (150, 0.0, .2))

    def test_build_passes_hold_limit(self):
        m = {(1, 1): [(150, c(.02, .1), 1.0), (200, c(.02, .1), 1.0)]}
        tabs, _ = models.build("table", m, [150, 200, 300], 300,
                               (1, 2, 4), None, 40.0)
        self.assertEqual(tabs[(1, 1)][0], (130.43, 0.0, .1))
        # static: the constant is not applied far below a high plan
        tabs, _ = models.build("static", m, [150, 200, 300], 300,
                               (1, 2, 4), None, 40.0)
        self.assertEqual(tabs[(1, 1)][0][1], 0.0)
        self.assertEqual([p[0] for p in tabs[(1, 1)]],
                         [130.43, 150, 200, 230.0])
        tabs, _ = models.build("static", m, [150, 200, 300], 300)
        self.assertEqual([p[0] for p in tabs[(1, 1)]], [150, 200, 230.0])

    def test_failed_split_model_reason(self):
        # SPLIT=1 rejects a row with either wording of its residual gate
        m = models
        self.assertTrue(m._failed("model does not fit (other sense fits "
                                  "better)"))
        self.assertFalse(m._failed("weak probe response"))

    def test_failed_from_report(self):
        rows = [
            {"h": 4, "dir": 1, "speed": 30, "ok": False,
             "why": "no improvement"},
            {"h": 4, "dir": -1, "speed": 20, "ok": False,
             "why": "inconsistent probes twice"},
            {"h": 4, "dir": 1, "speed": 20, "ok": False,
             "why": "weak probe response"},
            {"h": 1, "dir": 1, "speed": 20, "ok": False,
             "why": "below noise"},
            {"h": 4, "dir": 1, "speed": 40, "ok": False,
             "why": "correction too large"},
            {"h": 4, "dir": 1, "speed": 60, "ok": True, "why": None},
        ]
        self.assertEqual(models.failed_from_report(rows, [1, 2, 4]),
                         {(4, 1): [30.0, 40.0], (4, 0): [20.0]})
        # SPLIT=1: a member's own reason, or the row's when the row failed
        split = [
            {"h": 4, "dir": 1, "speed": 30, "ok": False,
             "why": "no improvement", "split": {"members": {
                 "y": {"ok": False, "why": None},
                 "y1": {"ok": False, "why": None}}}},
            {"h": 4, "dir": 1, "speed": 40, "ok": True, "why": None,
             "split": {"members": {
                 "y": {"ok": False, "why": "correction too large"},
                 "y1": {"ok": True, "why": None}}}},
            {"h": 4, "dir": 1, "speed": 20, "ok": True, "why": None,
             "split": {"members": {
                 "y": {"ok": False, "why": "below noise"},
                 "y1": {"ok": True, "why": None}}}},
        ]
        self.assertEqual(models.failed_from_report(split, [4], "y"),
                         {(4, 1): [30.0, 40.0]})
        self.assertEqual(models.failed_from_report(split, [4], "y1"),
                         {(4, 1): [30.0]})

    def test_h4_ramps_below_lowest_speed_on_custom_wave(self):
        # measured down to the lowest planned speed: a custom MSLUT's H4
        # ramps toward zero (half the value at half the speed), the stock
        # wave holds, H1/H2/H8 are unchanged
        pts = [(20, c(.004, 2.0)), (40, c(.012, 2.6))]
        plan = [20, 40]
        t = models.table_model(pts, plan, 40, 4, (1, 2))
        self.assertEqual(t[0], (10.0, 0.002, 2.0))
        self.assertEqual(t[1], (20, 0.004, 2.0))
        t = models.table_model(pts, plan, 40, 4, (1, 2, 4))
        self.assertEqual(t[0], (20, 0.004, 2.0))
        for h in (1, 2, 8):
            t = models.table_model(pts, plan, 40, h, (1, 2))
            self.assertEqual(t[0][0], 20)
        # rejected lower speeds keep the zero ramp at the highest of them
        t = models.table_model(pts, [10, 20, 40], 40, 4, (1, 2))
        self.assertEqual(t[0], (10, 0.0, 2.0))
        self.assertEqual(t[1][0], 20)
        # a full table keeps its taper point instead
        many = [(20 + 10 * i, c(.004, 2.0))
                for i in range(models.NSPD - 1)]
        t = models.table_model(many, [v for v, _ in many], 400, 4, (1, 2))
        self.assertEqual(len(t), models.NSPD)
        self.assertEqual(t[0][0], 20)
        self.assertEqual(t[-1][1], 0.0)

    def test_unwrap(self):
        t = models.table_model([(20, c(.01, 3.0)), (40, c(.01, -3.0))],
                               [20, 40], 40)
        self.assertAlmostEqual(t[1][2], -3.0 + 2 * cmath.pi, places=3)

    def test_empty(self):
        self.assertEqual(models.table_model([], [20, 40], 40), [])


class StaticModel(unittest.TestCase):
    def test_weighted_mean(self):
        pts = [(20, c(.010, .5), 1.0), (40, c(.012, .5), 3.0)]
        m, used, dropped = models.static_value(pts)
        self.assertAlmostEqual(abs(m), .0115, places=6)
        self.assertEqual(models.point_weight(2 + 0j, 0.5), 16.0)
        self.assertEqual(dropped, [])

    def test_outlier_removed(self):
        pts = [(v, c(.010, .5), 2.0) for v in (20, 40, 80, 140)]
        pts.append((200, c(.010, .5 + cmath.pi), 2.0))   # opposite phase
        m, used, dropped = models.static_value(pts)
        self.assertEqual(dropped, [200])
        self.assertAlmostEqual(abs(m), .010, places=6)

    def test_build_mixed(self):
        meas = {(1, 1): [(v, c(.01, .5), 1.0) for v in (20, 40, 80)],
                (4, 1): [(v, c(.002, v / 100.0), 1.0) for v in (20, 40)],
                (2, 0): [(40, c(.01, .1), 1.0)]}     # one point -> table
        t, notes = models.build("static", meas, [20, 40, 80], 80)
        self.assertEqual([p[0] for p in t[(1, 1)]], [20, 80])
        self.assertEqual(t[(1, 1)][0][1:], t[(1, 1)][1][1:])
        self.assertTrue(notes[(1, 1)].startswith("static"))
        self.assertGreater(len(t[(4, 1)]), 1)
        self.assertTrue(notes[(2, 0)].startswith("table"))
        # accepted only up to 40 of 80: constant, then taper
        t3, _ = models.build("static", {(1, 0): [(v, c(.01, .5), 1.0)
                                                 for v in (20, 40)]},
                             [20, 40, 80], 80)
        self.assertEqual([p[0] for p in t3[(1, 0)]], [20, 40, 46.0])
        self.assertEqual(t3[(1, 0)][-1][1], 0.0)
        t2, _ = models.build("table", meas, [20, 40, 80], 80)
        self.assertGreater(len(t2[(1, 1)]), 1)

    def test_unknown_model(self):
        with self.assertRaises(ValueError):
            models.build("spline", {}, [], 0)


class FromReport(unittest.TestCase):
    def test_points(self):
        rep = [{"h": 1, "dir": 1, "speed": 20, "ok": True, "c": [.01, 0],
                "d": [3, 4], "G": [3, 4], "noise": 1.0},
               {"h": 1, "dir": -1, "speed": 20, "ok": False, "c": [0, 0],
                "d": [3, 4], "noise": 1.0},
               {"h": 2, "dir": -1, "speed": 40, "ok": True, "c": [0, .01],
                "d": [1, 0], "noise": 0.0}]
        p = models.points_from_report(rep, [1, 2])
        self.assertEqual(p[(1, 1)], [(20.0, .01 + 0j, 25.0)])
        self.assertEqual(p[(2, 0)], [(40.0, .01j, 1.0)])
        self.assertNotIn((1, 0), p)



class IntervalChecks(unittest.TestCase):
    @staticmethod
    def rows(phases, mags=None, h=1, d=1, G=2e4, disp=1.0, noise=10.0):
        import cmath
        mags = mags or [0.01] * len(phases)
        return [{"speed": v, "dir": d, "h": h, "ok": True,
                 "c": [cmath.rect(m, p).real, cmath.rect(m, p).imag],
                 "G": [G, 0.0], "noise": noise, "disp_um": disp}
                for v, p, m in zip((20, 30, 40, 52, 64, 80), phases, mags)]

    def test_smooth_motor_quiet(self):
        # phase slowly linear in speed (a delay): nothing to flag
        chk = models.interval_checks(self.rows([0.0, 0.1, 0.2, 0.3, 0.4,
                                                0.5]), 0.8)
        self.assertEqual(chk["intervals"], [])
        self.assertIsNone(models.interval_note("x", chk))

    def test_phase_step_flagged(self):
        # Phoenix Y pair: H1 turns ~96 deg between 64 and 80 mm/s
        import math
        chk = models.interval_checks(self.rows(
            [0.0, 0.05, 0.1, 0.15, 0.2, 0.2 + math.radians(96)]), 0.8)
        iv = chk["intervals"]
        self.assertEqual([(x["from"], x["to"], x["kind"]) for x in iv],
                         [(64, 80, "step")])
        note = models.interval_note("stepper y0", chk)
        self.assertIn("64-80 mm/s", note)
        self.assertIn("add 72 to SPEEDS=", note)

    def test_small_stake_or_noise_ignored(self):
        import math
        ph = [0.0, 0.0, 0.0, 0.0, 0.0, math.radians(100)]
        self.assertEqual(models.interval_checks(
            self.rows(ph, disp=0.05), 0.8)["intervals"], [])
        # change within the noise: |dc| / (noise / |G|) < 3
        self.assertEqual(models.interval_checks(
            self.rows(ph, G=10.0, noise=10.0), 0.8)["intervals"], [])

    @staticmethod
    def issue39(disp=8.67, G=2e5, h=2):
        # issue #39 (HevORT, 0.9 deg motors, period 0.4 mm), X H2 +: at
        # 50 mm/s, a frame resonance, 0.0253 rad at -164 deg for 8.67 um;
        # at 60 mm/s 0.0137 rad at +155 deg for 0.41 um
        import cmath
        import math
        return [{"speed": v, "dir": 1, "h": h, "ok": True,
                 "c": [cmath.rect(m, math.radians(p)).real,
                       cmath.rect(m, math.radians(p)).imag],
                 "G": [G, 0.0], "noise": 10.0, "disp_um": u}
                for v, m, p, u in ((50.0, 0.0253, -164.0, disp),
                                   (60.0, 0.0137, 155.0, 0.41))]

    def test_small_turn_with_much_at_stake(self):
        # 41 deg and x1.85: below STEP_DEG / STEP_RATIO of H2, and the
        # verification at 54 mm/s went 1.38 -> 3.54 um.  The interpolated
        # value half way is expected to be 3 um off
        import cmath
        rows = self.issue39()
        ca, cb = (complex(*x["c"]) for x in rows)
        dphi, ratio, kind = models.interval_kind(2, ca, cb)
        self.assertLess(dphi, models.STEP_DEG[2])
        self.assertLess(ratio, models.STEP_RATIO[2])
        self.assertIsNone(kind)
        err = models.interval_err_um(ca, cb, 8.67, 0.41)
        self.assertAlmostEqual(err, abs(cb - ca) / 2 * 8.67 / 0.0253)
        self.assertAlmostEqual(err, 2.99, places=2)
        self.assertEqual(models.interval_kind(2, ca, cb, err)[2], "step")
        self.assertEqual(models.STEP_ERR_UM, 2.0)
        # exactly at the threshold is not above it
        self.assertIsNone(models.interval_kind(2, ca, cb, 2.0)[2])
        # a turn over 120 deg stays "ambiguous" whatever the error
        self.assertEqual(models.interval_kind(
            2, ca, ca * cmath.rect(1.0, 2.5), 5.0)[2], "ambiguous")
        chk = models.interval_checks(rows, 0.4)
        (x,) = chk["intervals"]
        self.assertEqual((x["h"], x["dir"], x["from"], x["to"], x["kind"]),
                         (2, 1, 50.0, 60.0, "step"))
        self.assertEqual((x["dphi_deg"], x["ratio"], x["stake_um"]),
                         (41.0, 1.85, 8.67))
        self.assertAlmostEqual(x["err_um"], 2.99, places=2)
        note = models.interval_note("stepper_x", chk)
        self.assertIn("50-60 mm/s (H2+: 41 deg, x1.9)", note)
        self.assertIn("largest at stake 8.67 um", note)
        self.assertTrue(note.endswith("add 55 to SPEEDS="))
        self.assertEqual(models.interval_mids(chk), [55.0])
        # any harmonic: H3 has no turn / ratio threshold of its own
        self.assertEqual([x["kind"] for x in models.interval_checks(
            self.issue39(h=3), 0.4)["intervals"]], ["step"])

    def test_same_turn_with_less_at_stake_is_quiet(self):
        # the same two corrections with 5 um at the resonance: 1.7 um
        chk = models.interval_checks(self.issue39(disp=5.0), 0.4)
        self.assertEqual(chk["intervals"], [])
        # and the guards stand: a change within the points' noise
        # (|dc| / (noise / |G|) < 3) is not flagged however much is at
        # stake, nor an interval with less than STAKE_UM
        self.assertEqual(models.interval_checks(
            self.issue39(disp=50.0, G=1e3), 0.4)["intervals"], [])
        rows = self.issue39(disp=0.19)
        rows[1]["disp_um"] = 0.1
        rows[1]["c"] = [x * 1e-3 for x in rows[1]["c"]]
        self.assertGreater(models.interval_err_um(
            complex(*rows[0]["c"]), complex(*rows[1]["c"]), 0.19, 0.1),
            models.STEP_ERR_UM)
        self.assertEqual(models.interval_checks(rows, 0.4)["intervals"], [])

    def test_step_flags_carry_the_error(self):
        import math
        chk = models.interval_checks(self.rows(
            [0.0, 0.05, 0.1, 0.15, 0.2, 0.2 + math.radians(96)]), 0.8)
        # 96 deg at 0.01 rad, 1 um: |dc| / 2 * 100 um/rad
        self.assertAlmostEqual(chk["intervals"][0]["err_um"],
                               math.sin(math.radians(48)), places=3)

    def test_ambiguous_and_dip(self):
        import math
        rows = self.rows([0.0, 0.0, 0.0, 0.0, 0.0, math.radians(150)], h=8)
        rows[2]["G"] = [2e3, 0.0]        # probe response dip at 40 mm/s
        chk = models.interval_checks(rows, 0.8)
        self.assertEqual(chk["intervals"][0]["kind"], "ambiguous")
        self.assertEqual([(x["speed"], x["hz"]) for x in chk["dips"]],
                         [(40, 400.0)])


if __name__ == "__main__":
    unittest.main()
