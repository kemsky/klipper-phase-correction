# Phase correction calibration (runs inside klippy)
#
# Calibration = influence-coefficient identification per motor / speed /
# direction (all harmonics at once), like rotor balancing:
#   run 0: correction b (base, 0 at first)          -> a0
#   run k: probe b + p_k, p_k = m*exp(+-j*2pi*k/3)  -> a_k
#   least squares  a = d_b + G*p                    -> c1 = b - d_b/G
#   run r1 at c1; while the residual still matters: c_k+1 = c_k - r_k/G,
#   measured, kept only if the point as a whole measured better (at most
#   REFINE_MAX steps).  Every correction a point keeps was measured; the
#   model (models.py) then builds the tables from the points.
# Neighbouring harmonics use opposite probe sequences (with 1,2,4,8: H1+H4
# one way, H2+H8 the other), so a linear cross-coupling between neighbours
# averages out of the fit.  A rejected point is measured once more with the
# accepted harmonics of that point held at their corrections and only the
# rejected ones probed, which linearises a point dominated by one large
# harmonic.
# Each run is a constant-speed cruise of ONE motor (the toolhead moves along
# that motor's direction; the other motors stand still), recorded with the
# accelerometer; the response is a lock-in at h * electrical frequency.
# The + and - points of a speed are measured in turn (ping-pong): each
# stroke starts where the previous one ended, no travel back in between.
# Every configured motor is measured on its own (one motor per axis, as
# on the K1 series).
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import math
import time

import numpy as np

from . import metrics
from . import models
from .driver import has_field
from .measure import (
    FIT_RMS_MAX,
    SNR_PROBE,
    Runner,
    coolstep_possible,
    displacement_um,
    fit_line,
    parse_speeds)
from .speeds import CAL_FE, CAL_SEC_PER_SPEED, MAX_SPEEDS

PROBE_MAG = 0.010      # rad probe amplitude
SNR_DIST = 3.0
CAP = models.CAP       # rad per harmonic, others models.CAP_OTHER (.02)
RETRY_WHY = ("inconsistent probes", "no improvement", "little improvement")
# An accepted point whose measured residual stays above both of these is
# not kept ("little improvement"): the table interpolates there from its
# neighbours instead.  Seen at a frame resonance, where the point's
# uncorrected displacement is several times its neighbours' and the probes
# fit a correction the motor does not have.  pc-report PC-HH7Z-X5U4
# (TinyT 185, H2 resonance near 30 mm/s): X 31 mm/s+ kept 12.35 -> 9.37 um
# (0.040 rad at -2 deg, neighbours 0.027-0.030 at +17..22 deg) and the
# verification at 33 mm/s left 2.10 of 7.86 um, Y 31 mm/s failed in the same
# run and verified 9.12 -> 0.14 um; the next calibration the other way
# round (Y 29 mm/s+ kept 13.88 -> 9.89 um, Y 30.4 mm/s verified 12.00 ->
# 5.06; X interpolated, 12.91 -> 0.60).  In 28 other calibrations no
# accepted point is above both (the largest residual is 2.0 um).
POOR_FRAC = 0.5        # share of the uncorrected displacement
# failed after the corrected run was measured (check_refine)
MEASURED_WHY = ("no improvement", "little improvement")
POOR_MIN_UM = 3.0      # um
RETRY_MIN_UM = 0.5     # re-measure a rejected point once if it matters
# a refine step runs while the residual is above both thresholds; they are
# low because the mid speeds otherwise stop at c1, 2-4x above what a refine
# reaches (measured on the test printer); a step costs one run
REFINE_MIN_UM = 0.05   # um residual displacement
REFINE_MIN_FRAC = 0.03  # share of the uncorrected displacement d
REFINE_MAX = 3         # refine steps at most (each measured, kept if better)
WEAK_HARMONICS = (1,)
WEAK_PROBE_MAG = 0.025
WEAK_CRUISE_S = 3.0


def probe_sign(harmonics, h):
    """+1 / -1 probe rotation, alternating over the sorted harmonics."""
    return 1 if sorted(harmonics).index(h) % 2 == 0 else -1


def fmt(speeds):
    return ",".join("%g" % v for v in speeds)


def high_plan_note(m, speeds, current=None):
    """Warning text when a calibration plan starts above the speeds a
    table may be held down from (models.hold_max): it replaces the motor's
    whole profile and leaves the slow speeds uncorrected.  current: the
    motor's tables now ({d: {h: [...]}}), to say what is replaced."""
    vh = models.hold_max(m.period)
    if not speeds or vh is None or min(speeds) <= vh + 1e-6:
        return None
    lo = min(speeds)
    knots = sorted(p[0] for t in (current or {}).values()
                   for pts in t.values() for p in pts or () if p[1] > 0)
    old = knots and knots[0] < lo - 1e-6
    return ("%s: the speeds start at %g mm/s. A calibration replaces the "
            "motor's whole profile%s, and below about %.0f mm/s nothing is "
            "measured, so the correction is off there. Calibrate slow and "
            "fast speeds in one run (PHASE_CORRECTION_RESTORE brings the "
            "previous profile back)." % (
                m.label, lo, " (now it reaches down to %g mm/s)" % knots[0]
                if old else "", lo / models.TAPER))


class Calibration(Runner):
    # the tables and the correction state before the run, until the result
    # is final (measure_motors .. finish): rollback() puts them back, once
    saved = flags = None
    rolled = False

    def __init__(self, pc, gcmd):
        Runner.__init__(self, pc, gcmd)
        # table=True: the speeds become table points (0.01 mm/s)
        self.given_speeds = parse_speeds(gcmd, "SPEEDS",
                                         self.cfg["speeds"], table=True)
        hs = gcmd.get("HARMONICS", None)
        try:
            self.hs = sorted(set(int(x) for x in hs.split(",")
                                 if x.strip())) if hs else list(pc.harmonics)
        except ValueError:
            raise gcmd.error("HARMONICS: comma separated integers")
        if not self.hs or any(h not in pc.harmonics for h in self.hs):
            raise gcmd.error("HARMONICS must be a subset of %s"
                             % pc.harmonics)
        # GAPS=1 (default): where the interval check flags the main pass
        # ("the correction changes fast between 75-90 mm/s ... add 83 to
        # SPEEDS="), the suggested speeds are measured right away - one
        # round, at most models.GAP_MAX per motor.
        self.gaps = bool(gcmd.get_int("GAPS", 1, minval=0, maxval=1))
        self.gap_points = {}
        self.model = gcmd.get("MODEL", self.cfg.get("model", "table")).lower()
        if self.model not in models.MODELS:
            raise gcmd.error("MODEL must be one of %s"
                             % ", ".join(models.MODELS))

    def nothing_at(self, m, v):
        """None of the motor's harmonics of this run can be measured at
        this speed (all above the accelerometer's band): strokes there
        would give no row."""
        return not any(m.measurable(h, v) for h in self.hs)

    def measurable_plans(self, plans):
        """Checks the plans {leader: [(speed, delta)]} for speeds where
        a motor has nothing to measure: a motor with no other speed is
        refused, before anything moves; else the console says which ones
        get no strokes.  The plans stay as they are: a speed without
        strokes is still a plan speed for the tables (they taper to zero
        towards a speed without an accepted point, and vtop is the
        plan's), exactly as when its strokes ran and gave no row."""
        for n, plan in plans.items():
            m = self.motors[n]
            skip = [v for v, _ in plan if self.nothing_at(m, v)]
            hs = ", ".join("H%d" % h for h in self.hs)
            if skip and len(skip) == len(plan):
                raise self.gcmd.error(
                    "%s: nothing to measure - at %s mm/s %s %s above what "
                    "the accelerometer measures. Nothing was moved; give "
                    "lower speeds (SPEEDS=) or leave the motor out "
                    "(STEPPER=)" % (
                        m.label, fmt(skip) or "these speeds", hs,
                        "is" if len(self.hs) == 1 else "are"))
            if skip:
                self.info("%s: no strokes at %s mm/s - %s %s above what "
                          "the accelerometer measures there" % (
                              m.label, fmt(skip), hs,
                              "is" if len(self.hs) == 1 else "are"))
        return plans

    def set_group(self, m, cs):
        """The constant correction cs on the motor."""
        self.pc.store.set_constant(m.name, cs)

    def run_at(self, m, v, sgn, delta, cs, active, kind=None):
        """One cruise with the correction cs applied; lock-in of active.
        kind: probe / check / refine (run log)."""
        self.pc.idle()
        self.set_group(m, cs)
        cap = self.cruise(m, v, sgn, delta, tag={"cs": {
            str(h): [c.real, c.imag] for h, c in cs.items()}})
        # the probes without any correction also feed the axes check
        bare = not any(abs(c) > 0 for c in cs.values())
        z, nz, idx = self.lockin(m, cap, v, active, axes=bare)
        self.log_run(m, v, sgn, cap, idx, {m.name: cs}, nz, kind)
        return z, nz

    def point(self, m, v, sgn, delta, base=None, d0=None, targets=None):
        """Identify harmonics at one speed/direction (runs one after the
        other; calibrate_motor() measures + and - in turn)."""
        gen = self.point_steps(m, v, sgn, delta, base, d0, targets)
        res = self.drive(m, v, delta, {sgn: gen})[sgn]
        self.pc.idle()
        self.set_group(m, {})
        return res

    def drive(self, m, v, delta, gens):
        """Run the measurement generators {sgn: gen} (point_steps /
        point_retry), alternating the directions while both still want
        runs, so every stroke starts where the previous one ended.
        -> {sgn: result}"""
        want, out = {}, {}

        def step(sgn, value):
            try:
                want[sgn] = gens[sgn].send(value)
            except StopIteration as e:
                out[sgn] = e.value
                want.pop(sgn, None)
        for sgn in sorted(gens, reverse=True):
            step(sgn, None)
        while want:
            for sgn in sorted(want, reverse=True):
                cs, active, kind, *length = want[sgn]
                step(sgn, self.run_at(m, v, sgn, length[0] if length
                                      else delta, cs, active, kind))
        return out

    def point_steps(self, m, v, sgn, delta, base=None, d0=None,
                    targets=None, probe=PROBE_MAG, length=None):
        """Identify harmonics at one speed/direction - a generator: yields
        (corrections, harmonics, kind[, stroke length]) for every run it
        wants, receives (lock-in, noise), returns the result per harmonic.
        probe: probe amplitude (rad); length: stroke length of every run
        (default: the speed's).
        base: corrections {h: complex} held during the runs; harmonics in
        targets (default: all measurable) are probed around their base value
        (0 if none), all others stay at their base value.  d0: uncorrected
        response from an earlier attempt, reported as "before" and used for
        the gates (the baseline of this call already has other harmonics
        corrected)."""
        base = dict(base or {})
        hs = self.hs
        active = [h for h in hs if m.measurable(h, v)]
        fit = [h for h in active if targets is None or h in targets]
        held = {h: base[h] for h in active if h not in fit and h in base}
        run = (length,) if length else ()
        probes = {h: [0j] + [probe * np.exp(
            probe_sign(hs, h) * 2j * math.pi * k / 3) for k in range(3)]
            for h in fit}
        zs = {h: [] for h in fit}
        noise = []
        for k in range(4):
            cs = dict(held)
            cs.update({h: base.get(h, 0j) + probes[h][k] for h in fit})
            z, nz = yield (cs, fit, "probe") + run
            noise.append(nz)
            for h in fit:
                zs[h].append(z[h])
        nz = float(np.median(noise))
        def axes(z):
            return z
        res, c1 = {}, dict(held)
        for h in fit:
            db, G, rr = fit_line(probes[h], zs[h])
            b = base.get(h, 0j)
            d = d0[h] if (d0 and h in d0) else db
            c = b - db / G if abs(G) > 0 else 0j
            why = None
            if abs(G) * probe <= SNR_PROBE * nz:
                why = "weak probe response"
            elif abs(d) <= SNR_DIST * nz:
                why = "below noise"
            elif rr > FIT_RMS_MAX * abs(G) * probe:
                why = "inconsistent probes"
            elif abs(c) > CAP.get(h, .02):
                why = "correction too large"
            res[h] = {"d": d, "G": G, "fit_rms": rr, "noise": nz, "c": c,
                      "ok": why is None, "why": why, "refined": False,
                      "base": b}
            c1[h] = c if why is None else 0j
        return (yield from self.check_refine(m, v, fit, res, c1, axes,
                                             length))

    def check_refine(self, m, v, fit, res, c1, axes, length=None):
        """Measure the fitted corrections c1, refine them, judge them
        against the uncorrected displacement; a generator like
        point_steps().  -> res"""
        # r1: measure the fitted correction
        run = (length,) if length else ()
        z1 = axes((yield (c1, fit, "check") + run)[0])

        def rss(z):
            return sum(displacement_um(z[h], h, v, m.period) ** 2
                       for h in fit if res[h]["ok"])
        # refine: c_k+1 = c_k - r_k/G while a residual still matters; each
        # step is measured and kept only if the point as a whole measured
        # better, so the stored combination is always one that was measured
        # (points near a frame resonance need more than one step)
        best_c, best_z = c1, z1
        for _ in range(REFINE_MAX):
            nxt, refine = dict(best_c), []
            for h in fit:
                r = res[h]
                if not r["ok"]:
                    continue
                lim = max(REFINE_MIN_UM, REFINE_MIN_FRAC * displacement_um(
                    r["d"], h, v, m.period))
                if displacement_um(best_z[h], h, v, m.period) > lim:
                    cand = best_c[h] - best_z[h] / r["G"]
                    if abs(cand) <= CAP.get(h, .02):
                        nxt[h] = cand
                        refine.append(h)
            if not refine:
                break
            z = axes((yield (nxt, fit, "refine") + run)[0])
            if rss(z) >= rss(best_z):
                break
            best_c, best_z = nxt, z
        for h in fit:
            res[h]["resid"] = best_z[h]
            if res[h]["ok"] and best_c[h] != c1[h]:
                res[h].update(c=best_c[h], refined=True)
        for h in fit:
            r = res[h]
            if r["ok"] and abs(r["resid"]) >= abs(r["d"]):
                # the measured result with the correction is not better
                # than no correction: do not keep this point
                r["ok"], r["why"] = False, "no improvement"
            elif r["ok"] and displacement_um(r["resid"], h, v, m.period) > max(
                    POOR_MIN_UM,
                    POOR_FRAC * displacement_um(r["d"], h, v, m.period)):
                r["ok"], r["why"] = False, "little improvement"
        return res

    def plan_speeds(self, n, plans):
        """The speeds a motor's tables are built from (report "speeds"):
        this run's plan, plus the gap points measured on top."""
        return sorted([v for v, _ in plans[n]]
                      + self.gap_points.get(n, []))

    def gap_plan(self, m, plan, report):
        """GAPS=1: [(speed, delta)] to measure on top of the plan - the
        speeds the interval check suggests for the points so far, as far
        as they fit under MAX_SPEEDS and the speed / travel limits."""
        if not self.gaps:
            return []
        rows, speeds = report, [v for v, _ in plan]
        deltas = {}

        def fits(v):
            # a speed where nothing can be measured still takes its place
            # (and is a speed of the plan the tables are built from); it
            # only gets no strokes (calibrate_motor)
            deltas[v], why = self.plan(m, v)
            if deltas[v] is None:
                self.info("%s: %g mm/s (between calibration speeds) not "
                          "measured - %s" % (m.name, v, why))
            return deltas[v] is not None
        # a speed that cannot be measured takes no place: the next
        # suggestion is tried (the caps count what is measured)
        try:
            checks = models.interval_checks(rows, m.period)
            out = [(v, deltas[v]) for v in models.gap_speeds(
                checks, speeds, MAX_SPEEDS - len(speeds), fits=fits)]
        except (ArithmeticError, ValueError, TypeError, KeyError) as e:
            # the strokes are done: no gap points rather than an internal
            # error (Klipper shuts down on one)
            self.info("%s: no gap points (the interval check failed: %s)"
                      % (m.label, type(e).__name__))
            return []
        if out:
            self.info("%s: the correction changes fast between calibration "
                      "speeds (%s): measuring %s mm/s as well, about %.0f s "
                      "(GAPS=0 switches this off)" % (
                          m.label, ", ".join(
                              "%g-%g mm/s" % (x["from"], x["to"])
                              for x in sorted(
                                  checks["intervals"],
                                  key=lambda x: -x["stake_um"])[:3]),
                          fmt(v for v, _ in out),
                          len(out) * CAL_SEC_PER_SPEED))
        return out

    def point_retry(self, m, v, sgn, delta):
        """point_steps() plus one more measurement of rejected harmonics
        that matter, around the corrected state of the ones that passed (a
        large harmonic corrected first makes the others behave more
        linearly).  A generator like point_steps()."""
        res = yield from self.point_steps(m, v, sgn, delta)
        res = yield from self.weak_retry(m, v, sgn, res)
        # a failure of weak_retry's long probe is not retried on the short
        # stroke: it would be judged against the long stroke's baseline
        retry = [h for h, r in res.items()
                 if not r["ok"] and r["why"] in RETRY_WHY
                 and r.get("weak_retry") != "failed"
                 and displacement_um(r["d"], h, v, m.period) >= RETRY_MIN_UM]
        if not retry:
            return res
        base = {h: r["c"] for h, r in res.items() if r["ok"]}
        self.info("%s %.0f mm/s %s: re-measuring %s%s" % (
            m.name, v, "+" if sgn > 0 else "-",
            ", ".join("H%d" % h for h in retry),
            " around %s" % ", ".join("H%d" % h for h in sorted(base))
            if base else ""))
        res2 = yield from self.point_steps(
            m, v, sgn, delta, base=base,
            d0={h: r["d"] for h, r in res.items()}, targets=retry)
        for h in retry:
            r2 = res2.get(h)
            if r2 is not None and r2["ok"]:
                r2["retried"] = True
                res[h] = r2
            else:
                res[h]["why"] += " twice"
        return res

    def weak_retry(self, m, v, sgn, res):
        """Harmonics of WEAK_HARMONICS skipped as "weak probe response"
        whose displacement matters:
        probed once more with WEAK_PROBE_MAG on a WEAK_CRUISE_S cruise,
        around the corrections that passed.  A generator like
        point_steps().  -> res"""
        weak = [h for h, r in res.items()
                if h in WEAK_HARMONICS and not r["ok"]
                and (r["why"] or "").startswith("weak probe response")
                and displacement_um(r["d"], h, v, m.period) >= RETRY_MIN_UM]
        if not weak:
            return res
        length, _ = self.plan(m, v, cruise_s=WEAK_CRUISE_S)
        base = {h: r["c"] for h, r in res.items() if r["ok"]}
        self.info("%s %.0f mm/s %s: %s weak, re-measuring with a %.0f mrad "
                  "probe on a longer cruise" % (
                      m.name, v, "+" if sgn > 0 else "-",
                      ", ".join("H%d" % h for h in weak), WEAK_PROBE_MAG * 1e3))
        # no d0: the long cruise measures the baseline better than the
        # first run did (the corrected harmonics barely change H1)
        res2 = yield from self.point_steps(
            m, v, sgn, None, base=base, targets=weak, probe=WEAK_PROBE_MAG,
            length=length)
        for h in weak:
            r2 = res2.get(h)
            if r2 is not None and r2["ok"]:
                r2["weak_retry"] = True
                res[h] = r2
            elif r2 is not None and str(r2["why"]).startswith(MEASURED_WHY):
                # the long probe fitted a correction and its measured result
                # failed: a failed correction, not a weak signal (the table
                # ramps in from zero there instead of holding across it)
                r2["weak_retry"] = "failed"
                res[h] = r2
            else:
                res[h]["weak_retry"] = "failed"
        return res

    def calibrate_motor(self, m, plan):
        self.pc.idle()
        self.pc.store.clear(m.name)
        hs = self.hs
        measured = {(h, d): [] for h in hs for d in (0, 1)}
        report = []
        count = [0, 2 * len(plan)]      # strokes done, in all
        shown = [p[0] for p in plan]    # the plan, for the progress

        def speed(v, delta, gap=False):
            if self.nothing_at(m, v):
                # nothing to lock in on: no strokes (the speed stays in
                # the plan the tables are built from)
                count[0] += 2
                self.p_done = getattr(self, "p_done", 0) + 2
                return
            self.progress(m.name, v, 1, speeds=list(shown))
            both = self.drive(m, v, delta, {
                sgn: self.point_retry(m, v, sgn, delta) for sgn in (1, -1)})
            self.pc.idle()
            self.set_group(m, {})
            for sgn in (1, -1):
                res = both[sgn]
                count[0] += 1
                d = 1 if sgn > 0 else 0
                parts = []
                live = {}
                for h in hs:
                    r = res.get(h)
                    if r is None:
                        continue
                    before = displacement_um(r["d"], h, v, m.period)
                    after = displacement_um(r["resid"], h, v, m.period)
                    tag = ""
                    if r["ok"]:
                        tag = "".join(t for t, on in (
                            ("(retry)", r.get("retried")),
                            ("(long probe)", r.get("weak_retry") is True),
                            ("(ref)", r.get("refined"))) if on)
                    else:
                        tag = "(skip: %s)" % r["why"]
                    parts.append("H%d %.2f->%.2f%s" % (h, before, after, tag))
                    report.append({
                        "stepper": m.name, "speed": v, "dir": sgn, "h": h,
                        "d": [r["d"].real, r["d"].imag],
                        "G": [r["G"].real, r["G"].imag],
                        "c": [r["c"].real, r["c"].imag],
                        "base": [r["base"].real, r["base"].imag],
                        "resid": [r["resid"].real, r["resid"].imag],
                        "noise": r["noise"], "ok": r["ok"],
                        "why": r["why"], "fit_rms": r["fit_rms"],
                        "retried": bool(r.get("retried")),
                        "refined": bool(r.get("refined")),
                        "disp_um": before, "resid_um": after})
                    if "weak_retry" in r:
                        report[-1]["weak_retry"] = r["weak_retry"]
                    if gap:
                        report[-1]["gap"] = True
                    live[str(h)] = [round(before, 3), round(after, 3),
                                    bool(r["ok"])]
                    if r["ok"]:
                        weight = models.point_weight(r["G"], r["noise"])
                        measured[(h, d)].append((v, r["c"], weight))
                self.progress_step({"m": "cal", "s": m.name, "v": v,
                                    "d": sgn, "h": live})
                self.info("%s [%d/%d] %.0f mm/s %s: %s um" % (
                    m.name, count[0], count[1], v, "+" if sgn > 0 else "-",
                    ", ".join(parts)))

        for v, delta in plan:
            speed(v, delta)
        # one round only: the gap points are not checked for gaps again
        extra = self.gap_plan(m, plan, report)
        self.gap_points = dict(self.gap_points,
                               **{m.name: [v for v, _ in extra]})
        if extra:
            count[1] += 2 * len(extra)
            self.p_total = getattr(self, "p_total", 0) + 2 * len(extra)
            shown[:] = sorted(shown + [v for v, _ in extra])
            for v, delta in extra:
                speed(v, delta, True)
            plan = sorted(plan + extra)
        vtop = max(v for v, _ in plan)
        tables, notes = models.build(
            self.model, measured, [v for v, _ in plan], vtop,
            models.low_hold(self.pc.steppers[m.name].fingerprint()),
            models.failed_from_report(report, hs),
            models.hold_max(m.period))
        return tables, report, notes

    def run(self):
        self.check_ready()
        plans = self.prepare()
        results, kept = self.measure_motors(plans)
        self.finish(plans, results, kept)

    def prepare(self):
        """Checks, plan and announcement: {stepper: [(speed, delta)]}."""
        pc = self.pc
        part = [n for n in self.leaders if len(self.hs) < len(pc.harmonics)]
        if part:
            # motors that keep some of their harmonics' tables (HARMONICS=)
            pc.check_profile()
            bad = [n for n in part if n in pc.profile_problems]
            if bad:
                raise self.gcmd.error(
                    "%s: the saved calibration does not match the driver "
                    "setup; recalibrate all harmonics (omit HARMONICS=)"
                    % ", ".join(bad))
        plans = {n: self.speeds_for(self.motors[n], self.given_speeds, CAL_FE)
                 for n in self.leaders}
        plans = self.measurable_plans(plans)
        est = sum(len(p) * CAL_SEC_PER_SPEED for p in plans.values())
        self.info("phase correction calibration: %s, harmonics %s, model %s, "
                  "centre %.1f,%.1f Z%.1f, about %.0f min" % (
                      ", ".join("%s %s mm/s" % (
                          self.motors[n].label,
                          ",".join("%g" % v for v, _ in plans[n]))
                          for n in self.leaders), list(self.hs), self.model,
                      self.center[0], self.center[1], self.z, est / 60.0))
        for n in self.leaders:
            note = high_plan_note(
                self.motors[n], self.plan_speeds(n, plans),
                pc.store.copy(n) if pc.store.has(n) else None)
            if note:
                self.info("WARNING " + note)
        for n in self.names:
            tmc = pc.steppers[n].tmc
            semin = tmc.fields.get_field("semin") \
                if has_field(tmc, "semin") else 0
            # TMC2209/2226 in spreadCycle: CoolStep cannot act
            if semin and coolstep_possible(pc.steppers[n]):
                self.info("advice: CoolStep is on for %s (semin=%d): the "
                          "current, and with it the motor error, changes "
                          "with load. Recommended: remove driver_SEMIN, "
                          "then calibrate again." % (n, semin))
        return plans

    def check_abort(self):
        """A stop request or a Klipper shutdown ends the calibration
        through the error path (the previous tables come back)."""
        self.check_stop()
        if getattr(self.printer, "is_shutdown", lambda: False)():
            raise self.gcmd.error("Klipper shut down during the "
                                  "calibration - the previous calibration "
                                  "is kept")

    def measure_motors(self, plans):
        """Calibrate motor after motor; a motor's new tables replace its
        old ones as soon as it is done.  On an error, a stop or a shutdown
        every motor gets its previous tables back (rollback) - up to the
        end of the way back (end(): the last waits, on an IDEX the
        carriages), which can fail or take a stop as well.  The result is
        final only in finish(), after its last wait.
        -> ({stepper: results}, [steppers kept])"""
        pc = self.pc
        self.saved = pc.store.snapshot()
        self.flags = (pc.enabled, pc.forced)
        self.rolled = False
        self.refused = {}
        saved = self.saved
        results = {}
        self.progress_start("calibration",
                            sum(2 * len(p) for p in plans.values()))
        kept = []
        ok = False
        try:
            self.begin()
            for name in self.leaders:
                m = self.motors[name]
                # a stop in the previous motor's last point, e.g. a gap
                # point, ends the calibration before this motor moves
                self.check_abort()
                pc.idle()
                pc.calibrating = name
                tables, report, notes = self.calibrate_motor(m, plans[name])
                results[name] = {"tables": tables, "report": report,
                                 "notes": notes}
                pc.idle()
                pc.calibrating = None
                if self.nothing_usable(name, tables):
                    # nothing usable measured: keep the previous calibration
                    kept.append(name)
                    pc.store.restore({name: saved[name]})
                    continue
                try:
                    self.install(m, tables, saved)
                except Exception as e:
                    if not getattr(e, "table_limits", False):
                        raise
                    # outside the limits (e.g. speeds too close together):
                    # this motor keeps its old tables, the others and the
                    # report of this one are not lost with it
                    self.refused[name] = str(e)
                    kept.append(name)
                    pc.store.restore({name: saved[name]})
                    self.info(self._warn(
                        "%s: the new tables were refused (%s) - the previous "
                        "calibration is kept" % (m.label, e)))
            self.check_abort()      # a stop in the last point: keep the old
            ok = True
        finally:
            pc.calibrating = None
            if not ok:
                self.cleanup([self.rollback, self.end], False)
        # the way back belongs to the calibration: until it is done
        # without an error or a stop, the new tables are not final
        try:
            self.cleanup([pc.idle, self.end, pc.idle], True)
            self.check_abort()
        except Exception:
            self.rollback()
            raise
        return results, kept

    def rollback(self):
        """The tables and the correction state from before the run, once
        (from measure_motors' first move to finish()'s last wait every
        failure ends here).  Each step is attempted whatever the one
        before it did: a wait that fails (the reason for the rollback may
        be just that) must not leave the new tables in place."""
        if self.rolled or self.saved is None:
            return
        self.rolled = True
        pc = self.pc

        def restore():
            try:
                pc.store.restore(self.saved)
            except Exception:
                pc.fatal("could not restore the tables after the "
                         "calibration - restart Klipper")
                raise
            pc.enabled, pc.forced = self.flags
            pc.check_profile()
        self.cleanup([pc.idle, restore, pc.idle], False)

    def nothing_usable(self, name, tables):
        """Keep the previous calibration: no usable point."""
        return not any(tables.values())

    def publish(self, plans, results, kept, checks, ids):
        """Write the calibration report -> its path (or "NOT WRITTEN").
        It comes before the profile, which names it as the source of the
        tables.  When it cannot be written (disk full, a read-only results
        directory) a calibration keeps and saves its tables without a
        source, with a warning: the measurement is worth more than its
        report."""
        pc = self.pc
        before = self.saved or {}
        try:
            return self.write_json("calibration", {
                # all that were calibrated; per motor: its entry's
                "session": self.session, "harmonics": list(self.hs),
                "tables_id": ids,
                "runs": self.run_log,
                "model": self.model,
                "center": list(self.center), "accel": self.accel,
                "steppers": {n: self.stepper_report(
                    n, r, plans, n in kept, checks[n],
                    ((before.get(n) or (None, None))[1] or {}).get("source"))
                    for n, r in results.items()}})
        except self.printer.command_error as e:
            for n in results:
                if n in kept:
                    continue
                prov = pc.store.provenance.get(n)
                if prov:
                    pc.store.provenance[n] = dict(prov, source=None)
            # said by finish(), after the profile: whether they are
            # saved is known only then
            self.no_report = str(e)
            return "NOT WRITTEN (%s)" % e

    def stepper_report(self, n, r, plans, kept, checks, source_before):
        """One motor's entry of the report.  A motor that kept its
        previous calibration (no usable point): what was measured goes
        under "rejected_*", and "report" / "speeds" / "tables" stay
        empty."""
        pc, m = self.pc, self.motors[n]
        key = "%d-%s"
        tabs = {key % (h, "pos" if d else "neg"): t
                for (h, d), t in r["tables"].items()}
        notes = {key % (h, "pos" if d else "neg"): t
                 for (h, d), t in r["notes"].items()}
        st = {
            "members": [n],
            # the harmonics calibrated on this motor in this run
            "harmonics": self.hs,
            "speeds": self.plan_speeds(n, plans),
            "gap_points": self.gap_points.get(n, []),
            "kept": kept,
            "effective_source": source_before if kept else self.session,
            "period_mm": m.period,
            "accel_chip": m.chip_name,
            "accel": m.accel,
            "fingerprint": pc.steppers[n].fingerprint(),
            "report": r["report"], "tables": tabs, "notes": notes,
            "interval_checks": checks}
        if kept:
            for k in ("report", "speeds", "tables", "notes",
                      "interval_checks"):
                st["rejected_" + k] = st[k]
            st.update(report=[], speeds=[], tables={}, notes={},
                      interval_checks={"intervals": [], "dips": [],
                                       "suggested": []})
        return st

    def install(self, m, tables, saved):
        """The motor's new tables.  Harmonics that were not calibrated now
        (HARMONICS=) keep their tables."""
        pc, name = self.pc, m.name
        when = time.strftime("%Y-%m-%d %H:%M:%S")
        old = saved[name][0]
        new = {d: {h: (tables.get((h, d), []) if h in self.hs
                        else old[d][h]) for h in pc.harmonics}
               for d in (0, 1)}
        pc.store.replace(name, new, {
            "fingerprint": pc.steppers[name].fingerprint(),
            "calibrated": when, "model": self.model, "source": self.session})

    def finish(self, plans, results, kept):
        """Enable and save the profile, write the report, summarise.  The
        correction is switched on when new tables were accepted; when every
        motor kept its previous calibration it stays as it was (off after a
        DISABLE)."""
        pc = self.pc
        accepted = [n for n in results if n not in kept]
        # Everything up to the last wait can fail or take a stop: until
        # then the previous tables and flags come back (rollback).  After
        # it nothing yields any more: the report is written, then the
        # profile that names it.
        try:
            # where interpolation between the calibration speeds is a guess
            try:
                checks = {n: models.interval_checks(r["report"],
                                                    self.motors[n].period)
                          for n, r in results.items()}
                for n in checks:
                    # the speeds the note names; SPEEDS=suggested and the
                    # panel's button take them from here (one rule, on the
                    # host): no more than the table still has places for
                    plan = self.plan_speeds(n, plans)
                    checks[n]["suggested"] = sorted(models.interval_mids(
                        checks[n], models.GAP_MAX, plan)[
                            :max(0, MAX_SPEEDS - len(plan))])
            except (ArithmeticError, ValueError, TypeError, KeyError) as e:
                # a command error (the previous tables come back), never
                # an internal one
                raise self.gcmd.error(
                    "the interval check of the calibration failed (%s: %s)"
                    " - the previous calibration is kept" % (
                        type(e).__name__, e))
            # a motor that kept its previous calibration: this report is
            # not the source of any tables (no tables_id, "kept")
            ids = dict(pc.tables_ids())
            for n in kept:
                ids[n] = None
            pc.idle()
            pc.forced = False
            pc.check_profile()
            if accepted:
                pc.enabled = pc.store.has()
            pc.idle()
            self.check_abort()
            rep = self.publish(plans, results, kept, checks, ids)
        except Exception:
            self.rollback()
            raise
        self.rolled = True      # final: nothing to roll back any more
        saved, path = self.save_result()
        no_report = None
        if getattr(self, "no_report", None):
            no_report = self._warn(
                "WARNING calibration report NOT WRITTEN (%s). The new "
                "tables are in use%s, but there is no report of it (fix "
                "the results directory)" % (
                    self.no_report, " and saved in the profile" if saved
                    else "; the profile was not saved either (above)"))
        lines = ["phase correction calibration %s; profile %s, report %s"
                 % (("saved" if saved else "done") + (
                     ", correction enabled" if pc.enabled
                     else ", correction off"), path, rep)]
        for n, r in results.items():
            rows = r["report"]
            ok_pts = [x for x in rows if x["ok"]]
            label = self.motors[n].label
            if n in kept:
                why = "no usable point"
                if n in getattr(self, "refused", {}):
                    why = "new tables refused (%s)" % self.refused[n]
                lines.append("%s: %s - previous calibration kept" % (
                    label, why))
            elif ok_pts:
                k = metrics.calibration_summary(rows)
                lines.append("%s: %d/%d points corrected (%d refined)\n"
                             "  in-run estimate %+.0f%% (%g-%g mm/s, %.2f -> "
                             "%.2f um, skipped points unchanged), weakest "
                             "%g mm/s %+.0f%%" % (
                                 label, k["ok"], k["n"], k["refined"],
                                 100.0 * k["change"], k["lo"], k["hi"],
                                 k["off_um"], k["on_um"],
                                 k["worst"]["speed"],
                                 100.0 * k["worst"]["change"]))
            if self.gap_points.get(n):
                lines.append(
                    "%s: %s mm/s measured as well, between calibration "
                    "speeds where the correction changes fast" % (
                        label, fmt(self.gap_points[n])))
            note = models.interval_note(label, checks[n])
            if note:
                lines.append(self._warn(note))
            if self.model != "table":
                lines += ["  %s %s: %s" % (n, "H%d%s" % (
                    h, "+" if d else "-"), t)
                    for (h, d), t in sorted(r["notes"].items())
                    if t.startswith("static")]
        if pc.profile_problems:
            lines.append("correction stays off for %s (profile mismatch)"
                         % pc.problem_text())
        for note in (self.current_note(), self.mode_note(),
                     self.driver_note(),
                     self.axes_note()):
            if note:
                lines.append(note)
        if no_report:
            lines.append(no_report)
        lines.append("PHASE_CORRECTION_VERIFY measures the real effect "
                     "(on vs off).")
        self.info("\n".join(lines))
