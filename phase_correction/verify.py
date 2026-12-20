# Phase correction verification: randomised, interleaved runs of two or more
# "arms" (correction states), paired log ratios against the first arm with
# repeats as blocks.  Default arms: off, on.
#   off          correction disabled
#   on           the loaded tables
#   h1+h2        the loaded tables restricted to these harmonics (ablation)
#   zero         a negligible (1e-5 rad) correction: only the wrapper and its
#                finer step compression, no correction (compression check)
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import logging
import math
import random

import numpy as np

from . import profiles
from . import metrics
from .measure import (
    FMAX_FRACTION,
    Runner,
    SPEC_EDGES,
    displacement_um,
    parse_speeds)
from .speeds import VER_FE, VER_SEC_PER_RUN
from .linkguard import link_kind  # noqa: F401 (shared, tests)

HANN_ENBW = 1.5        # noise bandwidth of the Hann window in FFT bins
BAND_HZ = (20.0, 1400.0)   # "all vibration": accelerometer band
MAX_ARMS = 5
# SWEEP=1: every 2.5 Hz of electrical frequency from 20 to 150 Hz (16..120
# mm/s in 2 mm/s steps for a 0.8 mm period), one repeat: the residual
# between the calibration speeds
SWEEP_FE = (20.0, 150.0, 2.5)
SWEEP_MAX = 200           # speeds
SWEEP_TOP = 3             # largest residuals listed per motor
# a harmonic the correction makes worse: arm mean above WORSE_RATIO x the
# reference mean, by more than WORSE_MIN_UM and 2 standard errors
WORSE_RATIO = 1.3
WORSE_MIN_UM = 0.2
# a harmonic is readable where the reference arm is above NOISE_SNR x the
# lock-in noise between the harmonics (orders 1.5, 2.5, ...), as
# displacement at the harmonic's frequency
NOISE_SNR = 2.0
# a disturbed stroke (a bump, the frame swaying, a fan): one harmonic above
# DIST_FACTOR x the median of the other repeats of its speed, direction and
# arm (and x its noise, and by DIST_MIN_UM), every other harmonic within
# DIST_OTHERS x its median.  A motor whose error changed shows in every
# repeat, not in one.  Left out of the comparison (the other arms' strokes
# of that repeat, speed and direction too, so the pairs stay paired) unless
# more than DIST_MAX_SHARE of a speed's strokes are hit.
DIST_FACTOR = 4.0
DIST_OTHERS = 2.0
DIST_MIN_UM = 1.0
DIST_MIN_REPEATS = 4
DIST_MAX_SHARE = 1.0 / 3.0
# host->MCU link: what the correction adds is compared with what the link
# carries; a warning above LINK_WARN of it (Timer too close, issue #26)
LINK_WARN = 0.6
ZERO_MAG = 1e-5        # rad, "zero" arm: wrapper attached, no correction



def arm_name(text):
    """An ARMS entry, lower case."""
    return text.strip().lower()

class Verification(Runner):
    MIN_REPEATS = 2          # on/off pairs per point

    def __init__(self, pc, gcmd):
        Runner.__init__(self, pc, gcmd)
        self.sweep = self.parse_sweep(gcmd)
        self.given_speeds = None if self.sweep else parse_speeds(
            gcmd, "SPEEDS", self.cfg["verify_speeds"])
        self.repeats = gcmd.get_int("REPEATS", 1 if self.sweep else 3,
                                    minval=1 if self.sweep
                                    else self.MIN_REPEATS,
                                    maxval=10)
        self.arms = [arm_name(a) for a in
                     gcmd.get("ARMS", "off,on").split(",") if a.strip()]
        if len(self.arms) < 2 or len(set(self.arms)) != len(self.arms) \
                or len(self.arms) > MAX_ARMS:
            raise gcmd.error("ARMS: 2..%d distinct arms" % MAX_ARMS)

    @staticmethod
    def parse_sweep(gcmd):
        """SWEEP=1 (default range, per motor from its electrical period) or
        SWEEP=FROM:TO:STEP in motor mm/s.  -> None, ("fe", lo, hi, step)
        or ("mm", lo, hi, step)"""
        raw = gcmd.get("SWEEP", "0").strip()
        if raw in ("", "0"):
            return None
        if raw == "1":
            return ("fe",) + SWEEP_FE
        try:
            lo, hi, step = [float(x) for x in raw.split(":")]
        except ValueError:
            raise gcmd.error("SWEEP: 1 or FROM:TO:STEP in mm/s, e.g. "
                             "SWEEP=16:120:2")
        if not all(math.isfinite(x) for x in (lo, hi, step)) or \
                not (0 < lo < hi and step > 0) or \
                (hi - lo) / step + 1 > SWEEP_MAX:
            raise gcmd.error("SWEEP: FROM < TO, STEP > 0, at most %d "
                             "speeds" % SWEEP_MAX)
        return ("mm", lo, hi, step)

    def sweep_speeds(self, m):
        unit, lo, hi, step = self.sweep
        if unit == "fe":
            lo, hi, step = lo * m.period, hi * m.period, step * m.period
        n = int((hi - lo) / step + 1e-9) + 1
        return [round(lo + i * step, 2) for i in range(n)]

    def knots_of(self, name):
        """Calibration speeds of the measured motor's tables."""
        return table_knots(self.pc.store.tables[name])

    def arm_tables(self, arm, name):
        """Tables {d: {h: [...]}} of an arm for one stepper, None = off."""
        pc = self.pc
        if arm == "off":
            return None
        cur = pc.store.tables[name]
        if arm == "on":
            return {d: {h: list(cur[d][h]) for h in pc.harmonics}
                    for d in (0, 1)}
        if arm == "zero":
            return {d: {h: [(0.0, ZERO_MAG, 0.0)] for h in pc.harmonics}
                    for d in (0, 1)}
        if arm.startswith("h"):
            try:
                keep = set(int(x.lstrip("h")) for x in arm.split("+"))
            except ValueError:
                raise self.gcmd.error("ARMS: bad arm %r (e.g. h1+h2)" % arm)
            if not keep <= set(pc.harmonics):
                raise self.gcmd.error("ARMS %s: harmonics must be in %s"
                                      % (arm, pc.harmonics))
            t = {d: {h: (list(cur[d][h]) if h in keep else [])
                     for h in pc.harmonics} for d in (0, 1)}
            if not profiles.has_tables(t):
                raise self.gcmd.error("ARMS %s: %s has no table for these "
                                      "harmonics" % (arm, name))
            return t
        raise self.gcmd.error("ARMS: unknown arm %r (off, on, h1+h2, zero)"
                              " % arm)")

    @staticmethod
    def disp_spectrum(cap, idx):
        """Displacement amplitude spectrum [um] of the cruise part: a sine
        of peak amplitude X shows as a line of height X.  The lock-in's
        cruise samples may have gaps (speed ripple outside the tolerance);
        an FFT needs evenly spaced samples, so it takes the whole span from
        the first to the last of them."""
        a = cap.acc[idx[0]:idx[-1] + 1]
        a = a - a.mean()
        n = len(a)
        w = np.hanning(n)
        A = np.fft.rfft(a * w) / (np.sum(w) / 2)
        f = np.fft.rfftfreq(n, 1.0 / cap.fs)
        sel = (f >= SPEC_EDGES[0]) & (f <= cap.fs * FMAX_FRACTION)
        f = f[sel]
        return f, np.abs(A[sel]) / (2 * np.pi * f) ** 2 * 1000.0

    @staticmethod
    def band_disp_um(f, disp, lo=BAND_HZ[0], hi=BAND_HZ[1]):
        """RMS displacement in the band: line amplitudes -> power (/2),
        corrected for the window's noise bandwidth (a line spreads over
        HANN_ENBW bins of power)."""
        sel = (f >= lo) & (f <= hi)
        return float(np.sqrt(np.sum(disp[sel] ** 2) / 2 / HANN_ENBW))

    @staticmethod
    def binned(f, disp):
        """Mean square line amplitude per log bin (None: no FFT line)."""
        out = []
        for lo, hi in zip(SPEC_EDGES[:-1], SPEC_EDGES[1:]):
            sel = (f >= lo) & (f < hi)
            out.append(float(np.mean(disp[sel] ** 2)) if sel.any() else None)
        return out

    def set_arm(self, arm, arm_tabs):
        """Switch every verified stepper to an arm at a flushed standstill
        (the enable switch is global, so all of them follow the same arm)."""
        pc = self.pc
        if arm == "off":
            if pc.enabled:
                pc.set_enabled(False)
            return
        pc.idle()
        if not hasattr(self, "base_prov"):
            self.base_prov = {n: pc.store.provenance[n] for n in self.names}
        for n in self.names:
            prov = self.base_prov[n]
            pc.store.replace(n, arm_tabs[(arm, n)], prov)
        if not pc.enabled:
            pc.set_enabled(True)

    def compare(self, rows, name, speeds, metric, ref, arm):
        """Paired change of arm against ref per speed + overall."""
        allr, cells = [], []
        pairs = self.pairs(rows, name, metric, ref, arm)
        for v in speeds:
            # repeat = block: average the two directions' log ratios
            # within a repeat, t interval over repeats
            per_rep = {k: [math.log(y / x) for x, y in p]
                       for (k, sv), p in pairs.items() if sv == v}
            off_v = [x for (k, sv), p in pairs.items() if sv == v
                     for x, _ in p]
            on_v = [y for (k, sv), p in pairs.items() if sv == v
                    for _, y in p]
            lr = [float(np.mean(x)) for _, x in sorted(per_rep.items())]
            allr += lr
            cell = {"speed": v, "pairs": sum(len(x) for x in
                                             per_rep.values()),
                    "blocks": len(lr),
                    "off_um": float(np.mean(off_v)) if off_v else None,
                    "on_um": float(np.mean(on_v)) if on_v else None,
                    "change": None, "ci": [None, None]}
            cell["change"], cell["ci"] = metrics.log_ratio_ci(lr)
            cells.append(cell)
        # overall ("typical speed"): geometric mean over speeds and repeats
        # (equal weight per speed and repeat block)
        overall = math.exp(float(np.mean(allr))) - 1 if allr else None
        out = {"cells": cells, "overall": overall}
        # total (the headline): vibration averaged over log speed, per
        # repeat block, then mean + t interval of the log ratio; worst/best
        # speed for the range next to it
        s = metrics.summarize(cells)
        if s is not None:
            out["worst"], out["best"] = s["worst"], s["best"]
        out["total"] = self.total(rows, name, speeds, metric, ref, arm)
        return out

    @staticmethod
    def pairs(rows, name, metric, ref, arm):
        """{(rep, speed): [(ref value, arm value)]}: both arms measured in
        the same repeat, speed and direction, both positive - the pairs
        compare() and total() use."""
        val = {}
        for r in rows:
            if r["stepper"] == name and r["arm"] in (ref, arm):
                val[(r["rep"], r["speed"], r["dir"], r["arm"])] = r[metric]
        out = {}
        for (k, v, sgn, a), x in val.items():
            if a != ref:
                continue
            y = val.get((k, v, sgn, arm))
            if y is not None and x > 0 and y > 0:
                out.setdefault((k, v), []).append((x, y))
        return out

    @classmethod
    def total(cls, rows, name, speeds, metric, ref, arm):
        lr, offs, ons = [], [], []
        pairs = cls.pairs(rows, name, metric, ref, arm)
        for k in sorted({k for k, _ in pairs}):
            sp = [v for v in speeds if (k, v) in pairs]
            off = metrics.log_avg(sp, [float(np.mean(
                [x for x, _ in pairs[(k, v)]])) for v in sp])
            on = metrics.log_avg(sp, [float(np.mean(
                [y for _, y in pairs[(k, v)]])) for v in sp])
            if off and on and off > 0 and on > 0:
                lr.append(math.log(on / off))
                offs.append(off)
                ons.append(on)
        out = {"change": None, "ci": [None, None], "off_um": None,
               "on_um": None}
        if not lr:
            return out
        out["change"], out["ci"] = metrics.log_ratio_ci(lr)
        out.update(off_um=float(np.mean(offs)), on_um=float(np.mean(ons)))
        return out

    def link_kind(self, mcu):
        """(kind, KB/s the link carries) of an MCU from its config section
        and firmware constants: CAN (canbus_uuid), USB (serial over USB, or
        the USB-CAN bridge MCU itself), UART (baud / 10)."""
        # the same lookup as the link guard (configfile.get_status needs
        # an eventtime: without it every MCU came out as UART, #30)
        sec = self.pc.mcu_section(mcu.get_name())
        try:
            consts = mcu.get_constants()
        except Exception:
            consts = {}
        return link_kind(sec, consts)

    def link_report(self, plans, rows):
        """Host->MCU bytes per second that the correction adds, per MCU and
        speed: the median tx_bytes of a stroke with it minus without it,
        over the stroke's cruise time, summed over the measured motors on
        that MCU.  {mcu: {kind, budget_kBs, speeds, kBs, warn_from}}"""
        ref = self.arms[0]
        per_mcu, mcus = {}, {}
        for name in self.leaders:
            try:
                mcu = self.motors[name].st.stepper.get_mcu()
                mcu_name = mcu.get_name()
            except Exception:
                continue
            mcus[mcu_name] = mcu
            rates = {}
            for v, delta in plans[name]:
                tx = {}
                for r in rows:
                    if r["stepper"] == name and r["speed"] == v and \
                            r.get("tx_bytes") is not None:
                        tx.setdefault(r["arm"] == ref, []).append(
                            r["tx_bytes"])
                if True in tx and False in tx and delta > 0:
                    extra = float(np.median(tx[False]) - np.median(tx[True]))
                    rates[v] = max(0.0, extra) / (delta / v) / 1000.0
            if rates:
                per_mcu.setdefault(mcu_name, []).append(rates)
        out = {}
        for mcu_name, lst in per_mcu.items():
            speeds = sorted(set.intersection(*[set(r) for r in lst]))
            kbs = [round(sum(r[v] for r in lst), 1) for v in speeds]
            kind, budget = self.link_kind(mcus[mcu_name])
            warn = [v for v, k in zip(speeds, kbs)
                    if budget and k > LINK_WARN * budget]
            out[mcu_name] = {"kind": kind, "budget_kBs": budget,
                             "speeds": speeds, "kBs": kbs,
                             "warn_from": warn[0] if warn else None}
        return out

    def run(self):
        self.check_ready()
        plans, arm_tabs = self.prepare()
        rows, spec = self.measure_arms(plans, arm_tabs)
        self.check_stop()
        self.finish(plans, rows, spec)

    def prepare(self):
        """Checks and plan: ({stepper: [(speed, delta)]}, {(arm, stepper):
        tables or None})."""
        pc = self.pc
        pc.check_profile()
        arms = self.arms
        for n in self.names:
            if not pc.store.has(n):
                raise self.gcmd.error("%s has no calibration to verify "
                                      "(use STEPPER=)" % n)
            if not pc.admitted(n):
                raise self.gcmd.error(
                    "%s: profile does not match the driver setup (%s) - "
                    "recalibrate or PHASE_CORRECTION_ENABLE FORCE=1 first"
                    % (n, pc.problem_text()))
            if pc.steppers[n].reference() is None:
                raise self.gcmd.error("%s: no valid electrical angle" % n)
        arm_tabs = {(a, n): self.arm_tables(a, n)
                    for a in arms for n in self.names}
        for (a, n), t in arm_tabs.items():
            if t is not None:
                try:
                    profiles.check_limits(t, pc.harmonics, "%s %s" % (a, n))
                except profiles.ProfileError as e:
                    raise self.gcmd.error(str(e))
        plans = {n: self.speeds_for(
            self.motors[n], self.sweep_speeds(self.motors[n])
            if self.sweep else self.given_speeds, VER_FE)
            for n in self.leaders}
        return plans, arm_tabs

    def measure_arms(self, plans, arm_tabs):
        """All runs, arms and cells in random order; the tables and the
        on/off state are restored afterwards.  -> (rows, spectrum sums)"""
        pc = self.pc
        arms, ref = self.arms, self.arms[0]
        was_enabled = pc.enabled
        saved = pc.store.snapshot(self.names)
        rng = random.Random()
        rows = []
        n_runs = sum(len(p) for p in plans.values()) * 2 * len(arms) \
            * self.repeats
        self.info("phase correction verification: arms %s (vs %s), %d runs, "
                  "about %.0f min" % (", ".join(arms[1:]), ref, n_runs,
                                      n_runs * VER_SEC_PER_RUN / 60.0))
        spec = {}    # (name, speed, arm) -> (sums, counts) per bin
        self.progress_start("verification", n_runs)
        ok = False
        try:
            self.begin()
            for name in self.leaders:
                m = self.motors[name]
                # every configured harmonic is measured; together they
                # are "motor vibration"
                hs = list(pc.harmonics)
                for rep in range(self.repeats):
                    # speeds and arms in random order; within an arm the
                    # + and - stroke back to back (each stroke starts where
                    # the previous one ended, no travel back), the first
                    # direction random per speed
                    cells = list(plans[name])
                    rng.shuffle(cells)
                    for v, delta in cells:
                        order = list(arms)
                        rng.shuffle(order)
                        dirs = [1, -1] if rng.random() < 0.5 else [-1, 1]
                        for arm, sgn in [(a, d) for a in order for d in dirs]:
                            self.set_arm(arm, arm_tabs)
                            on = arm != "off"
                            self.progress(name, v, sgn, on=on, arm=arm,
                                          repeat=rep + 1,
                                          repeats=self.repeats,
                                          speeds=[p[0] for p in
                                                  plans[name]])
                            cap = self.cruise(m, v, sgn, delta, tag={
                                "arm": arm, "rep": rep})
                            # the axes check needs a motor alone
                            z, nz, idx = self.lockin(
                                m, cap, v, hs, axes=arm == "off")
                            dh = {h: (displacement_um(z[h], h, v, m.period)
                                      if m.measurable(h, v) else 0.0)
                                  for h in hs}
                            f, disp = self.disp_spectrum(cap, idx)
                            row = {
                                "stepper": name, "rep": rep, "speed": v,
                                "dir": sgn, "arm": arm,
                                "disp_h": dh,
                                # the lock-in noise between the harmonics
                                # as displacement at each harmonic
                                "noise_h": {h: round(displacement_um(
                                    nz, h, v, m.period), 4)
                                    for h in hs if m.measurable(h, v)},
                                # complex lock-in (acceleration, the motor's
                                # angle): tells a changed motor error from
                                # a changed mechanical response afterwards
                                "z_h": {h: [round(z[h].real, 6),
                                            round(z[h].imag, 6)]
                                        for h in hs if m.measurable(h, v)},
                                "disp_harm": math.sqrt(sum(
                                    x * x for x in dh.values())),
                                "disp_band": self.band_disp_um(f, disp),
                                "band_hz": [BAND_HZ[0], round(min(
                                    BAND_HZ[1], cap.fs * FMAX_FRACTION), 1)],
                                # harmonics above the accelerometer's band:
                                # stored as 0 in disp_h, not measured
                                "out_of_band": [h for h in hs
                                                if not m.measurable(h, v)],
                                "tx_bytes": cap.tx_bytes,
                                # [lowest, median] CS_ACTUAL in the cruise
                                "cs_actual": cap.cs_scale,
                                # [stealth reads, reads] in the cruise
                                "stealth": getattr(cap, "stealth", None)}
                            rows.append(row)
                            sums, cnt = spec.setdefault(
                                (name, v, arm),
                                ([0.0] * (len(SPEC_EDGES) - 1),
                                 [0] * (len(SPEC_EDGES) - 1)))
                            for i, x in enumerate(self.binned(f, disp)):
                                if x is not None:
                                    sums[i] += x
                                    cnt[i] += 1
                            self.progress_step({
                                "m": "ver", "s": name, "v": v, "d": sgn,
                                "on": on, "arm": arm, "r": rep,
                                "harm": round(row["disp_harm"], 3),
                                "band": round(row["disp_band"], 3)})
                    self.info("%s repeat %d/%d done" % (m.label, rep + 1,
                                                        self.repeats))
            ok = True
        finally:
            def restore():
                for n in self.names:
                    try:
                        pc.store.restore({n: saved[n]})
                    except Exception:
                        logging.exception("phase_correction: restore %s", n)
                        pc.fatal("could not restore the tables of %s after "
                                 "verification - restart Klipper" % n)
            self.cleanup([pc.idle, restore,
                          lambda: pc.set_enabled(was_enabled), self.end], ok)
        return rows, spec

    def finish(self, plans, rows, spec):
        """Paired comparison of every arm against the reference arm,
        report and summary."""
        pc = self.pc
        arms, ref = self.arms, self.arms[0]

        def pct(x):
            return "%+.0f%%" % (100 * x) if x is not None else "n/a"
        lines = []
        # disturbed strokes: marked in the report, left out of the statistics
        dist_out, drop = {}, set()
        for name in self.leaders:
            dist = disturbed(rows, name, list(pc.harmonics))
            if not dist:
                continue
            keys, kept = drop_keys(dist, self.repeats)
            drop |= {(name,) + k for k in keys}
            for r in rows:
                for rep_, v, sgn, arm, h in dist:
                    if r["stepper"] == name and (r["rep"], r["speed"], r["dir"],
                                                 r["arm"]) == (rep_, v, sgn, arm):
                        r["disturbed"] = h
            count = {a: sum(1 for d in dist if d[3] == a) for a in arms}
            dist_out[name] = {"strokes": [list(d) for d in dist],
                              "kept_speeds": kept, "per_arm": count}
            n_all = sum(1 for r in rows if r["stepper"] == name)
            lines.append(
                "%s: %d of %d strokes disturbed (%s far above the other "
                "repeats, the other harmonics normal: a bump or sway, not the "
                "motor; %s)%s" % (
                    self.motors[name].label, len(dist), n_all,
                    ", ".join(sorted({"H%d" % d[4] for d in dist})),
                    ", ".join("%s %d" % (a, count[a]) for a in arms),
                    "; left out of the comparison with their pairs"
                    if keys else "") + (
                    "; not left out at %s mm/s (too many there: run again)"
                    % ", ".join("%g" % v for v in kept) if kept else ""))
            for arm in arms[1:]:
                if count[arm] >= 3 and count[arm] > 2 * count[ref]:
                    lines.append(
                        "WARNING %s: more disturbed strokes with %s (%d) "
                        "than %s (%d): possibly the correction itself; run "
                        "the verification again" % (
                            self.motors[name].label, arm, count[arm], ref,
                            count[ref]))
        srows = [r for r in rows if (r["stepper"], r["rep"], r["speed"],
                                     r["dir"]) not in drop]
        by_arm = {}       # every arm vs ref
        for name in self.leaders:
            speeds = [v for v, _ in plans[name]]
            for arm in arms[1:]:
                res = {metric: self.compare(srows, name, speeds, metric,
                                            ref, arm)
                       for metric in ("disp_harm", "disp_band")}
                by_arm.setdefault(arm, {})[name] = res
                head = "%s: %s" % (self.motors[name].label,
                                   "" if arms == ["off", "on"]
                                   else "%s vs %s: " % (arm, ref))
                th, tb = res["disp_harm"]["total"], res["disp_band"]["total"]
                if th["change"] is not None and "worst" in res["disp_harm"]:
                    w, bst = res["disp_harm"]["worst"], res["disp_harm"]["best"]
                    lines.append(
                        "%smotor vibration %s (average over %g-%g mm/s "
                        "%.2f -> %.2f um; per speed %s .. %s, weakest %g "
                        "mm/s; typical speed %s), all vibration >=20 Hz %s"
                        % (head, pct(th["change"]), speeds[0], speeds[-1],
                           th["off_um"], th["on_um"], pct(w["change"]),
                           pct(bst["change"]), w["speed"],
                           pct(res["disp_harm"]["overall"]),
                           pct(tb["change"])))
                else:
                    lines.append("%sno valid pairs" % head)
                for c in ([] if self.sweep else res["disp_harm"]["cells"]):
                    if c["change"] is None:
                        lines.append("  %5.0f mm/s: no valid pairs"
                                     % c["speed"])
                        continue
                    lines.append("  %5.0f mm/s: %.2f -> %.2f um (%s [%s, %s])"
                                 % (c["speed"], c["off_um"], c["on_um"],
                                    pct(c["change"]), pct(c["ci"][0]),
                                    pct(c["ci"][1])))
        cal_range, outside = {}, {}
        for name in self.leaders:
            if not self.sweep:
                k = self.knots_of(name)
                rng = (k[0], k[-1]) if k else None
                if rng:
                    cal_range[name] = rng
                    out = outside_range([v for v, _ in plans[name]], rng)
                    if out:
                        outside[name] = out
                        lines.append(
                            "WARNING %s: %d of %d speeds (%s mm/s) are "
                            "outside the calibrated speeds %g-%g mm/s: "
                            "this checks the held or faded values there, "
                            "not the calibration. Calibrate the speeds you "
                            "verify in one run." % (
                                self.motors[name].label, len(out),
                                len(plans[name]),
                                ", ".join("%g" % v for v in out),
                                rng[0], rng[1]))
        unread = {}
        for name in self.leaders:
            speeds = [v for v, _ in plans[name]]
            u = unreadable(srows, name, speeds, list(pc.harmonics), ref)
            if not u:
                continue
            unread[name] = u
            byh = {}
            for c in u:
                byh.setdefault(c["h"], []).append(c["speed"])
            lines.append(
                "%s: below the accelerometer's noise, these readings say "
                "little either way: %s" % (
                    self.motors[name].label, "; ".join(
                        "H%d at %s mm/s" % (h, ", ".join("%g" % v for v in vs))
                        for h, vs in sorted(byh.items()))))
        worse = {}
        for name in self.leaders:
            speeds = [v for v, _ in plans[name]]
            for arm in arms[1:]:
                w = worse_harmonics(srows, name, speeds,
                                    list(pc.harmonics), ref, arm)
                if not w:
                    continue
                worse.setdefault(arm, {})[name] = w
                byh = {}
                for c in w:
                    byh.setdefault(c["h"], []).append(c)
                far = set(outside.get(name, ()))
                why = ("- outside the calibrated speeds %g-%g mm/s: "
                       "calibrate these speeds" % cal_range[name]
                       if far and all(c["speed"] in far for c in w) else
                       "- the motor's error changed since the calibration "
                       "(after a restart or homing on some printers). "
                       "Check again after a "
                       "restart, then recalibrate this motor")
                lines.append(
                    "WARNING %s: the correction (%s) makes %s worse than %s "
                    "%s."
                    % (self.motors[name].label, arm, "; ".join(
                        "H%d at %s%s" % (h, ", ".join(
                            "%g mm/s %.2f -> %.2f um" % (
                                c["speed"], c["ref_um"], c["arm_um"])
                            for c in sorted(cs, key=lambda c: c["ref_um"]
                                            - c["arm_um"])[:4]),
                            " and %d more speeds" % (len(cs) - 4)
                            if len(cs) > 4 else "")
                        for h, cs in sorted(byh.items())), ref, why))
        sweep = {}
        if self.sweep:
            for name in self.leaders:
                speeds = [v for v, _ in plans[name]]
                cur = sweep_curves(rows, name, speeds, list(pc.harmonics),
                                   arms)
                cur["knots"] = self.knots_of(name)
                sweep[name] = cur
                top = top_residuals(cur, ref, arms[1])
                lines.append("%s sweep %g-%g mm/s, %d speeds: largest "
                             "residuals (%s) %s" % (
                                 self.motors[name].label, speeds[0],
                                 speeds[-1], len(speeds), arms[1],
                                 "; ".join(
                                     "%g mm/s H%d %.2f um (%s %.2f)%s" % (
                                         t["speed"], t["h"], t["on"], ref,
                                         t["off"], ", between calibration "
                                         "speeds %g and %g" % t["between"]
                                         if t["between"] else "")
                                     for t in top) or "none"))
        link = self.link_report(plans, rows)
        for mcu_name, lk in sorted(link.items()):
            pts = ", ".join("%g KB/s at %g mm/s" % (k, v) for v, k in
                            zip(lk["speeds"], lk["kBs"]) if k is not None)
            if not pts:
                continue
            cap = ("%s, about %g KB/s" % (lk["kind"], lk["budget_kBs"])
                   if lk["budget_kBs"] else lk["kind"])
            lines.append("link to MCU '%s' (%s): the correction adds %s (all "
                         "its corrected motors turning)" % (mcu_name, cap, pts))
            if lk["warn_from"] is not None:
                lines.append(
                    "WARNING link to MCU '%s' (%s): from about %g mm/s the "
                    "corrected step data needs more than %d%% of what the "
                    "link carries (measured at compression_error). While "
                    "printing, the link guard coarsens the compression "
                    "there instead of a 'Timer too close' shutdown, which "
                    "keeps less of the correction at those speeds; "
                    "README, Link budget"
                    % (mcu_name, lk["kind"], lk["warn_from"],
                       100 * LINK_WARN))
        spectra = {}
        for name in self.leaders:
            speeds = [v for v, _ in plans[name]]
            per_arm = {}
            for arm in arms:
                per_arm[arm] = []
                for v in speeds:
                    sums, cnt = spec.get((name, v, arm), ([], []))
                    per_arm[arm].append(
                        [round(math.sqrt(x / c), 5) if c else None
                         for x, c in zip(sums, cnt)])
            spectra[name] = {
                "edges": [round(float(e), 2) for e in SPEC_EDGES],
                "speeds": speeds, "period_mm": self.motors[name].period,
                "harmonics": list(pc.harmonics),
                "arms": per_arm}
        try:
            path = self.write_json("verify", {
                "rows": rows, "spectra": spectra,
                "repeats": self.repeats, "arms": arms, "reference": ref,
                "sweep": sweep or None,
                "worse": worse or None,
                "unreadable": unread or None,
                "disturbed": dist_out or None,
                "link": link or None,
                "by_arm": by_arm})
            lines.append("report %s" % path)
        except self.printer.command_error as e:
            lines.append("report NOT WRITTEN (%s)" % e)
        for note in (self.current_note(), self.mode_note(),
                     self.driver_note(),
                     self.axes_note()):
            if note:
                lines.append(note)
        self.info("\n".join(lines))


def sweep_curves(rows, name, speeds, hs, arms):
    """Mean displacement (um) per harmonic, speed and arm over directions
    and repeats: {"speeds", "harmonics", "arms": {arm: {"h": [um or
    None]}}}."""
    acc = {}
    for r in rows:
        if r["stepper"] != name:
            continue
        for h in hs:
            if h in r.get("out_of_band", ()):
                continue
            x = r["disp_h"].get(h, r["disp_h"].get(str(h)))
            if x is not None:
                acc.setdefault((r["arm"], h, r["speed"]), []).append(x)
    out = {"speeds": list(speeds), "harmonics": list(hs), "arms": {}}
    for arm in arms:
        out["arms"][arm] = {
            str(h): [round(sum(v) / len(v), 4) if v else None
                     for v in (acc.get((arm, h, s), []) for s in speeds)]
            for h in hs}
    return out


def disturbed(rows, name, hs):
    """Disturbed strokes of one motor (see DIST_FACTOR): [(rep, speed,
    dir, arm, h)].  The same test for every arm."""
    def val(r, key, h):
        d = r.get(key) or {}
        x = d.get(h, d.get(str(h)))
        return None if x is None else float(x)
    groups = {}
    for r in rows:
        if r["stepper"] == name:
            groups.setdefault((r["speed"], r["dir"], r["arm"]), []).append(r)
    out = []
    for (v, sgn, arm), g in sorted(groups.items(), key=lambda kv: (
            kv[0][0], kv[0][1], str(kv[0][2]))):
        if len(g) < DIST_MIN_REPEATS:
            continue
        med = {}
        for h in hs:
            xs = [val(r, "disp_h", h) for r in g
                  if h not in r.get("out_of_band", ())]
            xs = [x for x in xs if x is not None]
            if len(xs) >= DIST_MIN_REPEATS:
                med[h] = float(np.median(xs))
        for r in sorted(g, key=lambda r: r["rep"]):
            hits = []
            for h, m in med.items():
                x = val(r, "disp_h", h)
                nz = val(r, "noise_h", h) or 0.0
                if x is not None and x > DIST_FACTOR * max(m, nz) and \
                        x - m > DIST_MIN_UM:
                    hits.append(h)
            if len(hits) != 1:
                continue
            h = hits[0]
            calm = True
            for o, mo in med.items():
                x = val(r, "disp_h", o)
                if o != h and x is not None and \
                        x > DIST_OTHERS * max(mo, val(r, "noise_h", o) or 0.0):
                    calm = False
            if calm:
                out.append((r["rep"], v, sgn, arm, h))
    return out


def drop_keys(dist, repeats):
    """(rep, speed, dir) keys to leave out, and the speeds where too many
    strokes were disturbed to leave them out."""
    by_v = {}
    for rep, v, sgn, arm, h in dist:
        by_v.setdefault(v, set()).add((rep, sgn))
    keys, kept = set(), []
    for v, ks in sorted(by_v.items()):
        if len(ks) <= DIST_MAX_SHARE * 2 * repeats:
            keys |= {(rep, v, sgn) for rep, sgn in ks}
        else:
            kept.append(v)
    return keys, kept


# A verification speed below half the lowest calibration point or above
# the default fade-out end (1.25x the highest) tests no calibrated value.
OUTSIDE_LOW = 0.5
OUTSIDE_HIGH = 1.25


def calibrated_range(tables):
    """(lowest, highest) speed with a non-zero correction, or None."""
    k = table_knots(tables)
    return (k[0], k[-1]) if k else None


def outside_range(speeds, rng):
    """The speeds far outside the calibrated range, when they are at
    least a third of the plan (a few slow speeds below a default
    calibration are normal)."""
    lo, hi = rng
    out = [v for v in speeds
           if v < OUTSIDE_LOW * lo - 1e-6 or v > OUTSIDE_HIGH * hi + 1e-6]
    return out if out and 3 * len(out) >= len(speeds) else []


def table_knots(tables):
    """Speeds of the calibration points in these tables (any direction or
    harmonic with a non-zero correction)."""
    out = set()
    for per_h in tables.values():
        for pts in per_h.values():
            for p in pts or ():
                if p[1] > 0:
                    out.add(round(float(p[0]), 2))
    return sorted(out)


def cell_values(rows, name, v, h, arms, key="disp_h"):
    """{arm: [um]} of one speed and harmonic over repeats and directions
    (key "noise_h": the noise; missing in reports before 0.13.1)."""
    vals = {}
    for r in rows:
        if r["stepper"] != name or r["speed"] != v or \
                r["arm"] not in arms or h in r.get("out_of_band", ()):
            continue
        d = r.get(key) or {}
        x = d.get(h, d.get(str(h)))
        if x is not None:
            vals.setdefault(r["arm"], []).append(float(x))
    return vals


def unreadable(rows, name, speeds, hs, ref):
    """(speed, harmonic) cells where the reference arm is below NOISE_SNR
    x the noise: there neither an improvement nor a worsening is real."""
    out = []
    for v in speeds:
        for h in hs:
            noise = [x for xs in cell_values(rows, name, v, h, (ref,),
                                             "noise_h").values() for x in xs]
            a = cell_values(rows, name, v, h, (ref,)).get(ref, [])
            if not noise or not a:
                continue
            nm, am = sum(noise) / len(noise), sum(a) / len(a)
            if am < NOISE_SNR * nm:
                out.append({"speed": v, "h": h, "ref_um": round(am, 3),
                            "noise_um": round(nm, 3)})
    return out


def worse_harmonics(rows, name, speeds, hs, ref, arm):
    """(speed, harmonic) cells where arm is clearly above ref: the mean
    over repeats and directions above WORSE_RATIO x ref, by more than
    WORSE_MIN_UM and two standard errors of the difference.  A correction
    that raises a harmonic no longer matches the motor's error."""
    out = []
    for v in speeds:
        for h in hs:
            vals = {}
            for r in rows:
                if r["stepper"] != name or r["speed"] != v or \
                        r["arm"] not in (ref, arm) or \
                        h in r.get("out_of_band", ()):
                    continue
                x = r["disp_h"].get(h, r["disp_h"].get(str(h)))
                if x is not None:
                    vals.setdefault(r["arm"], []).append(float(x))
            a, b = vals.get(ref, []), vals.get(arm, [])
            if len(a) < 2 or len(b) < 2:
                continue
            ma, mb = sum(a) / len(a), sum(b) / len(b)
            va = sum((x - ma) ** 2 for x in a) / (len(a) - 1)
            vb = sum((x - mb) ** 2 for x in b) / (len(b) - 1)
            se = math.sqrt(va / len(a) + vb / len(b))
            if mb > WORSE_RATIO * ma and mb - ma > max(WORSE_MIN_UM,
                                                       2.0 * se):
                out.append({"speed": v, "h": h, "ref_um": round(ma, 3),
                            "arm_um": round(mb, 3)})
    return out


def top_residuals(cur, ref, arm, n=SWEEP_TOP):
    """The n largest residuals of arm (speed, harmonic), each a local
    maximum along speed, with ref's value and the calibration speeds
    around it."""
    speeds, knots = cur["speeds"], cur.get("knots") or []
    cand = []
    for h in cur["harmonics"]:
        on = cur["arms"][arm][str(h)]
        off = cur["arms"][ref][str(h)]
        for i, y in enumerate(on):
            if y is None:
                continue
            left = on[i - 1] if i > 0 else None
            right = on[i + 1] if i + 1 < len(on) else None
            if (left is not None and left > y) or \
                    (right is not None and right > y):
                continue
            v = speeds[i]
            lo = [k for k in knots if k <= v]
            hi = [k for k in knots if k >= v]
            between = None
            if lo and hi and v not in knots:
                between = (lo[-1], hi[0])
            cand.append({"speed": v, "h": h, "on": y,
                         "off": off[i] if off[i] is not None else
                         float("nan"), "between": between})
    cand.sort(key=lambda c: -c["on"])
    return cand[:n]
