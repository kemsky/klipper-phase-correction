# Phase correction models: measured points -> correction tables
#
# A calibration measures, per motor / direction / harmonic, a complex
# correction c(v) = mag * exp(j*pha) at a set of speeds.  A model turns
# these points into the runtime tables {(h, dir): [(speed, mag, pha), ...]}.
#
#   table   one table point per accepted speed (linear in speed), with a
#           taper above the last one.  Below the first accepted speed H1
#           and H2 hold their lowest value (LOW_HOLD_HARMONICS: nearly speed
#           independent, and the lowest H1 speeds are often skipped as
#           "weak probe response" while their error is the largest); the
#           other harmonics ramp in from zero (H4 on a custom MSLUT also
#           when measured down to the lowest speed: LOW_RAMP_HARMONICS)
#   static  harmonics in STATIC_HARMONICS (H1, H2: errors fixed to the motor
#           geometry, measured to be nearly speed independent) are a single
#           constant per direction: a robust weighted mean over all accepted
#           speeds, outliers removed.  Stored as two equal points from the
#           lowest calibrated speed to the highest accepted one and tapered
#           above it like a table.  The constant is also applied below the
#           lowest accepted speed - that is the point of the model, and what
#           PHASE_CORRECTION_VERIFY ARMS= has to confirm per printer.  Other
#           harmonics use the table model.
#
# No klippy or numpy dependency: used inside klippy and by the REFIT
# command, which rebuilds a profile from a saved calibration report.
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import cmath
import math

MODELS = ("table", "static")
# The largest correction (rad) a calibration accepts per harmonic; a point
# above it is rejected as "correction too large" (calibrate.py).  Here
# because a report's accepted rows are checked against it before they are
# merged (merge.py): "static" averages the rows, and one damaged row of
# 0.30 rad, an outlier while the others stood, became a 0.15 rad H1
# correction over the whole range once two of them were measured again
# and failed (review 9. 12. 2026).
# H4 was .045 until 0.15.1: 0.9 deg motors and some AWD machines need
# 0.046-0.06 rad at their largest H4 (issue #39 Y at 10 mm/s: 0.047 / 0.046
# for 8.5 um, both directions, next to accepted 0.035-0.045).  Of the 42
# H4 points 30 calibrations rejected above .045, 31 are within .06 and
# 11 above it (0.0601-0.30 rad) stay rejected; an accepted point is still
# measured with its correction (no / little improvement).
CAP = {1: .06, 2: .06, 3: .03, 4: .06, 5: .02, 6: .02, 8: .015}
CAP_OTHER = .02
# the caps of the plugin versions before 0.15.2: what a report they wrote
# can hold (an accepted row above them is damaged)
CAP_BEFORE_0152 = dict(CAP)
CAP_BEFORE_0152[4] = .045


def cap(h):
    return CAP.get(h, CAP_OTHER)


def _version(v):
    try:
        return tuple(int(x) for x in str(v).split("-")[0].split(".")[:3])
    except (TypeError, ValueError):
        return None


def cap_of_writer(h, plugin):
    """The cap a report's writer applied: plugin is the report's
    meta.plugin ("0.15.1", ...); unknown or older than 0.15.2: the old
    caps."""
    v = _version(plugin)
    if v is None or v < (0, 15, 2):
        return CAP_BEFORE_0152.get(h, CAP_OTHER)
    return cap(h)


STATIC_HARMONICS = (1, 2)
STATIC_OUTLIER = 0.5    # drop points further than 0.5*|mean| from the mean
NSPD = 32               # = profiles.NSPD (this module is loaded on its own)
TAPER = 1.15            # taper to zero at 1.15x the last accepted speed
# Below the first accepted speed these harmonics hold their lowest value
# instead of ramping in from zero.  Offline on 8 calibrations (3 printers):
# leaving the lowest accepted H1 point out, holding the next one predicts it
# to 9-17 % (ramp: 52-76 %), and at the skipped 20-30 mm/s H1 points the
# held value agrees with each point's own weak -d/G.
LOW_HOLD_HARMONICS = (1, 2)
# H4 too on the stock sine wave: on 8 community printers (TMC2209, 2240,
# 5160, all stock MSLUT) holding the next point predicts the lowest
# accepted H4 to 0.19 median (ramp: 1.0), H4's magnitude changes 0.94x per
# speed doubling, and a sweep below the lowest calibration speed confirmed
# the held value (#1: H4 4.0 -> 0.24 um at 16 mm/s).  A custom MSLUT
# (black2) changes H4 with speed (about 0.4x per halving): there it ramps.
LOW_HOLD_STOCK_WAVE = (1, 2, 4)
# Not held (custom MSLUT) and measured down to the lowest calibration speed:
# below it these ramp linearly toward zero (a point at half the speed with
# half the value; the runtime holds that) instead of holding the lowest
# value.  black2 (7. 12. 2026, calibration measured down to 10 mm/s):
# tables from the points >= 20 mm/s predict the measured H4 at 10 / 14.5
# mm/s with an RSS error of 0.0030 rad ramped, 0.0056 held, 0.0070 with no
# correction; from >= 30 mm/s 0.0055 ramped, 0.0144 held (worse than none).
LOW_RAMP_HARMONICS = (4,)
# A held harmonic is held only across speeds the calibration could not
# measure (weak probe response, below noise).  Where a lower speed was
# measured and its correction failed (these reasons), the table ramps in
# from zero at the highest such speed instead.  #35 (dual-Y, TMC2240,
# SPLIT=1): H4 rejected at 20-50 mm/s ("no improvement", "inconsistent
# probes"), accepted only at 60 / 80 mm/s; held down from there it took H4
# at 30 mm/s from 0.69 to 1.55 um (- direction, only an 80 mm/s point) and
# 0.75 to 1.80 um (+) in all six verifications.
FAILED_WHY = ("no improvement", "inconsistent probes", "correction too large",
              "model does not fit", "little improvement")
# A plan that starts above this electrical frequency (40 mm/s at a 0.4 mm
# period, 80 mm/s at 0.8 mm) measured nothing near the slow speeds: no
# table is held down from it, every harmonic ramps in from zero (at the
# highest planned speed below its first accepted one, or at the plan's
# lowest speed / TAPER).  Discord 8. 12. 2026 (0.9 deg motors, a
# calibration of 150-300 mm/s only): Y H1 held from 150 mm/s (22-24 mrad,
# about opposite in phase to the 8-9 mrad measured at 40 and 110 mm/s the
# same day) took H1 at 31.8 mm/s from 3.1 to 11.9 um and at 96.7 mm/s from
# 1.1 to 4.2 um.  A plan that starts low keeps the hold even when H1 is
# first accepted far up (weak below): in 5 verifications (dl33, #6, #22,
# #39, this one) H1 held from 75-150 mm/s helped at the slower speeds about
# as often as it hurt (dl33 X+ -32..-78 %, #39 X+ +37..+189 %).
LOW_HOLD_MAX_HZ = 100.0


def hold_max(period):
    """Highest lowest plan speed (mm/s) a table may hold its value below,
    for a motor with this electrical period (mm); None: no limit."""
    try:
        p = float(period)
    except (TypeError, ValueError):
        return None
    return LOW_HOLD_MAX_HZ * p if p > 0 and math.isfinite(p) else None


def low_hold(fingerprint):
    """Harmonics that hold their lowest value below the first accepted
    speed, for a motor with this driver fingerprint (a driver without an
    MSLUT, e.g. TMC2209, runs the stock wave)."""
    wave = (fingerprint or {}).get("wavetable")
    return LOW_HOLD_STOCK_WAVE if wave in (None, "default") \
        else LOW_HOLD_HARMONICS


# G / noise above this counts as this: a noise of 1e-200 in a report (a
# damaged or hand-edited file; a real one is 1e-4 .. 1 of G) overflowed the
# square and ended the command after its measurement with an OverflowError
WEIGHT_SNR_MAX = 1e6


def point_weight(G, noise):
    """Inverse variance of a fitted correction c = -d/G: the error of c
    scales with noise / |G|."""
    G = abs(G)
    if noise and noise > 0 and G > 0:
        return min(G / noise, WEIGHT_SNR_MAX) ** 2
    return 1.0


def _phase_unwrapped(points):
    out, prev = [], None
    for v, c in points:
        ph = cmath.phase(c)
        if prev is not None:
            ph += 2 * math.pi * round((prev - ph) / (2 * math.pi))
        out.append((v, abs(c), ph))
        prev = ph
    return out


def table_model(points, plan_speeds, vtop, h=None, hold=LOW_HOLD_HARMONICS,
                failed=(), vhold=None):
    """points: [(speed, complex c)] accepted; plan_speeds: all measured;
    h: the harmonic (those in hold keep their lowest value below the first
    accepted speed, see low_hold(); the runtime holds end values); failed:
    speeds measured whose correction failed (FAILED_WHY): not held across;
    vhold: hold_max() - a plan starting above it holds nothing (any
    harmonic)."""
    pts = sorted(points, key=lambda x: x[0])
    if not pts:
        return []
    out = [(round(v, 2), round(m, 5), round(ph, 4))
           for v, m, ph in _phase_unwrapped(pts)]
    # compare unrounded speeds: a rounded point must not count as "below"
    below = [v for v in plan_speeds if v < pts[0][0] - 1e-6]
    high = vhold is not None and bool(plan_speeds) \
        and min(plan_speeds) > vhold + 1e-6
    if below and round(max(below), 2) < out[0][0] \
            and (h not in hold or high):
        # the lowest speeds were measured but rejected: ramp in from zero at
        # the highest rejected speed instead of holding a value measured at
        # a different load angle down to speed_min
        out.insert(0, (round(max(below), 2), 0.0, out[0][2]))
    elif h in hold and not high:
        fail_below = [v for v in failed if v < pts[0][0] - 1e-6]
        if fail_below and round(max(fail_below), 2) < out[0][0]:
            out.insert(0, (round(max(fail_below), 2), 0.0, out[0][2]))
    if out[-1][0] < vtop - 1.0:
        # not measurable up to top speed -> taper to zero
        out.append((round(min(out[-1][0] * TAPER, vtop), 2), 0.0,
                    out[-1][2]))
    if not below and high and out[0][1] > 0:
        # the plan starts above the hold range: nothing measured below, so
        # ramp in from zero just below it (like the taper at the top)
        v0, _, p0 = out[0]
        if len(out) < NSPD:
            out.insert(0, (round(v0 / TAPER, 2), 0.0, p0))
        else:
            out[0] = (v0, 0.0, p0)
    elif not below and h in LOW_RAMP_HARMONICS and h not in hold \
            and out[0][1] > 0 and len(out) < NSPD:
        # measured down to the lowest planned speed: ramp toward zero below
        # it (LOW_RAMP_HARMONICS); keeps the taper point when the table is
        # full
        v0, m0, p0 = out[0]
        out.insert(0, (round(v0 / 2, 2), round(m0 / 2, 5), p0))
    return out[:NSPD]


def lookup(table, v):
    """Complex value of a speed table [(v, mag, phase)] at speed v: polar
    interpolation holding the end values, as phase_sk.c ps_lookup."""
    if not table:
        return 0j
    if len(table) == 1 or v <= table[0][0]:
        return cmath.rect(table[0][1], table[0][2])
    if v >= table[-1][0]:
        return cmath.rect(table[-1][1], table[-1][2])
    j = 1
    while j < len(table) - 1 and v > table[j][0]:
        j += 1
    (v0, m0, p0), (v1, m1, p1) = table[j - 1], table[j]
    u = (v - v0) / (v1 - v0)
    return cmath.rect(m0 + u * (m1 - m0), p0 + u * (p1 - p0))


def _wmean(pts):
    wsum = sum(w for _, _, w in pts)
    return sum(c * w for _, c, w in pts) / wsum


def static_value(points):
    """Robust weighted complex mean of [(speed, c, weight)].  Returns
    (c, used speeds, dropped speeds) or None.  Leave-one-out: the point
    furthest from the mean of the others is dropped while it lies more than
    STATIC_OUTLIER * |that mean| away (at most half of the points)."""
    pts = [p for p in points if p[2] > 0]
    if not pts:
        return None
    used = list(pts)
    while len(used) > max(2, (len(pts) + 1) // 2):
        worst, worst_r = None, 0.0
        for i, p in enumerate(used):
            m = _wmean(used[:i] + used[i + 1:])
            r = abs(p[1] - m) / max(abs(m), 1e-12)
            if r > worst_r:
                worst, worst_r = i, r
        if worst is None or worst_r <= STATIC_OUTLIER:
            break
        used.pop(worst)
    return _wmean(used), [p[0] for p in used], sorted(
        set(p[0] for p in pts) - set(p[0] for p in used))


def build(model, measured, plan_speeds, vtop, hold=LOW_HOLD_HARMONICS,
          failed=None, vhold=None):
    """measured: {(h, d): [(speed, complex c, weight)]} of accepted points;
    failed: {(h, d): [speeds]} whose correction failed (failed_from_report);
    vhold: hold_max() of the motor (None: no limit).
    Returns (tables {(h, d): [...]}, notes {(h, d): str})."""
    if model not in MODELS:
        raise ValueError("unknown model %r (use %s)" % (model,
                                                        ", ".join(MODELS)))
    tables, notes = {}, {}
    for (h, d), pts in measured.items():
        if model == "static" and h in STATIC_HARMONICS and len(pts) >= 2:
            sv = static_value(pts)
            if sv is not None:
                c, used, dropped = sv
                # the same value at both ends of the calibrated range: the
                # runtime holds end values, and the default fade-out still
                # follows the calibrated top speed
                mag, pha = round(abs(c), 5), round(cmath.phase(c), 4)
                top = max(v for v, _, _ in pts)
                lo = min(plan_speeds)
                t = [(round(lo, 2), mag, pha), (round(top, 2), mag, pha)]
                if vhold is not None and lo > vhold + 1e-6:
                    # nothing measured near the slow speeds: not applied
                    # there (table_model)
                    t.insert(0, (round(lo / TAPER, 2), 0.0, pha))
                if top < vtop - 1.0:
                    # not accepted up to the top speed: taper like a table
                    t.append((round(min(top * TAPER, vtop), 2), 0.0, pha))
                tables[(h, d)] = t
                notes[(h, d)] = "static from %d speeds%s" % (
                    len(used), " (outliers %s)" % ",".join(
                        "%g" % v for v in dropped) if dropped else "")
                continue
        tables[(h, d)] = table_model([(v, c) for v, c, _ in pts],
                                     plan_speeds, vtop, h, hold,
                                     (failed or {}).get((h, d), ()), vhold)
        notes[(h, d)] = "table, %d speeds" % len(pts)
    return tables, notes


def _failed(why):
    return bool(why) and str(why).startswith(FAILED_WHY)


def failed_from_report(report, harmonics, member=None):
    """{(h, d): [speeds]} measured but whose correction failed (FAILED_WHY)
    in calibration report rows; member: that motor of a SPLIT=1 row (its
    own reason, or the row's when the row failed)."""
    out = {}
    for x in report:
        if x.get("h") not in harmonics:
            continue
        if member is not None:
            mm = ((x.get("split") or {}).get("members") or {}).get(member)
            if mm is None or (mm.get("ok") and x.get("ok")):
                continue
            bad = _failed(mm.get("why")) or (not x.get("ok")
                                             and _failed(x.get("why")))
        else:
            if x.get("ok"):
                continue
            bad = _failed(x.get("why"))
        if bad:
            out.setdefault((x["h"], 1 if x["dir"] > 0 else 0), []).append(
                float(x["speed"]))
    return out


def points_from_report(report, harmonics):
    """Accepted points of one stepper's calibration report rows."""
    measured = {}
    for x in report:
        if not x.get("ok") or x.get("h") not in harmonics:
            continue
        c = complex(*x["c"])
        G = complex(*x["G"]) if x.get("G") else 0j
        weight = point_weight(G, x.get("noise") or 0.0)
        key = (x["h"], 1 if x["dir"] > 0 else 0)
        measured.setdefault(key, []).append((float(x["speed"]), c, weight))
    return measured


# interval checks -----------------------------------------------------------
# Between two calibration speeds the step generation interpolates the
# correction (magnitude and phase).  Where the measured correction turns or
# changes size fast between neighbouring speeds, the value in between is a
# guess; past about 60 deg of phase error a correction stops helping, past
# 120 deg it can make things worse.  Thresholds from 38 single-motor
# calibrations of three machines (0.8 % of intervals flagged) and the
# Phoenix MINI Y pair (64-80 mm/s, H1 +: 96 deg, found).
STEP_DEG = {1: 45.0, 2: 45.0, 4: 75.0}     # other harmonics: ambiguous only
STEP_RATIO = {1: 2.0, 2: 2.5, 4: 2.5}
# A smaller change is a step too where much is at stake: the expected error
# of the interpolated value in the middle of the interval, in um (half the
# change of the correction times the vibration per rad of correction, the
# larger of the two ends), above this.  Issue #39 (0.9 deg motors): X H2 at
# 50 mm/s, a frame resonance, 0.0253 rad for 8.67 um, at 60 mm/s 0.0137 rad
# 41 deg away - below STEP_DEG and STEP_RATIO, 3.0 / 3.2 um by this
# measure, and the verification at 54 mm/s went 1.38 -> 3.54 um.  Any
# harmonic.  Over 30 calibrations (2513 intervals, 149 flagged by turn
# and ratio) 10 more are flagged, all with 6-15 um at stake; 1.5 um: 21,
# 1 um: 44, 3 um: 5 (CHANGELOG 0.15.2).
STEP_ERR_UM = 2.0
AMBIGUOUS_DEG = 120.0
STAKE_UM = 0.2          # vibration at stake (larger of the two points)
SIGNIF = 3.0            # change against the points' uncertainty
DIP = 0.4               # probe response below 0.4 x its neighbours' mean


def interval_err_um(ca, cb, ua, ub):
    """The expected error (um) of the correction interpolated half way
    between two neighbouring speeds: corrections ca, cb (non-zero),
    uncorrected vibration ua, ub (um) there."""
    return abs(cb - ca) / 2.0 * max(ua / abs(ca), ub / abs(cb))


def interval_kind(h, ca, cb, err_um=0.0):
    """Corrections at two neighbouring speeds (and interval_err_um() of
    them) -> (turn deg, size ratio, "ambiguous" / "step" / None)."""
    dphi = abs(math.degrees(cmath.phase(cb / ca)))
    ratio = max(abs(ca), abs(cb)) / min(abs(ca), abs(cb))
    kind = "ambiguous" if dphi > AMBIGUOUS_DEG else (
        "step" if dphi > STEP_DEG.get(h, 361.0)
        or ratio > STEP_RATIO.get(h, float("inf"))
        or err_um > STEP_ERR_UM else None)
    return dphi, ratio, kind


def _rank(x):
    """Flagged intervals in the order they are measured and named: the
    largest expected error first (a report from before 0.15.2 has none:
    the vibration at stake)."""
    e = x.get("err_um")
    return -(e if isinstance(e, (int, float)) and not isinstance(e, bool)
             and math.isfinite(e) else x["stake_um"])


def interval_checks(report, period=None):
    """Calibration report rows of one motor (calibrate.py: speed, dir, h,
    c, G, noise, disp_um, ok) -> {"intervals": [...], "dips": [...]}.
    intervals: neighbouring accepted speeds whose correction changes more
    than interpolation can be trusted with; dips: speeds where the probe
    response drops (a transmission dip, the measured value there is weak)."""
    by = {}
    for x in report:
        if x.get("ok") and x.get("c") is not None and x.get("G") is not None:
            by.setdefault((x["h"], x["dir"]), []).append(x)
    intervals, dips = [], []
    for (h, d), pts in sorted(by.items()):
        pts = sorted(pts, key=lambda x: x["speed"])
        cs = [complex(*x["c"]) for x in pts]
        gs = [abs(complex(*x["G"])) for x in pts]
        for i in range(len(pts) - 1):
            a, b, ca, cb = pts[i], pts[i + 1], cs[i], cs[i + 1]
            if abs(ca) < 1e-12 or abs(cb) < 1e-12:
                continue
            stake = max(a.get("disp_um") or 0.0, b.get("disp_um") or 0.0)
            sig = math.hypot((a.get("noise") or 0.0) / max(gs[i], 1e-30),
                             (b.get("noise") or 0.0) / max(gs[i + 1], 1e-30))
            if stake < STAKE_UM or (sig > 0 and abs(cb - ca) / sig < SIGNIF):
                continue
            err = interval_err_um(ca, cb, a.get("disp_um") or 0.0,
                                  b.get("disp_um") or 0.0)
            dphi, ratio, kind = interval_kind(h, ca, cb, err)
            if kind:
                intervals.append({
                    "h": h, "dir": d, "from": a["speed"], "to": b["speed"],
                    "dphi_deg": round(dphi, 1), "ratio": round(ratio, 2),
                    "stake_um": round(stake, 3), "err_um": round(err, 3),
                    "kind": kind})
        for i in range(1, len(pts) - 1):
            ref = math.sqrt(gs[i - 1] * gs[i + 1])
            if ref > 0 and gs[i] < DIP * ref:
                dips.append({"h": h, "dir": d, "speed": pts[i]["speed"],
                             "ratio": round(gs[i] / ref, 2),
                             "hz": round(h * pts[i]["speed"] / period, 1)
                             if period else None})
    return {"intervals": intervals, "dips": dips}


# The speeds suggested for a flagged interval, and measured right away by
# the calibration (GAPS=1, the default): at most this many per motor, the
# intervals with the largest expected error (err_um) first.
GAP_MAX = 3
# A suggested speed must stay this far (relative to itself) from both ends
# of its interval and from every planned speed.  MERGE=1 replaces a
# calibrated speed within 5 % of a new one (merge.MERGE_TOL, the same
# number): a suggestion closer than that to an end of its interval would
# take out a point that flagged it (100-108 mm/s: 104 would replace both).
# And the ends are the neighbouring ACCEPTED speeds of one harmonic: a speed
# planned between them was measured and rejected for it, measuring next to
# it again gains nothing.  An interval narrower than about 10 % gets no
# suggestion.
GAP_TOL = 0.05


def _mid(a, b, tol):
    """The speed suggested for the interval a..b: its middle in whole mm/s
    when that is inside and clear of both ends, else to 0.1 mm/s (2.6-2.8:
    2.7, not 3), else None."""
    mid = a + (b - a) / 2.0     # not (a + b) / 2: the sum can overflow
    if not math.isfinite(mid):
        return None
    for v in (float(round(mid)), round(mid, 1)):
        if a < v < b and min(v - a, b - v) > tol * v + 1e-9:
            return v
    return None


def interval_mids(checks, limit=GAP_MAX, speeds=(), tol=GAP_TOL):
    """The speeds interval_checks() suggests: one inside each flagged
    interval (_mid), the intervals with the largest expected error first
    (_rank); limit: at
    most so many (None: all); speeds: the plan - no suggestion within tol
    of one of its speeds.  A stored list (checks["suggested"], written by
    the calibration with its plan) is not used here: see suggested()."""
    mids = []
    for x in sorted(checks["intervals"], key=_rank):
        v = _mid(float(x["from"]), float(x["to"]), tol)
        if v is None or v in mids or any(
                abs(s - v) <= tol * v + 1e-9 for s in speeds):
            continue
        mids.append(v)
    return mids if limit is None else mids[:limit]


def suggested(checks, speeds=(), room=None, tol=GAP_TOL):
    """The suggestions of a report's interval checks, ascending: the list
    the calibration stored ("suggested": what its console note named and
    the panel offers), for a report without one computed from its
    intervals.  A stored speed counts only if it still is a safe one:
    inside a flagged interval, tol away from its ends and from every speed
    of the plan 'speeds' (a list edited by hand or written by another
    version must not make MERGE=1 replace calibrated speeds).  room: free
    places of the plan (None: not limited) - no more than fit."""
    got = checks.get("suggested")
    if got is None:
        got = interval_mids(checks, GAP_MAX, speeds, tol)
    else:
        def safe(v):
            return isinstance(v, (int, float)) and not isinstance(v, bool) \
                and v > 0 and math.isfinite(v) and any(
                    float(x["from"]) < v < float(x["to"])
                    and min(v - float(x["from"]), float(x["to"]) - v)
                    > tol * v + 1e-9 for x in checks["intervals"]) \
                and not any(abs(s - v) <= tol * v + 1e-9 for s in speeds)
        got = [v for v in got if safe(v)][:GAP_MAX]
    got = sorted(set(float(v) for v in got))
    return got if room is None else got[:max(0, room)]


def gap_speeds(checks, speeds, room, limit=GAP_MAX, tol=GAP_TOL, fits=None):
    """Suggested speeds to measure on top of the plan 'speeds': at most
    'limit' and 'room' (free places in the plan), none within tol of a
    planned speed or of each other.  fits(v): can this speed be measured
    (speed / travel limits)?  One that cannot does not count against the
    caps: the next suggestion takes its place.  Ascending."""
    out = []
    for v in interval_mids(checks, None, speeds, tol):
        if len(out) >= min(limit, room):
            break
        if any(abs(s - v) <= tol * v + 1e-9 for s in out):
            continue
        if fits is None or fits(v):
            out.append(v)
    return sorted(out)


def interval_note(label, checks):
    """One console line for a motor's interval checks, or None."""
    iv = checks["intervals"]
    if not iv:
        return None
    # more than the line holds: those with the largest expected error
    iv = sorted(iv, key=_rank)
    worst = max(iv, key=lambda x: x["stake_um"])
    mids = suggested(checks)
    txt = ", ".join("%g-%g mm/s (H%d%s: %.0f deg%s)" % (
        x["from"], x["to"], x["h"], "+" if x["dir"] > 0 else "-",
        x["dphi_deg"], ", x%.1f" % x["ratio"] if x["ratio"] > 1.5 else "")
        for x in sorted(iv[:4], key=lambda x: (x["from"], x["h"], x["dir"])))
    more = len(iv) - 4
    hz = sorted(set(d["hz"] for d in checks["dips"] if d["hz"]))
    return ("%s: the correction changes fast between %s%s; between these "
            "speeds it is interpolated, not measured%s (largest at stake "
            "%.2f um). %s" % (
                label, txt, " and %d more" % more if more > 0 else "",
                "; probe response dips near %s Hz" % "/".join(
                    "%.0f" % f for f in hz[:3]) if hz else "",
                worst["stake_um"],
                "For measured values add %s to SPEEDS=" % ",".join(
                    "%g" % v for v in mids) if mids else
                "No speed in between is suggested (the calibration speeds "
                "there are less than about 10 % apart, or one in between "
                "was measured and rejected)"))

