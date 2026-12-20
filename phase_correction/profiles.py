# Phase correction calibration profile: parsing, validation, serialisation
#
# Pure data handling, no klippy objects.  A profile is only published to
# the live plugin after the whole file has been parsed and validated.
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import hashlib
import json
import math
import os
import time

PROFILE_VERSION = 2     # the profile format since the first public release
MAX_TOTAL_MAG = 0.195   # rad: 25 um at a 0.8 mm electrical period
MONOTONIC_LIMIT = 0.9   # sum h*mag < 1 keeps the shifted angle monotonic
# rad per mm/s: how fast the correction may change with speed (summed over
# the harmonics).  While the toolhead accelerates, a steep table moves the
# shift in time; far above any calibration (the steepest seen: 0.02, a
# profile that could not be loaded), it keeps a hand-made or broken table from
# shifting faster than the motor moves.
MAX_SPEED_SLOPE = 0.1
# 32 since 9. 12. 2026 (16 before; a profile with up to 16 points loads as
# it is, one with more is refused by an older plugin)
NSPD = 32               # speed points per table (C side: PS_NSPD)
DIRS = ((1, "pos"), (0, "neg"))


class ProfileError(Exception):
    pass


def empty_tables(harmonics):
    return {d: {h: [] for h in harmonics} for d in (0, 1)}


def _finite(x):
    if not isinstance(x, (int, float)) or isinstance(x, bool):
        return False
    try:
        return math.isfinite(x)
    except OverflowError:       # a JSON integer too large for a float
        return False


def validate_points(pts, where=""):
    """Return a list of (speed, mag, phase) tuples or raise ProfileError.
    Speeds must ascend, magnitudes be >= 0, everything finite."""
    if not isinstance(pts, (list, tuple)):
        raise ProfileError("%s: table is not a list" % where)
    if len(pts) > NSPD:
        raise ProfileError("%s: %d speed points (max %d)"
                           % (where, len(pts), NSPD))
    out = []
    prev = None
    for p in pts:
        if not isinstance(p, (list, tuple)) or len(p) != 3:
            raise ProfileError("%s: point %r is not [speed, mag, phase]"
                               % (where, p))
        if not all(_finite(x) for x in p):
            raise ProfileError("%s: non-numeric or non-finite point %r"
                               % (where, p))
        v, mag, pha = (float(x) for x in p)
        if v < 0.0 or mag < 0.0:
            raise ProfileError("%s: negative speed or magnitude in %r"
                               % (where, p))
        if prev is not None and v <= prev:
            raise ProfileError("%s: speeds must ascend (%g after %g)"
                               % (where, v, prev))
        if abs(pha) > 1000.0:
            raise ProfileError("%s: phase %g out of range" % (where, pha))
        prev = v
        out.append((v, mag, pha))
    return continuous(out)


def continuous(pts):
    """The phases as phase_sk.c interpolates them: linear between two
    speeds, so each step to the next point must be the short way round
    (|step| <= pi).  The first phase is kept; later ones move by whole
    turns.  Profiles written before 0.13 stored a group member in the
    leader's frame (AWD with opposite direction) with every phase wrapped
    to [-pi, pi): between two speeds whose phases straddle +-pi that
    member got a correction turning the long way round, half a turn wrong
    in the middle.  Loading makes them continuous again (no
    recalibration); tables already continuous are unchanged."""
    out, prev = [], None
    for v, mag, pha in pts:
        if prev is not None:
            pha += 2.0 * math.pi * round((prev - pha) / (2.0 * math.pi))
        out.append((v, mag, pha))
        prev = pha
    return out


LOW_HOLD = (1, 2)       # = models.LOW_HOLD_HARMONICS



def check_limits(tables, harmonics, where=""):
    """Aggregate bounds of one stepper's tables {d: {h: [...]}}."""
    for d in (0, 1):
        def peak(h):
            return max((p[1] for p in tables[d][h]), default=0.0)
        total = sum(peak(h) for h in harmonics)
        mono = sum(h * peak(h) for h in harmonics)
        if total > MAX_TOTAL_MAG or mono > MONOTONIC_LIMIT:
            raise ProfileError(
                "%s: correction too large (sum mag %.3f rad > %.3f or sum "
                "h*mag %.3f > %.2f)" % (where, total, MAX_TOTAL_MAG, mono,
                                       MONOTONIC_LIMIT))
        slope = sum(speed_slope(tables[d][h]) for h in harmonics)
        if slope > MAX_SPEED_SLOPE:
            raise ProfileError(
                "%s: correction changes too fast with speed (%.3f rad per "
                "mm/s > %.2f) - speeds too close together or a broken "
                "table" % (where, slope, MAX_SPEED_SLOPE))


def speed_slope(pts):
    """Largest change of one harmonic's correction per mm/s between two
    neighbouring speeds, as phase_sk.c interpolates (magnitude and phase
    linearly; pts continuous): |dmag| + mag * |dphase|, rad per mm/s."""
    out = 0.0
    for (v0, m0, p0), (v1, m1, p1) in zip(pts, pts[1:]):
        if v1 > v0:
            out = max(out, (abs(m1 - m0) + max(m0, m1) * abs(p1 - p0))
                      / (v1 - v0))
    return out


def has_tables(tables):
    return any(t for d in tables.values() for t in d.values())


def parse(data, names, harmonics):
    """Validate a decoded profile.  Returns (steppers, warnings) where
    steppers = {name: {"tables", "fingerprint", "calibrated", "present"}}."""
    if not isinstance(data, dict):
        raise ProfileError("profile is not a JSON object")
    if data.get("type") is not None:
        # calibration/verify reports also have "steppers"
        raise ProfileError("not a phase correction profile (a %s report)"
                           % data["type"])
    warnings = []
    if "steppers" not in data:
        raise ProfileError("not a phase correction profile")
    version = data.get("version")
    if version != PROFILE_VERSION:
        if isinstance(version, int) and version > PROFILE_VERSION:
            raise ProfileError("profile version %r is newer than this plugin "
                               "(%d) - update the plugin"
                               % (version, PROFILE_VERSION))
        raise ProfileError("profile version %r is not supported (made by a "
                           "pre-release plugin) - run "
                           "PHASE_CORRECTION_CALIBRATE again" % (version,))
    src = data["steppers"]
    if not isinstance(src, dict):
        raise ProfileError("'steppers' is not an object")
    if not any(n in src for n in names):
        raise ProfileError("no entry for %s in the file"
                           % ", ".join(names))
    out = {}
    for n in names:
        entry = src.get(n, {})
        if not isinstance(entry, dict):
            # also a present null / [] / false: never read as "no tables"
            raise ProfileError("%s: entry is not an object" % n)
        raw = entry.get("tables")
        if raw is None:
            raw = {}
        if not isinstance(raw, dict):
            raise ProfileError("%s: 'tables' is not an object" % n)
        unknown = set(raw) - set(dn for _, dn in DIRS)
        if unknown:
            raise ProfileError("%s: unknown table keys %s (expected pos, neg)"
                               % (n, ", ".join(sorted(map(str, unknown)))))
        tables = empty_tables(harmonics)
        for d, dn in DIRS:
            # a direction that is there is an object ("neg": null is
            # damage: everything that copies an entry reads it as one)
            per_dir = raw.get(dn, {})
            if not isinstance(per_dir, dict):
                raise ProfileError("%s %s: not an object" % (n, dn))
            for key, pts in per_dir.items():
                try:
                    h = int(key)
                except (TypeError, ValueError):
                    raise ProfileError("%s %s: bad harmonic %r"
                                       % (n, dn, key))
                where = "%s %s H%s" % (n, dn, key)
                pts = validate_points(pts, where)
                if h not in harmonics:
                    if pts:
                        warnings.append("%s ignored (harmonic not "
                                        "configured)" % where)
                    continue
                tables[d][h] = pts
        check_limits(tables, harmonics, n)
        fp = entry.get("fingerprint")
        if fp is not None and (not isinstance(fp, dict) or not all(
                v is None or isinstance(v, (str, int, float, bool))
                for v in fp.values())):
            raise ProfileError("%s: fingerprint is not an object of values"
                               % n)
        out[n] = {"tables": tables,
                  "fingerprint": fp or None,   # {} counts as missing
                  "calibrated": entry.get("calibrated")
                  or data.get("saved"),
                  "adopted": entry.get("adopted"),
                  "model": entry.get("model"),
                  "source": entry.get("source"),
                  "present": n in src}
    for n in src:
        if n not in names:
            warnings.append("%s in profile but not in [phase_correction] "
                            "steppers - ignored" % n)
    return out, warnings


MAX_READ = 64 << 20     # a report with every stroke is a few MB


def read(path):
    try:
        if os.path.getsize(path) > MAX_READ:
            raise ProfileError("cannot read %s: larger than %d MB"
                               % (path, MAX_READ >> 20))
        with open(path) as f:
            return json.load(f)
    except (OSError, ValueError) as e:
        raise ProfileError("cannot read %s: %s" % (path, e))


def build(names, harmonics, tables, provenance, extra=None):
    """The profile as a dict: the tables, and per stepper how they were
    derived."""
    steppers = {}
    for n in names:
        prov = provenance.get(n) or {}
        steppers[n] = {
            "fingerprint": prov.get("fingerprint"),
            "calibrated": prov.get("calibrated"),
            "adopted": prov.get("adopted"),
            "tables": {dn: {str(h): [list(p) for p in tables[n][d][h]]
                            for h in harmonics} for d, dn in DIRS}}
        for k in ("model", "source"):
            if prov.get(k):
                steppers[n][k] = prov[k]
    data = {"version": PROFILE_VERSION, "plugin": "phase_correction",
            "saved": time.strftime("%Y-%m-%d %H:%M:%S"),
            "harmonics": list(harmonics), "steppers": steppers}
    if extra:
        data.update(extra)
    return data


def write_atomic(path, data):
    tmp = path + ".tmp"
    try:
        os.makedirs(os.path.dirname(path) or ".", exist_ok=True)
        with open(tmp, "w") as f:
            json.dump(data, f, indent=1, allow_nan=False)
            f.flush()
            os.fsync(f.fileno())
        os.replace(tmp, path)
    except Exception as e:
        # also what the JSON writer raises on data it cannot write (a
        # RecursionError, a TypeError): the file at 'path' is untouched
        try:
            os.remove(tmp)
        except OSError:
            pass
        raise ProfileError("cannot write %s: %s%s" % (
            path, "" if isinstance(e, (OSError, ValueError))
            else type(e).__name__ + ": ", e))


def tables_id(tables, harmonics):
    """Short identity of one motor's tables, or None without tables.  The
    same tables give the same id before and after a save or a restart
    (tuples / lists, int / float and the order of the keys do not
    matter), so a report can say which tables it measured."""
    if not has_tables(tables):
        return None
    canon = [[d, h, [[float("%.9g" % x) for x in p]
                     for p in tables.get(d, {}).get(h, [])]]
             for d in (0, 1) for h in sorted(harmonics)]
    return hashlib.sha1(json.dumps(canon, separators=(",", ":"))
                        .encode("ascii")).hexdigest()[:10]




def previous_path(path):
    """profile.json -> profile.prev.json (the backup RESTORE swaps in)."""
    root, ext = os.path.splitext(path)
    return root + ".prev" + (ext or ".json")


def _tables_of(data):
    if not isinstance(data, dict):
        return None
    st = data.get("steppers")
    if not isinstance(st, dict):
        return None
    return json.loads(json.dumps(
        {n: (e or {}).get("tables") for n, e in st.items()
         if isinstance(e, dict)}))


def swap_files(path, prev, cur, new):
    """RESTORE: 'new' (the previous profile's data) into path, 'cur' (the
    current one, None when there is no file) into prev.  Every write is
    atomic; when a later one fails the earlier ones are undone, so either
    both files change or neither (ProfileError).  The current data waits
    in path.swap until the end, so it is never only in memory."""
    swap = path + ".swap"
    done = []
    try:
        if cur is not None:
            write_atomic(swap, cur)
        write_atomic(path, new)
        done.append("path")
        if cur is not None:
            os.replace(swap, prev)
        else:
            os.remove(prev)
    except (ProfileError, OSError) as e:
        if done:
            try:
                if cur is not None:
                    write_atomic(path, cur)
                else:
                    os.remove(path)
            except (ProfileError, OSError) as e2:
                raise ProfileError(
                    "cannot swap %s and %s (%s), and the undo failed too "
                    "(%s): the current profile is in %s" % (
                        path, prev, e, e2, swap))
        try:
            os.remove(swap)
        except OSError:
            pass
        raise ProfileError("cannot swap %s and %s: %s" % (path, prev, e))


def backup_previous(path, new_data):
    """Before writing new_data to path: keep the file there as the
    previous profile, unless its tables are the same (a SAVE without a
    change must not overwrite the backup).  -> True when backed up."""
    try:
        old = read(path)
    except ProfileError:
        return False        # missing or unreadable: nothing worth keeping
    if _tables_of(old) is None:
        return False        # not a profile (broken file): nothing to keep
    if _tables_of(old) == _tables_of(new_data):
        return False
    write_atomic(previous_path(path), old)
    return True


STEALTH_ONLY = ("sg4_angle_offset", "cur_p", "cur_i", "angle_p", "angle_i")
# recorded by 0.14 development versions, no longer compared (dedge follows
# the MCU firmware build, not the driver setup)
NOT_COMPARED = ("dedge",)


def fingerprint_diff(saved, now, both=False):
    """Differences that invalidate a calibration ([] = compatible).
    Keys the calibrating plugin version did not record are skipped (later
    versions may record more).  both: two saved fingerprints (REFIT: the
    current provenance against an older report) - a key missing on either
    side is skipped."""
    diffs = []
    spread = not saved.get("en_pwm_mode") and not now.get("en_pwm_mode")
    for key in sorted(saved):
        if both and key not in now:
            # not recorded by the other version; the driver itself is
            # compared
            continue
        a, b = saved.get(key), now.get(key)
        if key in NOT_COMPARED:
            continue
        if spread and key in STEALTH_ONLY:
            # spreadCycle both times: the stealthChop / regulator settings
            # do nothing (profiles from before 0.14 recorded the 5262's
            # regulator also here)
            continue
        if key == "run_current" and _finite(a) and _finite(b):
            # the current is stored rounded to the register's resolution
            if abs(a - b) <= 0.02 * max(abs(a), 1e-6):
                continue
        elif a == b:
            continue
        diffs.append("%s %s->%s" % (key, a, b))
    # no wave table recorded (a driver without one, or set by hand) means
    # the stock table: a custom table now invalidates the calibration
    if "wavetable" not in saved and now.get("wavetable") not in (
            None, "default"):
        diffs.append("wavetable default->%s" % now["wavetable"])
    return diffs
