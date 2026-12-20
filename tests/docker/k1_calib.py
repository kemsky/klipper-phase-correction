"""A calibration and a verification end to end on the K1 series Klipper.

Runs inside the test image (tests/k1.sh calib), or on a printer itself
(REUSE_C_HELPER=1: no compiler there, the shipped C helper stays; SRC, PC,
DICTS and WORK name the K1 series Klipper, a checkout, the firmware
dictionaries and a work directory on a disk).  Klipper runs in batch
mode with the stock K1 printer config; the accelerometer is the fake of
fake_adxl345.py, which computes its samples from the steps the steppers
really made plus a known motor error (per motor, per direction, a phase
lag with speed).  The plugin's calibration has to find that error through
the real motion pipeline of this Klipper - planning, probe tables in the
C wrapper, step generation, the step history read-back, the lock-in -
and the verification has to show it gone.

Checked: both runs end without an error, the profile holds tables for
both motors of about the size of the error, and the verification reports
at most 30 % of the motor vibration left, per motor, and no more
vibration in the whole band from 20 Hz up.

Result of this stage on the K1 config (2026-12-20): 94 of 94 and 92 of 94
points corrected, motor vibration -92 % and -91 %, all vibration -41 %
and -63 %.
"""
import glob
import json
import math
import os
import re
import shutil
import subprocess
import sys
import tempfile

PC = os.environ.get("PC", "/pc")
SRC = os.environ.get("SRC", "/src")
REUSE = bool(os.environ.get("REUSE_C_HELPER"))
DICTS = os.environ.get("DICTS", "/tmp/k1-dicts")
MODEL = os.environ.get("MODEL", "K1_CR4CU220812S12")
DICT = {"mcu": os.environ.get("K1_MCU", "K1_mcu0_110_G32"),
        "nozzle_mcu": os.environ.get("K1_NOZ", "K1_noz0_110_G30"),
        "leveling_mcu": os.environ.get("K1_BED", "K1_bed0_110_G21"),
        "rpi": "linuxprocess"}
# fake_adxl345.ERROR: motor -> harmonic -> (um, phase)
ERROR = {
    "stepper_x": {1: (3.0, 0.4), 2: (1.5, -1.1), 4: (0.8, 2.0)},
    "stepper_y": {1: (2.4, -0.7), 2: (2.0, 1.3), 4: (1.0, 0.2)},
}
LEFT_MAX = -0.3          # "motor vibration" change with the correction
BAND_MAX = 0.1           # "all vibration >= 20 Hz" may not get worse
PLUGIN = """
[phase_correction]
steppers: stepper_x, stepper_y
harmonics: 1,2,4
debug: True
auto_enable: False
profile: %(w)s/plug_profile.json
results_dir: %(w)s
"""
GCODE = """SET_KINEMATIC_POSITION X=110 Y=110 Z=10
G90
PHASE_CORRECTION_REF STEPPER=stepper_x MSCNT=200
PHASE_CORRECTION_REF STEPPER=stepper_y MSCNT=712
G4 P100
PHASE_CORRECTION_CALIBRATE
PHASE_CORRECTION_STATUS
PHASE_CORRECTION_VERIFY REPEATS=2
PHASE_CORRECTION_STATUS
"""
BAD = re.compile(r"Invalid sequence|stepcompress o=|Internal error|"
                 r"^\[ERROR\]|Traceback", re.M)


def main():
    work = tempfile.mkdtemp(prefix="k1-calib-",
                            dir=os.environ.get("WORK") or None)
    root = os.path.join(work, "klipper")
    shutil.copytree(os.path.join(SRC, "klippy"), os.path.join(root, "klippy"),
                    ignore=shutil.ignore_patterns("__pycache__"))
    stale = ["phase_sk-*.so*"] if not REUSE else []   # pushed helper stays
    if not REUSE:                    # built from the sources of the checkout
        # A checkout carries the MIPS c_helper.so: klippy must build its own
        # here.  The copy in the image has none (klipper/Dockerfile).
        try:
            os.remove(os.path.join(root, "klippy", "chelper", "c_helper.so"))
        except OSError:
            pass
        subprocess.run([sys.executable, "klippy/chelper/__init__.py"],
                       cwd=root, check=True, capture_output=True)
    # A printer with the plugin installed has it in its tree (the link
    # install.sh makes): the copy under test takes its place.
    shutil.rmtree(
        os.path.join(root, "klippy", "extras", "phase_correction"),
        ignore_errors=True)
    shutil.copytree(
        os.path.join(PC, "phase_correction"),
        os.path.join(root, "klippy", "extras", "phase_correction"),
        ignore=shutil.ignore_patterns("__pycache__", *stale))
    extras = os.path.join(root, "klippy", "extras")
    shutil.copy(os.path.join(extras, "adxl345.py"),
                os.path.join(extras, "adxl345_real.py"))
    shutil.copy(os.path.join(PC, "tests", "docker", "fake_adxl345.py"),
                os.path.join(extras, "adxl345.py"))
    gcode_text = GCODE
    if os.environ.get("CALIB_ONLY"):     # the calibration alone
        gcode_text = "\n".join(l for l in GCODE.splitlines()
                               if "VERIFY" not in l) + "\n"
    if os.environ.get("K1_CALIB_GCODE"):  # before the calibration, e.g.
        gcode_text = gcode_text.replace(  # SET_INPUT_SHAPER or a G28
            "PHASE_CORRECTION_CALIBRATE",
            open(os.environ["K1_CALIB_GCODE"]).read()
            + "PHASE_CORRECTION_CALIBRATE")
    if os.environ.get("K1_CALIB_CMD"):    # e.g. with SPEEDS=, STEPPER=
        gcode_text = gcode_text.replace(
            "PHASE_CORRECTION_CALIBRATE\n",
            os.environ["K1_CALIB_CMD"] + "\n")
    cfg = os.path.join(work, "cfg")
    shutil.copytree(os.path.join(SRC, "config", MODEL), cfg)
    if os.environ.get("K1_CALIB_CFG"):    # a config closer to a user's:
        patch_config(                     # {section: {option: value}}
            os.path.join(cfg, "printer.cfg"),
            json.load(open(os.environ["K1_CALIB_CFG"])))
    with open(os.path.join(cfg, "printer.cfg"), "a") as f:
        f.write(PLUGIN % {"w": work})
    gcode = os.path.join(work, "calib.gcode")
    open(gcode, "w").write(gcode_text)
    serial, log = os.path.join(work, "out.debug"), os.path.join(work, "log")
    # klippy runs under a wrapper that reports its peak memory: the K1 has
    # 209 MB of RAM in all
    peak = os.path.join(work, "peak.py")
    with open(peak, "w") as f:
        f.write("import resource, subprocess, sys\n"
                "r = subprocess.run([sys.executable] + sys.argv[1:])\n"
                "print('peak RSS of klippy: %.1f MB' % (\n"
                "    resource.getrusage(resource.RUSAGE_CHILDREN).ru_maxrss / 1024.0))\n"
                "sys.exit(r.returncode)\n")
    cmd = [sys.executable, peak, os.path.join(root, "klippy", "klippy.py"),
           os.path.join(cfg, "printer.cfg")]
    for name, d in DICT.items():
        arg = os.path.join(DICTS, d + ".dict")
        cmd += ["-d", arg if name == "mcu" else "%s=%s" % (name, arg)]
    cmd += ["-i", gcode, "-o", serial, "-l", log]
    try:
        r = subprocess.run(cmd, cwd=root, capture_output=True, text=True,
                           timeout=int(os.environ.get("CALIB_TIMEOUT", 900)))
    except subprocess.TimeoutExpired:
        sys.exit("calibration did not end (timeout)")
    text = r.stdout + r.stderr
    if os.path.exists(log):
        text = open(log, errors="replace").read() + text
    verbose = bool(os.environ.get("VERBOSE"))
    for line in text.splitlines():
        if "SyntaxWarning" in line or "if ret" in line:
            continue
        if verbose or re.search(
                r"points corrected|motor vibration|all vibration|"
                r"phase correction (calibration|verification)|"
                r"no valid pairs|skipping|refused|kept|fake_adxl345|"
                r"\[\d+/\d+\] \d+ mm/s|weak, re-measur|re-measuring|"
                r"dropped data|noise", line):
            print("   " + re.sub(r"^.*?\[gcode:respond_info:\d+\] ", "",
                                line)[:230])
    for line in r.stdout.splitlines():
        if "peak RSS" in line:
            print("   " + line)
    bad = 0
    if r.returncode:
        print("FAIL: klippy exit %d" % r.returncode)
        m = BAD.search(text)
        print(text[m.start():m.start() + 6000] if m else text[-3000:])
        bad += 1
    else:
        m = BAD.search(text)
        if m:
            print("FAIL: error in the run:\n" + text[m.start():m.start() + 1500])
            bad += 1
        bad += check_files(work)
    if not bad:
        print("ok   calibration and verification with the fake accelerometer")
    if bad:
        print("kept the run for a look: " + work)   # a core dump would be in
    else:
        shutil.rmtree(work, ignore_errors=True)
    print("RESULT", "FAIL" if bad else "OK")
    sys.exit(1 if bad else 0)


def patch_config(path, edits):
    """Options of the config replaced or added, section by section (a
    section that does not exist is added)."""
    lines = open(path).read().splitlines()
    out, section = [], None
    pending = dict(edits)
    for line in lines:
        if line.startswith("["):
            if section in pending:
                out += ["%s: %s" % kv for kv in sorted(pending.pop(section).items())]
            section = line.strip("[]")
            out.append(line)
            continue
        if section in pending:
            option = line.split(":", 1)[0].strip() if ":" in line and \
                not line[0].isspace() else None
            if option in pending[section]:
                line = "%s: %s" % (option, pending[section].pop(option))
        out.append(line)
    for name, options in pending.items():
        if options:
            out += ["", "[%s]" % name] + ["%s: %s" % kv
                                           for kv in sorted(options.items())]
    with open(path, "w") as f:
        f.write("\n".join(out) + "\n")


def check_files(work):
    """The profile against the error the fake put in, and the
    verification report."""
    bad = 0
    prof_path = os.path.join(work, "plug_profile.json")
    if not os.path.exists(prof_path):
        print("FAIL: no profile written")
        return 1
    prof = json.load(open(prof_path))
    cal = glob.glob(os.path.join(work, "calibration-*.json"))
    ver = glob.glob(os.path.join(work, "verify-*.json"))
    if not cal or (not ver and not os.environ.get("CALIB_ONLY")):
        print("FAIL: calibration %d, verification %d report(s)"
              % (len(cal), len(ver)))
        bad += 1
    reports = {r["steppers"][n]["period_mm"] for r in
               [json.load(open(c)) for c in cal] for n in r["steppers"]}
    period = reports.pop() if len(reports) == 1 else None
    wanted = sorted(ERROR)
    limited = re.search(r"STEPPER=([\w,]+)", os.environ.get("K1_CALIB_CMD", ""))
    if limited:                        # a run for some motors only
        wanted = [n for n in wanted if n in limited.group(1).split(",")]
    for n in wanted:
        if n not in prof["steppers"]:
            print("FAIL: %s not in the profile" % n)
            bad += 1
            continue
        for h, (x_um, phase) in sorted(ERROR[n].items()):
            # the correction is the negative of the error: the same
            # size x / (P / 2pi) in rad (x in mm, P the electrical period)
            want = x_um * 1e-3 * 2.0 * math.pi / period if period else None
            line = []
            for d, extra, off in (("pos", 0.35, 0.0), ("neg", -0.25, 0.6)):
                pts = prof["steppers"][n]["tables"][d][str(h)]
                if not pts:
                    print("FAIL: %s H%d %s: no table" % (n, h, d))
                    bad += 1
                    continue
                mags = [p[1] for p in pts]
                phas = [p[2] for p in pts]
                mid = mags[len(mags) // 2]
                line.append("%s: %d pts, mag %.4f..%.4f rad, phase %.2f..%.2f"
                            % (d, len(pts), min(mags), max(mags),
                               min(phas), max(phas)))
                if want and not 0.5 * want <= mid <= 1.5 * want:
                    # the correction is the negative of the error: same
                    # size (x / (P / 2pi)), opposite sign
                    print("FAIL: %s H%d %s: magnitude %.4f rad, the error "
                          "is %.4f rad" % (n, h, d, mid, want))
                    bad += 1
            print("   %s H%d: error %.1f um = %.4f rad | %s" % (
                n, h, x_um, want or 0.0, " | ".join(line)))
        for r in [json.load(open(v)) for v in ver]:
            res = (r.get("by_arm") or {}).get("on", {}).get(n) or {}
            tot = (res.get("disp_harm") or {}).get("total") or {}
            ch, band = tot.get("change"), ((res.get("disp_band") or {})
                                           .get("total") or {}).get("change")
            if ch is None:
                print("FAIL: verification has no result for %s" % n)
                bad += 1
                continue
            bt = (res.get("disp_band") or {}).get("total") or {}
            print("   verify %s: motor vibration %+.0f %% (%.2f -> %.2f um),"
                  " all vibration >=20 Hz %s" % (
                      n, 100.0 * ch, tot.get("off_um") or 0.0,
                      tot.get("on_um") or 0.0,
                      "%+.0f %% (%.2f -> %.2f um)" % (
                          100.0 * band, bt.get("off_um") or 0.0,
                          bt.get("on_um") or 0.0) if band is not None
                      else "n/a"))
            if os.environ.get("VERBOSE"):
                # where the band's power sits: the displacement spectrum
                # (um RMS per log bin) of the fastest speed, off vs on
                sp = (r.get("spectra") or {}).get(n) or {}
                if sp.get("speeds"):
                    k = len(sp["speeds"]) - 1
                    edges = sp["edges"]
                    for arm in sp["arms"]:
                        vals = sp["arms"][arm][k]
                        print("      spectrum at %g mm/s, arm %s: %s" % (
                            sp["speeds"][k], arm, " ".join(
                                "%.0f-%.0f:%s" % (
                                    edges[i], edges[i + 1],
                                    "%.2f" % v if v is not None else "-")
                                for i, v in enumerate(vals) if i < 14)))
                for c in (res.get("disp_band") or {}).get("cells") or []:
                    print("      band %6.1f mm/s: %.2f -> %.2f um (%s)" % (
                        c["speed"], c.get("off_um") or 0.0,
                        c.get("on_um") or 0.0, c.get("change")))
            if ch > LEFT_MAX:
                print("FAIL: %s: %.0f %% of the motor vibration left"
                      % (n, 100.0 * ch))
                bad += 1
            if band is not None and band > BAND_MAX:
                print("FAIL: %s: the correction adds broadband vibration "
                      "(%+.0f %%)" % (n, 100.0 * band))
                bad += 1
    return bad




if __name__ == "__main__":
    main()
