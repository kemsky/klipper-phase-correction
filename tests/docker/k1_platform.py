"""Stock equivalence and the correction's effect, on the K1 series Klipper.

Runs inside the test image (tests/k1.sh).  Klipper runs in batch mode
(klippy.py -o: no hardware, the MCU messages go to a file) with a real K1
printer config, and the step streams are decoded.  Each program
tests/k1/t_<name>.gcode runs four times:

  on     the plugin with the correction on (debug tables, a fixed angle
         reference: PHASE_CORRECTION_TABLE / REF)
  zero   the same with all table magnitudes 0.  The correction is attached,
         flushed and compressed exactly like "on", only without a shift,
         so on - zero is the correction alone
  off    the same G-code with ENABLE replaced by DISABLE
  stock  a config without [phase_correction], the plugin's commands
         replaced by M400

Checked per stepper:
  * off is bit-identical to stock (step clocks and directions): switched
    off, the plugin leaves the step stream exactly as without it;
  * on and zero have the same net travel, and the same step count but for
    a few step pairs (the correction is finer than a microstep and may add
    a pair where the motion reverses);
  * the correction has an effect (on - zero is at least 1 us rms): the
    plugin attached, the layout check passed;
  * steps stay in order (no two steps on one clock tick).

"home" and "fm" (Klipper's homing, FORCE_MOVE) are checked within each
run only: batch mode takes the print time after a homing or a long flush
from the wall clock, so two runs of the same G-code differ in step times.

Klipper's batch mode can exit before a large serial output file is
completely written (the dense step stream of the corrected steppers makes
this more likely).  A truncated file is detected (the motor-off commands
sent at exit are missing) and the run repeated.
"""
import math
import os
import re
import shutil
import subprocess
import sys
import tempfile

PC = "/pc"
SRC = "/src"
DICTS = os.environ.get("DICTS", "/tmp/k1-dicts")
MODEL = os.environ.get("MODEL", "K1_CR4CU220812S12")
TESTS = os.path.join(PC, "tests", "k1")
DEFAULT = ["stock", "skp", "is", "dis", "fm", "home"]
PER_RUN_ONLY = {"home", "fm"}
DICT = {"mcu": "K1_mcu0_110_G32", "nozzle_mcu": "K1_noz0_110_G30",
        "leveling_mcu": "K1_bed0_110_G21", "rpi": "linuxprocess"}
INPUT_SHAPER = """
[input_shaper]
shaper_type_x: ei
shaper_freq_x: 72.4
shaper_type_y: mzv
shaper_freq_y: 49.4
"""
PLUGIN = """
[phase_correction]
steppers: stepper_x, stepper_y
harmonics: 1,2,4,8
blend_band: 10
fade_start: 0
fade_end: 0
debug: True
auto_enable: False
profile: %(w)s/plug_profile.json
results_dir: %(w)s
"""
BAD = re.compile(r"Invalid sequence|stepcompress o=|Internal error")
sys.path.insert(0, os.path.join(PC, "tests"))
import steps  # noqa: E402


def sh(cmd, cwd=None, timeout=600):
    return subprocess.run(cmd, cwd=cwd, capture_output=True, text=True,
                          timeout=timeout)


def tree(work):
    """A copy of the K1 Klipper host code with its C helper built for this
    machine, and the plugin linked in as it is installed."""
    root = os.path.join(work, "klipper")
    shutil.copytree(os.path.join(SRC, "klippy"), os.path.join(root, "klippy"),
                    ignore=shutil.ignore_patterns("__pycache__"))
    # A checkout carries the MIPS c_helper.so: klippy must build its own
    # here.  The copy in the image has none (klipper/Dockerfile).
    try:
        os.remove(os.path.join(root, "klippy", "chelper", "c_helper.so"))
    except OSError:
        pass
    r = sh([sys.executable, "klippy/chelper/__init__.py"], cwd=root)
    if r.returncode:
        sys.exit("klippy C helper build failed:\n" + r.stderr[-2000:])
    shutil.copytree(
        os.path.join(PC, "phase_correction"),
        os.path.join(root, "klippy", "extras", "phase_correction"),
        ignore=shutil.ignore_patterns("__pycache__", "phase_sk-*.so*"))
    return root


def configs(work):
    stock = os.path.join(work, "cfg_stock")
    shutil.copytree(os.path.join(SRC, "config", MODEL), stock)
    plug = os.path.join(work, "cfg_plug")
    shutil.copytree(stock, plug)
    for cfg in (stock, plug):
        with open(os.path.join(cfg, "printer.cfg"), "a") as f:
            f.write(INPUT_SHAPER)
    with open(os.path.join(plug, "printer.cfg"), "a") as f:
        f.write(PLUGIN % {"w": work})
    return stock, plug


def complete(root, serial):
    """A complete output ends with the motor-off commands sent at exit."""
    r = sh([sys.executable, "parsedump.py",
            os.path.join(DICTS, DICT["mcu"] + ".dict"), serial],
           cwd=os.path.join(root, "klippy"))
    last = (r.stdout.strip().splitlines() or [""])[-1]
    return bool(re.search(r"queue_digital_out|spi_send|tmcuart_send", last))


def run(root, cfg, gcode, base):
    """Klippy in batch mode -> the run's log is <base>.log, the serial
    output <base>.debug; returns False when the run failed."""
    for try_ in range(1, 6):
        serial, log = base + ".debug", base + ".log"
        for p in (serial, log):
            if os.path.exists(p):
                os.remove(p)
        cmd = [sys.executable, os.path.join(root, "klippy", "klippy.py"),
               os.path.join(cfg, "printer.cfg")]
        for name, d in DICT.items():
            arg = os.path.join(DICTS, d + ".dict")
            cmd += ["-d", arg if name == "mcu" else "%s=%s" % (name, arg)]
        cmd += ["-i", gcode, "-o", serial, "-l", log]
        try:
            r = sh(cmd, cwd=root, timeout=300)
        except subprocess.TimeoutExpired:
            print("FAIL %s: klippy did not end" % base)
            return False
        if r.returncode:
            print("FAIL %s: klippy exit %d" % (os.path.basename(base),
                                               r.returncode))
            return False
        text = open(log, errors="replace").read()
        if BAD.search(text):
            print("FAIL %s: step generation error" % os.path.basename(base))
            for m in BAD.finditer(text):
                print("   " + text[m.start():m.start() + 160])
            return False
        if complete(root, serial):
            return True
        print("note: %s output truncated by batch mode, retry %d"
              % (os.path.basename(base), try_))
    return os.path.basename(base).split("_")[-1] in PER_RUN_ONLY


def decode(root, base):
    r = sh([sys.executable, "parsedump.py",
            os.path.join(DICTS, DICT["mcu"] + ".dict"), base + ".debug"],
           cwd=os.path.join(root, "klippy"))
    return steps.steps(r.stdout)


def stretches(d):
    """[(start, end)] of the stretches of equal direction."""
    out, a = [], 0
    for i in range(1, len(d) + 1):
        if i == len(d) or d[i] != d[a]:
            out.append((a, i))
            a = i
    return out


TINY = 4     # steps: an excursion this short is one at a turnaround


def pair_stretches(dc, dz, sx, sz):
    """[(i, j)]: the stretches of 'on' and 'zero' that belong together, or
    None when they cannot be aligned.  Paired stretches have the same
    direction and lengths within 2 steps (a turnaround that moved across a
    microstep boundary).  A stretch of at most TINY steps may stay
    unpaired on either side: the correction is finer than a microstep and
    takes one step further out and one more back at a slow turnaround, an
    excursion that the run without correction does not make.  Minimum
    cost alignment (pair: the length difference; skip: 1)."""
    n, m = len(sx), len(sz)
    inf = 10 ** 9
    cost = [[inf] * (m + 1) for _ in range(n + 1)]
    how = [[None] * (m + 1) for _ in range(n + 1)]
    cost[0][0] = 0
    for i in range(n + 1):
        for j in range(m + 1):
            c = cost[i][j]
            if c >= inf:
                continue
            if i < n and j < m:
                a, b = sx[i][1] - sx[i][0], sz[j][1] - sz[j][0]
                if dc[sx[i][0]] == dz[sz[j][0]] and abs(a - b) <= 2:
                    if c + abs(a - b) < cost[i + 1][j + 1]:
                        cost[i + 1][j + 1] = c + abs(a - b)
                        how[i + 1][j + 1] = (i, j)
            if i < n and sx[i][1] - sx[i][0] <= TINY \
                    and c + 1 < cost[i + 1][j]:
                cost[i + 1][j], how[i + 1][j] = c + 1, (i, j)
            if j < m and sz[j][1] - sz[j][0] <= TINY \
                    and c + 1 < cost[i][j + 1]:
                cost[i][j + 1], how[i][j + 1] = c + 1, (i, j)
    if cost[n][m] >= inf:
        return None
    out, i, j = [], n, m
    while i or j:
        pi, pj = how[i][j]
        if pi < i and pj < j:
            out.append((pi, pj))
        i, j = pi, pj
    return out[::-1]


def align(x, y, pairs):
    """Pairs of steps of x and y over the paired stretches.  Per stretch
    the step alignment is the one (a shift of at most 2 steps either way)
    at which the step times agree best: a stretch that is longer has its
    extra step at either end (a turnaround that moved across a microstep
    boundary), and after a tiny excursion with an odd difference the next
    stretch is a whole step off until the next reversal restores parity.
    Tiny stretches are left out: when the correction's ripple (finer than
    a microstep) crosses a step boundary during a move on which the motor
    nominally stands still, a step lands here or there within the move -
    nothing to compare in time."""
    px, py = [], []
    for (a, i), (b, j) in pairs:
        la, lb = i - a, j - b
        if min(la, lb) <= TINY:
            continue
        best = None
        for r in range(-2, 3):        # x[q] belongs to y[q + r]
            q0, q1 = max(0, -r), min(la, lb - r)
            if q1 - q0 < min(la, lb) - 2:
                continue
            c = sum(abs(x[a + q] - y[b + q + r]) for q in range(q0, q1))
            if best is None or c < best[0]:
                best = (c, q0, q1, r)
        _, q0, q1, r = best
        px += x[a + q0:a + q1]
        py += y[b + q0 + r:b + q1 + r]
    return px, py


def main():
    want = [a for a in sys.argv[1:]] or DEFAULT
    bad = 0
    work = tempfile.mkdtemp(prefix="k1-pc-")
    root = tree(work)
    stock_cfg, plug_cfg = configs(work)
    us = 1e6 / steps.clock_freq(os.path.join(DICTS, DICT["mcu"] + ".dict"))
    for t in want:
        base = os.path.join(TESTS, "t_%s.gcode" % t)
        if not os.path.exists(base):
            print("FAIL %s: no tests/k1/t_%s.gcode" % (t, t))
            bad += 1
            continue
        text = open(base).read()
        g = {
            "on": text,
            "zero": re.sub(r"MAGS=([\d.,]+)",
                           lambda m: "MAGS=" + ",".join(
                               ["0"] * len(m.group(1).split(","))), text),
            "off": re.sub(r"^PHASE_CORRECTION_ENABLE.*",
                          "PHASE_CORRECTION_DISABLE", text, flags=re.M),
            "stock": re.sub(r"^PHASE_CORRECTION_.*", "M400", text,
                            flags=re.M),
        }
        ok = True
        for state in ("on", "zero", "off", "stock"):
            path = os.path.join(work, "%s_%s.gcode" % (t, state))
            open(path, "w").write(g[state])
            cfg = stock_cfg if state == "stock" else plug_cfg
            if not run(root, cfg, path,
                       os.path.join(work, "%s_%s" % (t, state))):
                ok = False
        if not ok:
            bad += 1
            continue
        full = {s: decode(root, os.path.join(work, "%s_%s" % (t, s)))
                for s in ("on", "zero", "off", "stock")}
        bad += check(t, full, us)
    shutil.rmtree(work, ignore_errors=True)
    print("RESULT", "FAIL" if bad else "OK")
    sys.exit(1 if bad else 0)


def check(t, full, us):
    bad = 0
    if t in PER_RUN_ONLY:
        total = 0
        for n, r in sorted(full.items()):
            if not sum(len(v) for v in r.values()):
                print("FAIL %s %s: no steps decoded" % (t, n))
                bad += 1
            for pin, lst in sorted(r.items()):
                lo, _ = steps.min_intervals(lst)
                if lo is not None and lo <= 0:
                    print("FAIL %s %s %s: steps out of order (%d ticks)"
                          % (t, n, pin, lo))
                    bad += 1
            total += len(lst)
        print("%-5s %s%d steps in 4 runs, all in order" % (
            t, "FAIL " if bad else "ok   ", total))
        return bad
    # correction off must be the stock step stream, clocks and directions
    for pin in sorted(set(full["off"]) | set(full["stock"])):
        if full["off"].get(pin) != full["stock"].get(pin):
            a, b = full["off"].get(pin, []), full["stock"].get(pin, [])
            i = next((k for k, (x, y) in enumerate(zip(a, b)) if x != y),
                     min(len(a), len(b)))
            print("FAIL %s %s: correction off differs from stock (steps "
                  "%d vs %d, first difference at step %d)"
                  % (t, pin, len(a), len(b), i))
            bad += 1
    pins = set(full["on"])
    if not pins or any(set(full[s]) != pins for s in ("zero", "off", "stock")):
        print("FAIL %s: decoded step pins differ or are empty" % t)
        return bad + 1
    summary = []
    for pin in sorted(pins):
        on, zero = full["on"][pin], full["zero"][pin]
        net = [sum(1 if d else -1 for _, d in r) for r in (on, zero)]
        if net[0] != net[1]:
            print("FAIL %s %s: net travel changed by the correction (%d vs"
                  " %d steps)" % (t, pin, net[0], net[1]))
            bad += 1
            continue
        rc = [c for c, _ in on]
        zc = [c for c, _ in zero]
        dc = [d for _, d in on]
        dz = [d for _, d in zero]
        sx, sz = stretches(dc), stretches(dz)
        pairs = pair_stretches(dc, dz, sx, sz)
        if pairs is None:
            print("FAIL %s %s: the step streams of on and zero cannot be "
                  "aligned (%d vs %d steps, %d vs %d direction changes)"
                  % (t, pin, len(on), len(zero), len(sx), len(sz)))
            bad += 1
            continue
        rc, zc = align(rc, zc, [(sx[i], sz[j]) for i, j in pairs])
        d = [(x - y) * us for x, y in zip(rc, zc)]
        rms = math.sqrt(sum(x * x for x in d) / max(1, len(d))) if d else 0.0
        extra = len(on) - len(zero)
        note = (" (%+d steps in %d excursion(s) at turnarounds, %d of %d "
                "steps compared)" % (extra, len(sx) + len(sz) - 2 * len(pairs),
                                     len(rc), len(zero))) if extra \
            or len(pairs) != len(sx) else ""
        if t == "stock":
            if full["on"][pin] != full["stock"][pin]:
                print("FAIL %s %s: no correction commands, but the step "
                      "stream differs from stock" % (t, pin))
                bad += 1
        elif rms < 1.0:
            # the correction did not reach the step stream (the plugin
            # refused to attach, a layout check failed, an API change)
            print("FAIL %s %s: correction has no effect (rms %.3f us)"
                  % (t, pin, rms))
            bad += 1
        summary.append("%s: %d steps, on - zero rms %.1f us%s" % (
            pin, len(on), rms, note))
    print("%-5s %s%s" % (t, "FAIL " if bad else "ok   ", "; ".join(summary)))
    return bad


if __name__ == "__main__":
    main()
