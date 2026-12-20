"""What the correction costs on the K1's MCU link (batch mode).

Runs inside the test image (tests/k1.sh).  The K1 series talks to its
MCUs over 230400 baud UART (about 20.7 KB/s).  The correction modulates the
step intervals, so step compression needs far more queue_step messages
than at a constant interval.  For each toolhead speed one diagonal move is
run in Klipper's batch mode and the queue_step messages of X and Y are
counted: stock, and with a typical correction at several compression
tolerances.  15 bytes per message on the wire (1 length, 10 payload,
4 trailer).  The numbers are what the link guard works with on the
printer (linkguard.py): a link carries BUDGET_FRAC of its rate.
"""
import os
import re
import shutil
import subprocess
import sys
import tempfile

PC, SRC = "/pc", "/src"
DICTS = os.environ.get("DICTS", "/tmp/k1-dicts")
MODEL = os.environ.get("MODEL", "K1_CR4CU220812S12")
DICTS_ALL = {"mcu": os.environ.get("K1_MCU", "K1_mcu0_110_G32"),
             "nozzle_mcu": os.environ.get("K1_NOZ", "K1_noz0_110_G30"),
             "leveling_mcu": os.environ.get("K1_BED", "K1_bed0_110_G21"),
             "rpi": "linuxprocess"}
DICT = DICTS_ALL["mcu"] + ".dict"
SPEEDS = [50, 100, 150, 200, 250, 300, 400, 500]     # toolhead mm/s
TOLERANCES = [2e-6, 4e-6, 8e-6, 25e-6]               # compression_error
WIRE_BYTES = 15
BAUD = 230400
LINK_KBS = BAUD * 0.9e-4                             # linkguard.UART_KBS_PER_BAUD
BUDGET_KBS = 0.85 * LINK_KBS                         # linkguard.BUDGET_FRAC
PLUGIN = """
[phase_correction]
steppers: stepper_x, stepper_y
harmonics: 1,2,4
blend_band: 10
fade_start: 0
fade_end: 0
debug: True
auto_enable: False
compression_error: %(tolerance).1e
profile: %(w)s/plug_profile.json
results_dir: %(w)s
"""
TABLES = """PHASE_CORRECTION_TABLE STEPPER=stepper_x DIR=POS H=1 SPEEDS=20,60,120,200 MAGS=0.01,0.02,0.015,0.008 PHAS=0,1,2,3
PHASE_CORRECTION_TABLE STEPPER=stepper_x DIR=NEG H=2 SPEEDS=20,200 MAGS=0.012,0.012 PHAS=-1,2
PHASE_CORRECTION_TABLE STEPPER=stepper_x DIR=BOTH H=4 SPEEDS=20,200 MAGS=0.008,0.006 PHAS=0.3,1.1
PHASE_CORRECTION_TABLE STEPPER=stepper_y DIR=BOTH H=1 SPEEDS=30,90,200 MAGS=0.02,0.012,0.007 PHAS=0.5,1.5,2.5
PHASE_CORRECTION_TABLE STEPPER=stepper_y DIR=BOTH H=4 SPEEDS=20,100 MAGS=0.005,0.003 PHAS=0.3,0.6
PHASE_CORRECTION_REF STEPPER=stepper_x MSCNT=200
PHASE_CORRECTION_REF STEPPER=stepper_y MSCNT=712
"""
sys.path.insert(0, os.path.join(PC, "tests"))
import steps  # noqa: E402


def main():
    work = tempfile.mkdtemp(prefix="k1-budget-")
    root = os.path.join(work, "klipper")
    shutil.copytree(os.path.join(SRC, "klippy"), os.path.join(root, "klippy"),
                    ignore=shutil.ignore_patterns("__pycache__"))
    # A checkout carries the MIPS c_helper.so: klippy must build its own
    # here.  The copy in the image has none (klipper/Dockerfile).
    try:
        os.remove(os.path.join(root, "klippy", "chelper", "c_helper.so"))
    except OSError:
        pass
    subprocess.run([sys.executable, "klippy/chelper/__init__.py"],
                   cwd=root, check=True, capture_output=True)
    shutil.copytree(
        os.path.join(PC, "phase_correction"),
        os.path.join(root, "klippy", "extras", "phase_correction"),
        ignore=shutil.ignore_patterns("__pycache__", "phase_sk-*.so*"))
    configs = {}
    cfg = os.path.join(work, "cfg_stock")
    shutil.copytree(os.path.join(SRC, "config", MODEL), cfg)
    configs["stock"] = cfg
    for tol in TOLERANCES:
        name = "%.0f" % (tol * 1e6)
        cfg = os.path.join(work, "cfg_" + name)
        shutil.copytree(os.path.join(SRC, "config", MODEL), cfg)
        with open(os.path.join(cfg, "printer.cfg"), "a") as f:
            f.write(PLUGIN % {"w": work, "tolerance": tol})
        configs[name] = cfg
    us = 1e6 / steps.clock_freq(os.path.join(DICTS, DICT))
    cols = ["stock"] + sorted((k for k in configs if k != "stock"), key=float)
    print("K1 %s: UART %d baud = %.1f KB/s on the link, the link guard "
          "budgets %.1f KB/s (linkguard.py).  One diagonal move: each motor "
          "turns at 0.71 x the toolhead speed." % (MODEL, BAUD, LINK_KBS,
                                                   BUDGET_KBS))
    print("cells: queue_step messages per second of X + Y -> KB/s on the "
          "link (%d bytes each)" % WIRE_BYTES)
    print("%8s | %s" % ("toolhead", "  ".join(
        "%-18s" % ("stock (25 us)" if c == "stock" else "tolerance %s us" % c)
        for c in cols)))
    print("%8s | %s" % ("mm/s", "  ".join(
        "%-18s" % ("x budget" if c != "stock" else "") for c in cols)))
    for v in SPEEDS:
        g = "SET_KINEMATIC_POSITION X=25 Y=25 Z=10\nG90\nG4 P100\n%s" \
            "G1 X195 Y195 F%d\nM400\nG4 P3000\nM400\n" % (
                TABLES + "PHASE_CORRECTION_ENABLE FORCE=1\n", v * 60)
        gcode = os.path.join(work, "g.gcode")
        open(gcode, "w").write(g)
        cells, loads = [], []
        for name in cols:
            rate, kbs = measure(root, configs[name], gcode, work, us)
            cells.append("%5d -> %4.1f" % (rate, kbs))
            loads.append("%.2f" % (kbs / BUDGET_KBS) if name != "stock" else "")
        print("%8d | %s" % (v, "  ".join("%-18s" % c for c in cells)))
        print("%8s | %s" % ("", "  ".join("%-18s" % c for c in loads)))
    print("RESULT OK")
    shutil.rmtree(work, ignore_errors=True)


def measure(root, cfg, gcode, work, us):
    cmd = [sys.executable, os.path.join(root, "klippy", "klippy.py"),
           os.path.join(cfg, "printer.cfg")]
    for name, d in DICTS_ALL.items():
        arg = os.path.join(DICTS, d + ".dict")
        cmd += ["-d", arg if name == "mcu" else "%s=%s" % (name, arg)]
    cmd += ["-i", gcode, "-o", os.path.join(work, "out.debug")]
    run = subprocess.run(cmd, cwd=root, capture_output=True, timeout=300,
                        text=True)
    if run.returncode or "Invalid sequence" in run.stderr:
        sys.exit("budget run failed (%s, exit %d):\n%s" % (
            os.path.basename(cfg), run.returncode,
            (run.stdout + run.stderr)[-1500:]))
    r = subprocess.run(
        [sys.executable, "parsedump.py", os.path.join(DICTS, DICT),
         os.path.join(work, "out.debug")],
        cwd=os.path.join(root, "klippy"), capture_output=True, text=True)
    pin, msgs = {}, {}
    for line in r.stdout.splitlines():
        m = re.match(r"\s*(config_stepper|queue_step) (.*)", line)
        if not m:
            continue
        kv = dict(x.split("=") for x in m.group(2).split())
        if m.group(1) == "config_stepper":
            pin[kv["oid"]] = kv["step_pin"]
        else:
            msgs[pin.get(kv["oid"])] = msgs.get(pin.get(kv["oid"]), 0) + 1
    st = steps.steps(r.stdout)
    xy = {p: v for p, v in st.items() if p in ("PC2", "PB8")}
    # the move's duration: first to last step of the slower... longest
    # step span of the two motors, in seconds
    spans = [(v[-1][0] - v[0][0]) * us * 1e-6 for v in xy.values()
             if len(v) > 1]
    span = max(spans) if spans else 1.0
    n = sum(msgs.get(p, 0) for p in xy)
    return n / span, n * WIRE_BYTES / span / 1000.0


if __name__ == "__main__":
    main()
