"""Every K1 printer config loads with the plugin and runs a few moves.

Runs inside the test image (tests/k1.sh): for each config/K1*/printer.cfg
of the K1 series Klipper (K1, K1 Max, K1C, K1 SE, both board revisions),
with [phase_correction] appended, a short G-code program goes through
Klipper in batch mode: reporting, X/Y homing (sensorless), moves, the
plugin's STATUS.  Fails when klippy does not exit 0, logs an error or a
step generation error, or the plugin did not load.
"""
import os
import re
import shutil
import subprocess
import sys
import tempfile

PC, SRC = "/pc", "/src"
DICTS = os.environ.get("DICTS", "/tmp/k1-dicts")
DICT = {"mcu": os.environ.get("K1_MCU", "K1_mcu0_110_G32"),
        "nozzle_mcu": os.environ.get("K1_NOZ", "K1_noz0_110_G30"),
        "leveling_mcu": os.environ.get("K1_BED", "K1_bed0_110_G21"),
        "rpi": "linuxprocess"}
PLUGIN = """
[phase_correction]
steppers: stepper_x, stepper_y
profile: %(w)s/plug_profile.json
results_dir: %(w)s
"""
GCODE = """M115
G28 X Y
PHASE_CORRECTION_STATUS
G1 X50 Y50 F3000
G1 X110 Y110 F9000
M104 S0
M84
"""
BAD = re.compile(r"^\[(ERROR)\]|Traceback|Invalid sequence|Internal error",
                 re.M)


def main():
    work = tempfile.mkdtemp(prefix="k1-smoke-")
    root = os.path.join(work, "klipper")
    shutil.copytree(os.path.join(SRC, "klippy"), os.path.join(root, "klippy"),
                    ignore=shutil.ignore_patterns("__pycache__"))
    # A checkout carries the MIPS c_helper.so: klippy must build its own
    # here.  The copy in the image has none (klipper/Dockerfile).
    try:
        os.remove(os.path.join(root, "klippy", "chelper", "c_helper.so"))
    except OSError:
        pass
    r = subprocess.run([sys.executable, "klippy/chelper/__init__.py"],
                       cwd=root, capture_output=True, text=True)
    if r.returncode:
        sys.exit("klippy C helper build failed:\n" + r.stderr[-1500:])
    shutil.copytree(
        os.path.join(PC, "phase_correction"),
        os.path.join(root, "klippy", "extras", "phase_correction"),
        ignore=shutil.ignore_patterns("__pycache__", "phase_sk-*.so*"))
    gcode = os.path.join(work, "smoke.gcode")
    open(gcode, "w").write(GCODE)
    failed = []
    models = sorted(d for d in os.listdir(os.path.join(SRC, "config"))
                    if d.startswith("K1"))
    for model in models:
        cfg = os.path.join(work, "cfg")
        if os.path.exists(cfg):
            shutil.rmtree(cfg)
        shutil.copytree(os.path.join(SRC, "config", model), cfg)
        with open(os.path.join(cfg, "printer.cfg"), "a") as f:
            f.write(PLUGIN % {"w": os.path.join(work, model)})
            os.makedirs(os.path.join(work, model), exist_ok=True)
        cmd = [sys.executable, os.path.join(root, "klippy", "klippy.py"),
               os.path.join(cfg, "printer.cfg")]
        for name, d in DICT.items():
            arg = os.path.join(DICTS, d + ".dict")
            cmd += ["-d", arg if name == "mcu" else "%s=%s" % (name, arg)]
        serial = os.path.join(work, model + ".debug")
        cmd += ["-i", gcode, "-o", serial]
        try:
            r = subprocess.run(cmd, cwd=root, capture_output=True,
                               text=True, timeout=300)
        except subprocess.TimeoutExpired:
            print("FAIL %s: klippy did not end" % model)
            failed.append(model)
            continue
        log = r.stdout + r.stderr     # klippy logs to stderr
        bad = BAD.search(log)
        loaded = "phase correction" in log and "link guard" in log
        if r.returncode or bad or not loaded:
            print("FAIL %s: exit %d, plugin %s" % (
                model, r.returncode, "loaded" if loaded else "NOT loaded"))
            if bad:
                i = bad.start()
                print("   " + log[i:i + 600].replace("\n", "\n   "))
            failed.append(model)
        else:
            print("ok   %s" % model)
    shutil.rmtree(work, ignore_errors=True)
    print("RESULT", "FAIL" if failed else "OK")
    sys.exit(1 if failed else 0)


main()
