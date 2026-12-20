#!/usr/bin/env python3
# install.sh against a fake K1: a Klipper tree with the chelper headers of
# the K1 series Klipper, a printer.cfg laid out like the real one, a stub in
# place of Klipper's Python that answers as a running Klipper would, and a
# fake of the service script.  Runs install.sh with /bin/sh, bash and (if
# installed) BusyBox sh, the shell of the printer -- with BusyBox's tools
# only and no gcc, as there, and with a C compiler, as on any other Linux.
# No printer, no Klipper, no network.
#
#   python tests/docker/k1_install.py            (in the test image)
#
# Checked, per shell:
#   a check before anything; an install: link, the section before Klipper's
#   SAVE_CONFIG block, a backup, one restart, Klipper up with the plugin,
#   the stamp; a second install: no restart; -u refused while a print runs;
#   --force; -u: printer.cfg as it was, byte for byte; a start that fails
#   with the plugin named: rolled back (twice: Klipper in error, Klipper
#   dead); a start that fails otherwise: the plugin stays; a Version header
#   the service script would replace: refused, then --force; --no-restart;
#   no numpy; no service script; --purge; a section written by hand.
import hashlib
import os
import shutil
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, "..", ".."))
K1 = os.environ.get("K1_SRC", "/src")       # the K1 series Klipper
PKG = "phase_correction"
HEADERS = ["itersolve.h", "trapq.h", "stepcompress.h", "list.h", "compiler.h"]
BEGIN = "# >>> phase_correction: added by its install.sh, removed by install.sh -u >>>"
END = "# <<< phase_correction <<<"
SAVE = "#*# <---------------------- SAVE_CONFIG ---------------------->"
LOADED = ("version 0.16.1-k1, enabled False, active {}, profile none, "
          "stuck {}, broken None")
NOT_LOADED = "not loaded (no phase_correction object)"

FIXTURE = """\
# K1-MAX
# Printer_size: 300x300x300
# Version: v1.0.29
[virtual_pins]
[include sensorless.cfg]

[printer]
kinematics: corexy
max_velocity: 350

[gcode_macro QMODE]
gcode:
  {% if printer.toolhead.position.x > 10 %}
  M84
  {% endif %}
  [looks like a section, is macro text]

[exclude_object]

""" + SAVE + """
#*# [bed_mesh default]
#*# points = 1, 2
"""

# Stands in for Klipper's Python: what install.sh asks a running Klipper
# (the files next to it) and its numpy check.
PY_STUB = """#!/bin/sh
if [ "$1" = "-c" ]; then
    [ -f "$(dirname "$0")/no_numpy" ] && exit 1
    echo 1.16.4
    exit 0
fi
cat > /dev/null                        # the program install.sh sends
cd "$(dirname "$0")"
case "$2" in
    STATE)    cat state ;;
    PRINTING) cat printing ;;
    PLUGIN)   cat plugin ;;
    ALL)      cat state printing plugin ;;
esac
"""

# Stands in for /etc/init.d/S55klipper_service: counts the restarts and
# does to the fake what a start does on the printer: a new "process", the
# log lines of that start, the answers of the Klipper that comes up.
SERVICE_STUB = """#!/bin/sh
d=$(dirname "$0")
[ "$1" = restart ] || exit 0
echo restart >> "$d/restarts"
[ -f "$d/pid" ] && kill "$(cat "$d/pid")" 2>/dev/null
: > "$PIDFILE"
if [ ! -f "$d/dead" ]; then
    sleep 98765 >/dev/null 2>&1 </dev/null &    # "the klippy process"
    echo $! > "$d/pid"
    echo $! > "$PIDFILE"
fi
rm -f "$d/dead"
cat "$d/next_start.log" >> "$LOG" 2>/dev/null
: > "$d/next_start.log"
if [ -d "$d/next" ]; then
    cp "$d"/next/* "$STUB_BIN/"
    rm -rf "$d/next"
fi
exit 0
"""

failed = []
passed = 0


def check(cond, what):
    global passed
    if cond:
        passed += 1
    else:
        print("    FAIL %s" % what)
        failed.append(what)


class Fake:
    """The printer: its files and what its Klipper answers."""

    def __init__(self, base):
        self.base = base
        self.root = os.path.join(base, "root")
        self.checkout = os.path.join(base, "checkout")
        klipper = self.klipper = os.path.join(self.root, "usr", "share",
                                              "klipper")
        self.pkg = os.path.join(self.checkout, PKG)
        self.config = os.path.join(self.root, "usr", "data", "printer_data",
                                   "config", "printer.cfg")
        self.log = os.path.join(self.root, "usr", "data", "printer_data",
                                "logs", "klippy.log")
        self.pidfile = os.path.join(self.root, "run", "klippy.pid")
        self.remote = os.path.join(self.root, "usr", "data",
                                   "k1-phase-correction")
        self.service = os.path.join(self.root, "S55klipper_service")
        self.bin = os.path.join(self.root, "bin")
        self.py = os.path.join(self.bin, "python")
        for d in (os.path.join(klipper, "klippy", "extras"),
                  os.path.join(klipper, "klippy", "chelper"),
                  os.path.join(klipper, "config", "K1_MAX_X"),
                  os.path.dirname(self.config), os.path.dirname(self.log),
                  os.path.dirname(self.pidfile), self.bin, self.pkg):
            os.makedirs(d)
        for h in HEADERS:
            shutil.copy(os.path.join(K1, "klippy", "chelper", h),
                        os.path.join(klipper, "klippy", "chelper", h))
        with open(os.path.join(klipper, "config", "K1_MAX_X", "printer.cfg"),
                  "w") as f:
            f.write("# K1-MAX\n# Version: v1.0.29\n[printer]\n")
        for name in ("install.sh", "README.md", "LICENSE"):
            shutil.copy(os.path.join(REPO, name), self.checkout)
        for name in os.listdir(os.path.join(REPO, PKG)):
            if name.endswith((".py", ".c")):
                shutil.copy(os.path.join(REPO, PKG, name), self.pkg)
        self.install = os.path.join(self.checkout, "install.sh")
        with open(self.py, "w") as f:
            f.write(PY_STUB)
        with open(self.service, "w") as f:
            f.write(SERVICE_STUB)
        os.chmod(self.py, 0o755)
        os.chmod(self.service, 0o755)
        with open(self.config, "w") as f:
            f.write(FIXTURE)
        with open(self.log, "w") as f:
            f.write("start\n")
        self.klippy_pid = None
        self.path = None                 # PATH for install.sh: None = this one

    def start_klippy(self):
        p = subprocess.Popen(["sleep", "987654"],
                             stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        self.klippy_pid = p.pid
        with open(self.pidfile, "w") as f:
            f.write("%d\n" % p.pid)

    def stop_klippy(self):
        if self.klippy_pid:
            try:
                os.kill(self.klippy_pid, 9)
            except OSError:
                pass
        try:
            with open(os.path.join(self.root, "pid")) as f:
                os.kill(int(f.read()), 9)
        except (OSError, ValueError):
            pass

    # what the running Klipper answers
    def answer(self, state="ready", job="standby", plugin=NOT_LOADED):
        for name, value in (("state", state), ("printing", job),
                            ("plugin", plugin)):
            with open(os.path.join(self.bin, name), "w") as f:
                f.write(value + "\n")

    # what the Klipper of the next start answers and logs
    def next_start(self, state, plugin=NOT_LOADED, lines="", dead=False):
        d = os.path.join(self.root, "next")
        shutil.rmtree(d, ignore_errors=True)
        os.makedirs(d)
        for name, value in (("state", state), ("plugin", plugin)):
            with open(os.path.join(d, name), "w") as f:
                f.write(value + "\n")
        with open(os.path.join(self.root, "next_start.log"), "w") as f:
            f.write(lines)
        if dead:
            with open(os.path.join(self.root, "dead"), "w") as f:
                f.write("1\n")

    def restarts(self):
        try:
            with open(os.path.join(self.root, "restarts")) as f:
                return len(f.read().split())
        except OSError:
            return 0

    def run(self, shell, *args, **kw):
        env = {"PATH": self.path or os.environ["PATH"],
               "HOME": self.base, "LANG": "C.UTF-8",
               "KLIPPER_PATH": self.klipper, "PY": self.py,
               "CONFIG": self.config, "LOG": self.log,
               "PIDFILE": self.pidfile, "SERVICE": self.service,
               "STUB_BIN": self.bin, "POLL": "0.01",
               "REMOTE_DIR": self.remote}
        env.update(kw.get("env") or {})
        cmd = list(shell) + [kw.get("script") or self.install] + list(args)
        r = subprocess.run(cmd, cwd=self.checkout, env=env,
                           capture_output=True, text=True, timeout=300)
        if r.stderr.strip():
            r.stdout += "\n[stderr]\n" + r.stderr
        return r

    def fingerprint(self):
        h = hashlib.sha256()
        with open(os.path.join(self.pkg, "phase_sk.c"), "rb") as f:
            h.update(f.read())
        for name in HEADERS:
            with open(os.path.join(self.klipper, "klippy", "chelper", name),
                      "rb") as f:
                h.update(f.read())
        return h.hexdigest()[:16]

    def helper(self):
        return os.path.join(self.pkg, "phase_sk-%s.so" % self.fingerprint())

    def link(self):
        return os.path.join(self.klipper, "klippy", "extras", PKG)

    def text(self):
        with open(self.config) as f:
            return f.read()

    def set_text(self, text):
        with open(self.config, "w") as f:
            f.write(text)


def backups(f):
    d = os.path.dirname(f.config)
    return sorted(n for n in os.listdir(d)
                  if n.startswith("printer.cfg.before-phase_correction."))


def remote_scenarios(f, shell, gcc):
    """What runs on the printer when it is driven from a computer: an install
    is the pushed copy of the plugin and of install.sh (PC_REMOTE=1); a
    check and an uninstall are a temporary copy of install.sh."""
    global passed
    name = " ".join(shell) + ", driven from a computer"
    print("  %s" % name)
    passed = 0
    pushed = os.path.join(f.remote, PKG)       # where --host pushes to
    transient = os.path.join(f.base, "transient")   # what --check and -u run
    os.makedirs(pushed)
    os.makedirs(os.path.join(transient, PKG))
    shutil.copy(f.install, f.remote)
    shutil.copy(f.install, transient)
    for d in (pushed, os.path.join(transient, PKG)):
        for n in os.listdir(f.pkg):
            shutil.copy(os.path.join(f.pkg, n), d)
    if not gcc:
        with open(os.path.join(pushed, "phase_sk-%s.so" % f.fingerprint()),
                  "w") as out:
            out.write("stub\n")               # as the computer built it
    remote = {"PC_REMOTE": "1"}
    pushed_sh = os.path.join(f.remote, "install.sh")
    temp_sh = os.path.join(transient, "install.sh")

    print("    a check from the computer, nothing installed")
    f.answer()
    r = f.run(shell, "--check", script=temp_sh, env=remote)
    check(r.returncode == 1 and "for this run only" in r.stdout
          and "not linked" in r.stdout and "another version" not in r.stdout,
          "check: runs as a temporary copy, not linked (exit 1)")

    print("    the install from the computer: the pushed copy")
    f.answer()
    f.next_start("ready", LOADED)
    r = f.run(shell, script=pushed_sh, env=remote)
    check(r.returncode == 0 and "Klipper is up with the plugin" in r.stdout
          and f.restarts() == 1, "install: Klipper up with the plugin")
    check(os.path.islink(f.link())
          and os.path.realpath(f.link()) == os.path.realpath(pushed)
          and "[phase_correction]" in f.text()
          and os.path.exists(os.path.join(pushed, ".started")),
          "install: link to the pushed copy, section, stamp")
    r = f.run(shell, script=pushed_sh, env=remote)
    check(r.returncode == 0 and "not restarted" in r.stdout
          and f.restarts() == 1, "install again: not restarted")

    print("    a check from the computer, installed")
    r = f.run(shell, "--check", script=temp_sh, env=remote)
    helper = ("builds the C helper at the first start" if gcc
              else "is on the printer")
    check(r.returncode == 0 and "[OK] nothing missing" in r.stdout
          and "the installed plugin is this version" in r.stdout
          and helper in r.stdout and "[OK] linked" in r.stdout,
          "check: nothing missing, this version, linked")
    with open(os.path.join(pushed, "__init__.py"), "a") as out:
        out.write("# a newer version on the computer\n")
    r = f.run(shell, "--check", script=temp_sh, env=remote)
    check("another version" in r.stdout, "check: a newer version on the computer")
    with open(os.path.join(pushed, "versions"), "w") as out:
        out.write("x\n")

    print("    an uninstall from the computer: a temporary copy")
    f.answer()
    f.next_start("ready")
    r = f.run(shell, "-u", "--purge", script=temp_sh, env=remote)
    check(r.returncode == 0 and "Klipper is up again without the plugin"
          in r.stdout and not os.path.lexists(f.link())
          and f.text() == FIXTURE and f.restarts() == 2,
          "-u --purge: link and section gone, one restart")
    check(not os.path.exists(f.remote), "-u --purge: the pushed copy removed")
    r = f.run(shell, "-u", script=temp_sh, env=remote)
    check(r.returncode == 0 and "nothing was installed" in r.stdout
          and f.restarts() == 2, "-u again: nothing to do")
    summary()


def scenarios(f, shell, gcc):
    """Everything, on a fresh printer."""
    global passed
    name = " ".join(shell) + ("" if gcc else ", BusyBox tools, no gcc")
    print("  %s" % name)
    passed = 0

    print("    a check before anything")
    f.answer()
    r = f.run(shell, "--check")
    check(r.returncode == 1 and "not linked" in r.stdout
          and "[CHECK] see above" in r.stdout, "check: not linked, exit 1")
    if gcc:
        check("builds the C helper at the first start" in r.stdout,
              "check: gcc builds the helper")
    else:
        check("no C helper for this Klipper and no gcc" in r.stdout,
              "check: no helper, no gcc")
        with open(f.helper(), "w") as out:
            out.write("stub\n")         # as install.sh --host pushes it
    r = f.run(shell, "--check")
    helper = ("builds the C helper at the first start" if gcc
              else "[OK] C helper")
    check(r.returncode == 1 and helper in r.stdout
          and "numpy 1.16.4" in r.stdout and "[OK] Klipper runs (ready)" in r.stdout
          and "print job: standby" in r.stdout, "check: helper, numpy, Klipper")

    print("    install")
    f.next_start("ready", LOADED)
    r = f.run(shell)
    check(r.returncode == 0, "install: exit 0")
    check("Klipper is up with the plugin: version 0.16.1-k1" in r.stdout,
          "install: Klipper up with the plugin")
    check(os.path.islink(f.link())
          and os.path.realpath(f.link()) == os.path.realpath(f.pkg),
          "install: the link")
    t = f.text()
    check(t.count("[phase_correction]") == 1
          and t.index(BEGIN) < t.index(SAVE) and t.index(END) < t.index(SAVE)
          and t.endswith("#*# points = 1, 2\n"), "install: section before SAVE_CONFIG")
    check(t.startswith(FIXTURE[: t.index(BEGIN) - 1]),
          "install: the rest of printer.cfg as it was")
    check(len(backups(f)) == 1
          and open(os.path.join(os.path.dirname(f.config),
                                backups(f)[0])).read() == FIXTURE,
          "install: one backup, the original")
    check(f.restarts() == 1, "install: one restart")
    check(os.path.exists(os.path.join(f.pkg, ".started")), "install: the stamp")
    check("PHASE_CORRECTION_CALIBRATE" in r.stdout, "install: next steps")

    print("    install again: nothing new")
    r = f.run(shell)
    check(r.returncode == 0 and "not restarted" in r.stdout
          and f.restarts() == 1 and len(backups(f)) == 1,
          "again: no restart, no backup")

    print("    -u while a print runs")
    f.answer(job="printing")
    r = f.run(shell, "-u")
    check(r.returncode == 3 and "a print job is printing" in r.stdout
          and f.restarts() == 1 and os.path.islink(f.link())
          and "[phase_correction]" in f.text(), "-u: refused (exit 3), nothing changed")
    f.next_start("ready")
    r = f.run(shell, "--force", "-u")
    check(r.returncode == 0 and "Klipper is up again without the plugin"
          in r.stdout, "-u --force: Klipper up without the plugin")
    check(not os.path.lexists(f.link()) and f.text() == FIXTURE,
          "-u: printer.cfg byte for byte as it was")
    check(f.restarts() == 2
          and not os.path.exists(os.path.join(f.pkg, ".started")),
          "-u: one restart, the stamp gone")
    r = f.run(shell, "-u")
    check(r.returncode == 0 and "nothing was installed" in r.stdout
          and f.restarts() == 2, "-u again: nothing to do")

    print("    a start that fails with the plugin named: rolled back")
    f.answer()
    f.next_start("error", lines="Printer is not ready\n"
                  "The config section [phase_correction] is not valid\n")
    r = f.run(shell)
    check(r.returncode == 1 and "ROLLBACK" in r.stdout
          and "the plugin is not installed" in r.stdout,
          "Klipper in error: rolled back, exit 1")
    check(not os.path.lexists(f.link()) and f.text() == FIXTURE
          and f.restarts() == 4, "Klipper in error: as it was, two restarts")

    print("    a start after which Klipper is gone: rolled back")
    f.next_start("startup", dead=True)
    r = f.run(shell)
    check(r.returncode == 1 and "ROLLBACK" in r.stdout
          and not os.path.lexists(f.link()) and f.text() == FIXTURE
          and f.restarts() == 6, "Klipper dead: rolled back, as it was")

    print("    a start that fails for another reason: the plugin stays")
    f.next_start("error", lines="MCU 'mcu': Timeout on connect\n")
    r = f.run(shell)
    check(r.returncode == 1 and "ROLLBACK" not in r.stdout
          and "does not name the plugin" in r.stdout
          and os.path.islink(f.link()) and f.restarts() == 7,
          "Klipper in error, not because of the plugin: stays, exit 1")
    r = f.run(shell, "-u", "--no-restart")
    check(r.returncode == 0 and "Klipper is up again" not in r.stdout
          and "--no-restart" in r.stdout and f.text() == FIXTURE
          and f.restarts() == 7, "-u --no-restart: no restart")

    print("    a Version header the service script would replace")
    f.set_text(FIXTURE.replace("v1.0.29", "v9.9.9"))
    f.answer()
    r = f.run(shell)
    check(r.returncode == 3 and "would replace printer.cfg" in r.stdout
          and f.restarts() == 7, "install: not restarted (exit 3)")
    f.next_start("ready", LOADED)
    r = f.run(shell, "--force")
    check(r.returncode == 0 and f.restarts() == 8, "install --force: restarted")
    check("v9.9.9" in f.text(), "install: the header as it was")

    print("    the service script is missing")
    f.set_text(FIXTURE)
    f.answer()
    r = f.run(shell, "-u", "--no-restart")
    r = f.run(shell, env={"SERVICE": os.path.join(f.root, "none")})
    check(r.returncode == 0 and "restart Klipper yourself" in r.stdout
          and f.restarts() == 8, "no service script: installed, restart yours")
    r = f.run(shell, "-u", env={"SERVICE": os.path.join(f.root, "none")})
    check(r.returncode == 0 and "restart Klipper yourself" in r.stdout
          and f.text() == FIXTURE, "no service script: -u")

    print("    no numpy, a section by hand, --purge")
    with open(os.path.join(f.bin, "no_numpy"), "w") as out:
        out.write("\n")
    r = f.run(shell, "--check")
    check(r.returncode == 1 and "[NOTE] no numpy" in r.stdout
          and "[ERROR] no numpy" not in r.stdout, "no numpy: a note")
    os.remove(os.path.join(f.bin, "no_numpy"))
    f.set_text(FIXTURE.replace(SAVE, "[phase_correction]\nsteppers: stepper_x\n\n"
                              + SAVE))
    r = f.run(shell, "--check")
    check("by hand" in r.stdout, "a section by hand: seen")
    f.answer()
    f.next_start("ready")
    r = f.run(shell, "-u", "--purge")
    live = [l for l in f.text().splitlines()
            if l.startswith("[phase_correction]")]
    check(r.returncode == 0 and "commented out" in r.stdout and not live
          and "\n#*# <---------------------- SAVE_CONFIG ---------------------->\n"
          in f.text() and "#*# points = 1, 2" in f.text()
          and "stays" in r.stdout,
          "-u: the section by hand commented out, SAVE_CONFIG intact; the checkout stays")
    check("\n\n#*# <---------------------- SAVE_CONFIG" in f.text(),
          "-u: the blank line before SAVE_CONFIG as it was")
    check("# phase_correction (switched off by install.sh -u): [phase_correction]"
          in f.text(), "-u: commented out, not deleted")
    check("[steppers]" not in f.text()
          and "# phase_correction (switched off by install.sh -u): steppers: stepper_x"
          in f.text(), "-u: the option of the section too")
    summary()


def summary():
    if passed:
        print("    %d checks ok" % passed)


def on_a_printer(scenarios_, shell, gcc, path=None):
    """scenarios_ on a fresh fake printer."""
    global passed
    total = 0
    with tempfile.TemporaryDirectory() as base:
        f = Fake(base)
        f.path = path
        f.start_klippy()
        try:
            scenarios_(f, shell, gcc)
            total += passed
        finally:
            f.stop_klippy()
    return total


def main():
    gcc = shutil.which("gcc") is not None
    busybox = shutil.which("busybox")
    total = 0
    for shell in (["/bin/sh"], ["bash"]):
        total += on_a_printer(scenarios, shell, gcc)
        total += on_a_printer(remote_scenarios, shell, gcc)
    if busybox:
        total += on_a_printer(scenarios, [busybox, "sh"], gcc)
        total += on_a_printer(remote_scenarios, [busybox, "sh"], gcc)
        # BusyBox's tools only and no compiler: the printer
        with tempfile.TemporaryDirectory() as base:
            bb = os.path.join(base, "bb")
            os.makedirs(bb)
            applets = subprocess.run([busybox, "--list"], check=True,
                                     capture_output=True,
                                     text=True).stdout.split()
            for a in applets:
                os.symlink(busybox, os.path.join(bb, a))
            total += on_a_printer(scenarios, [busybox, "sh"], False, bb)
            total += on_a_printer(remote_scenarios, [busybox, "sh"], False, bb)
    else:
        print("  (no busybox installed: the shell of the printer is not tested)")
    print("    %d checks in all" % total)
    print("RESULT %s (tests/docker/k1_install.py%s)"
          % ("OK" if not failed else "FAIL",
             "" if not failed else ": %d failed" % len(failed)))
    sys.exit(1 if failed else 0)


if __name__ == "__main__":
    main()
