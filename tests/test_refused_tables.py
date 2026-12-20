# What a calibration keeps when its end goes wrong: tables outside the limits
# (one motor only; audit of 11 Dec 2026).
#   python3 -m unittest tests/test_refused_tables.py
import cmath
import json
import os
import sys
import tempfile
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from _pc import load  # noqa: E402
import test_gaps as tg  # noqa: E402

try:
    import numpy as np
except ImportError:
    np = None
if np is not None:
    profiles, tables, calibrate = load("profiles", "tables", "calibrate")

HS, PERIOD, FP = tg.HS, tg.PERIOD, tg.FP
X, Y = "stepper_x", "stepper_y"
VS = [20.0, 40.0, 80.0, 120.0]
TURN = tg.TURN     # flagged between speeds 40 mm/s apart (test_gaps.py)


class Err(Exception):
    """gcmd.error = printer.command_error, as in Klipper."""


class Printer:
    command_error = Err
    down = False

    def is_shutdown(self):
        return self.down


class Gcmd(tg.Gcmd):
    error = Err


class Mo:
    """A measure.Motor as far as the calibration reads it."""
    period, chip_name, accel = PERIOD, "adxl345", 4000.0

    def __init__(self, name):
        self.name = self.label = name

    def measurable(self, h, v):
        return True


class Pc:
    def __init__(self, d, names):
        self.names, self.harmonics = list(names), list(HS)
        self.store = tables.TableStore(names, HS, error=Err)
        self.steppers = {n: tg.Stepper() for n in names}
        self.results_dir = d
        # its own directory: the reports can be unwritable without it
        self.profile_path = os.path.join(d, "cfg", "profile.json")
        self.idles, self.on_idle = 0, None
        # restore() of everything (the rollback), counted
        self.full_restores = 0
        real = self.store.restore

        def restore(snap):
            if len(snap) == len(self.names):
                self.full_restores += 1
            return real(snap)
        self.store.restore = restore
        self.profile_problems = {}
        self.enabled = self.forced = False
        self.run_warnings = []
        self.calibrating = None
        self.stop_request = False
        self.last_report = None
        self.saves, self.fatal_msgs = [], []

    def idle(self):
        self.idles += 1
        if self.on_idle:
            self.on_idle(self.idles)

    def check_profile(self):
        pass

    clear_recent = check_profile

    def set_progress(self, **k):
        pass

    def push_recent(self, item):
        pass

    def problem_text(self):
        return ""

    def fatal(self, msg):
        self.fatal_msgs.append(msg)

    def meta(self):
        return {"time": "2026-12-09 12:00:00"}

    def tables_ids(self):
        return {n: profiles.tables_id(self.store.tables[n], HS)
                for n in self.names}

    def save_profile(self, extra=None):
        data = profiles.build(self.names, HS, self.store.tables,
                              self.store.provenance, extra)
        # the previous one stays as profile.prev.json, as in the plugin
        profiles.backup_previous(self.profile_path, data)
        # the report a saved profile names must be there already
        for st in data["steppers"].values():
            if st.get("source"):
                assert os.path.exists(os.path.join(
                    self.results_dir, "calibration-%s.json"
                    % st["source"])), st["source"]
        profiles.write_atomic(self.profile_path, data)
        self.saves.append(data)
        return self.profile_path


def make(d, session, pc=None, names=(X, Y), gain=1.0, turn=TURN, **params):
    """A Calibration of both motors on the linear plant of test_gaps.py
    (the real run(): measure_motors, calibrate_motor, finish, the report
    writer); the motion (begin / end) is a spy, the setup is given."""
    cal = calibrate.Calibration.__new__(calibrate.Calibration)
    cal.pc = pc or Pc(d, [X, Y])
    cal.hs, cal.model, cal.session = list(HS), "table", session
    cal.gap_points = {}
    cal.gaps = True
    cal.gcmd, cal.printer = Gcmd(**params), Printer()
    cal.names = cal.leaders = list(names)
    cal.motors = {n: Mo(n) for n in names}
    cal.run_log, cal.accel_rates, cal.axes = [], {}, {}
    cal.center, cal.accel = (150.0, 150.0), 4000.0
    cal.lines, cal.moves = [], []
    cal.info = cal.lines.append
    for note in ("current_note", "mode_note", "driver_note", "axes_note"):
        setattr(cal, note, lambda: None)
    cal.begin = lambda: cal.moves.append("begin")
    cal.end = lambda: cal.moves.append("end")
    cal.plan = lambda m, v, cruise_s=None: (10.0, None)
    cal.check_ready = lambda: None
    rng = np.random.RandomState(3)
    err = {h: cmath.rect(0.004 + 0.006 * rng.random_sample(), 6.28 * rng.random_sample())
           for h in HS}
    # 6.0: test_gaps.RESP (only the 69 deg intervals are flagged)
    G = {h: 6.0 * cmath.rect(3000 + 2000 * rng.random_sample(),
                             6.28 * rng.random_sample()) for h in HS}

    def run_at(m, v, sgn, delta, cs, active, kind=None):
        cal.moves.append("run %s %g" % (m.name, v))
        out = {}
        for h in HS:
            e = gain * err[h] * cmath.rect(1.0, turn * v * sgn)
            out[h] = G[h] * (e + cs.get(h, 0j))
        return out, 1e-3
    cal.run_at = run_at
    return cal


def run(cal, speeds_by=None):
    """Calibration.run() with a given setup: the plans."""
    plans = {n: tg.plan_of((speeds_by or {}).get(n, VS))
             for n in cal.leaders}
    cal.prepare = lambda: plans
    cal.run()
    return plans


def read(pc, session):
    with open(os.path.join(pc.results_dir,
                           "calibration-%s.json" % session)) as f:
        return json.load(f)


@unittest.skipIf(np is None, "numpy needed")
class Base(unittest.TestCase):
    def setUp(self):
        self._tmp = tempfile.TemporaryDirectory()
        self.fresh()

    def fresh(self):
        """A new results directory (a test with several cases)."""
        self.d = tempfile.mkdtemp(dir=self._tmp.name)

    def tearDown(self):
        self._tmp.cleanup()

    def first(self, **kw):
        """Both motors calibrated at VS, no gap points: session s1."""
        if "names" in kw:
            kw["pc"] = Pc(self.d, list(kw["names"]))
        cal = make(self.d, "s1", **kw)
        cal.gaps = False
        run(cal)
        return cal.pc


@unittest.skipIf(np is None, "numpy needed")
class OutsideTheLimits(Base):
    def test_other_motor_and_report_survive(self):
        old = self.first()
        cal = make(self.d, "s2", old, gain=0.8)
        cal.gaps = False
        before = cal.pc.store.snapshot()
        real = cal.install

        def install(m, tables, saved):
            if m.name == Y:      # two speeds 0.01 mm/s apart
                tables = dict(tables)
                tables[(1, 1)] = [(20.0, 0.001, 0.0), (20.01, 0.02, 0.0)]
            return real(m, tables, saved)
        cal.install = install
        run(cal)
        after = cal.pc.store.snapshot()
        self.assertNotEqual(after[X], before[X])
        self.assertEqual(after[Y], before[Y])
        self.assertEqual(after[X][1]["source"], "s2")
        self.assertTrue(read(cal.pc, "s2"))
        text = "\n".join(cal.lines)
        self.assertIn("changes too fast with speed", text)
        self.assertNotIn("no usable point", text)

    def test_other_errors_still_roll_back(self):
        old = self.first()
        cal = make(self.d, "s2", old, gain=0.8)
        cal.gaps = False
        before = cal.pc.store.snapshot()

        def install(m, tables, saved):
            raise Err("something else")
        cal.install = install
        with self.assertRaises(Err):
            run(cal)
        self.assertEqual(cal.pc.store.snapshot(), before)


if __name__ == "__main__":
    unittest.main()
