# Step-timing phase correction for the Creality K1 series Klipper
# (K1 edition of klipper-phase-correction, inspired by Prusa's phase
# stepping)
#
# Each configured motor's electrical angle theta is shifted by
#   shift(theta, v) = sum_h mag_h,dir(v) * sin(h*theta + pha_h,dir(v))  [rad]
# realised as a motor position shift of shift/k mm (k = 2*pi / electrical
# period) applied after kinematics and input shaping (STEP timing
# modulation).  theta runs with motor position in the direction set by
# dir_inverted, which is part of the calibration fingerprint.  Tables are
# per stepper / direction / harmonic, polar, linear in motor speed |v|
# (mm/s), holding end values.
#
# The K1 series Klipper is not modified: a wrapper stepper_kinematics
# (phase_sk.c) becomes each corrected stepper's own kinematics object,
# forwards to the inner one and is brought in line with the wanted state
# before every step generation (stepper.py, a step generator that runs
# first).  The electrical angle comes from the firmware's own TMC phase
# tracking (tmc.get_phase_offset()).
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import importlib.util
import logging
import math
import os
import time

from . import accel, core, linkguard, models, profiles, speeds, tables
from .plain import plain
from .webhook import safe_webhook
from .profiles import NSPD, MAX_TOTAL_MAG, ProfileError
from .stepper import (MAXH, STOCK_MAX_ERROR, TMC_DRIVERS, CorrectedStepper,
                      merge_motor_notes)

VERSION = "0.16.1-k1"


# a profile that does not match the drivers at startup is checked again
# for this long (startup macros that set driver fields)
AUTO_SETTLE_S = 20.0
AUTO_SAY_S = 60.0       # a print without its correction: say so after this
WATCH_S = 5.0           # driver setup check while standing still
# K1: Qmode / Qmode_exit change the chopper mode and the current of X/Y
# while a print runs.  A difference seen in a print counts only when it
# stays this long (a macro may set a field for a moment)
WATCH_BUSY_S = 10.0


class PhaseCorrection:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.reactor = self.printer.get_reactor()
        self.names = [n.strip() for n in
                      config.get("steppers", "stepper_x, stepper_y").split(",")
                      if n.strip()]
        if not self.names or len(set(self.names)) != len(self.names):
            raise config.error("phase_correction: steppers must be a list of "
                               "distinct stepper names")
        try:
            self.harmonics = [int(h) for h in
                              config.get("harmonics", "1, 2, 4").split(",")
                              if h.strip()]
        except ValueError:
            raise config.error("phase_correction: harmonics must be integers")
        if not 1 <= len(self.harmonics) <= MAXH or any(
                h < 1 or h > 16 for h in self.harmonics) or \
                len(set(self.harmonics)) != len(self.harmonics):
            raise config.error("phase_correction: harmonics: up to %d distinct "
                               "values 1..16" % MAXH)
        self.speed_min = config.getfloat("speed_min", None, minval=0.0)
        self.speed_full = config.getfloat("speed_full", None, minval=0.0)
        self.fade_start = config.getfloat("fade_start", None, minval=0.0)
        self.fade_end = config.getfloat("fade_end", None, minval=0.0)
        self.blend_band = config.getfloat("blend_band", None, minval=0.0)
        if self.speed_min is not None and self.speed_full is not None and \
                self.speed_full <= self.speed_min:
            raise config.error("phase_correction: speed_full must be above "
                               "speed_min")
        if (self.fade_start is None) != (self.fade_end is None):
            raise config.error("phase_correction: set both fade_start and "
                               "fade_end (or neither)")
        if self.fade_start is not None and not (
                self.fade_end > self.fade_start
                or self.fade_start == self.fade_end == 0.0):
            raise config.error("phase_correction: fade_end must be above "
                               "fade_start (both 0 disables the fade-out)")
        # 4 us (the full plugin: 2 us).  The K1 talks to its MCUs over
        # 230400 baud UART (about 17.6 KB/s budgeted): with a typical
        # correction the step data of X and Y reaches that budget at about
        # 150 mm/s toolhead speed with 2 us, at about 300 mm/s with 4 us
        # (measured in batch mode: tests/k1.sh budget).  4 us keeps about
        # 90 % of the correction; faster than that the link guard coarsens
        # the compression while printing.
        self.compression_error = config.getfloat(
            "compression_error", 0.000004, minval=0.0000005,
            maxval=STOCK_MAX_ERROR)
        # the link guard raises the tolerance up to this when an MCU's link
        # cannot carry the corrected step stream (linkguard.py)
        self.max_compression_error = STOCK_MAX_ERROR
        try:
            self.link_budget = linkguard.parse_budget(
                config.get("link_budget", "auto"))
        except ValueError as e:
            raise config.error("phase_correction: %s" % e)
        self.link_guard_on = config.getboolean("link_guard", True)
        self.guard = None
        self.guard_failed = None
        self._measuring = False       # inside _measure (link guard holds)
        self.auto_enable = config.getboolean("auto_enable", True)
        # default next to printer.cfg, so multiple instances stay separate
        cfg_dir = os.path.dirname(os.path.abspath(os.path.expanduser(
            self.printer.get_start_args().get(
                "config_file", "~/printer_data/config/printer.cfg"))))
        self.results_dir = os.path.expanduser(config.get(
            "results_dir", os.path.join(cfg_dir, "phase_correction")))
        self.profile_path = os.path.expanduser(config.get(
            "profile", os.path.join(self.results_dir, "profile.json")))
        self.debug = config.getboolean("debug", False)

        def floats(name, count=None):
            v = config.get(name, None)
            if v is None:
                return None
            try:
                vals = [float(x) for x in v.split(",") if x.strip()]
            except ValueError:
                raise config.error("phase_correction: %s must be numbers"
                                   % name)
            if count is not None and len(vals) != count:
                raise config.error("phase_correction: %s needs %d values"
                                   % (name, count))
            return vals

        def speed_list(name):
            v = floats(name)
            if v is None:
                return None
            try:
                return _check_speeds(name, v)
            except ValueError as e:
                raise config.error("phase_correction: %s" % e)
        # measurement settings, read once by each measurement (measure.Runner)
        self.cal_cfg = {
            "speeds": speed_list("calibration_speeds"),
            "verify_speeds": speed_list("verify_speeds"),
            "center": floats("calibration_center", 2),
            "z_height": config.getfloat("calibration_z_height", None),
            # toolhead mm/s; a motor is measured alone, so it turns at
            # 1/sqrt(2) of this: 450 reaches 318 mm/s motor speed.  (The
            # full plugin's 250 stops at 177 mm/s motor speed, below the
            # K1's wall speeds.)  The step data of one corrected motor at
            # 318 mm/s is about 12 KB/s with 4 us.
            "max_speed": config.getfloat("calibration_max_speed", 450.0,
                                         above=10.0),
            "accel": config.getfloat("calibration_accel", 4000.0, above=0.0),
            "travel_speed": config.getfloat("calibration_travel_speed",
                                            150.0, above=0.0),
            "margin": config.getfloat("calibration_margin", 10.0, minval=0.0),
            "model": config.getchoice("calibration_model",
                                      {m: m for m in models.MODELS}, "table")}
        self.accel_chip = config.get("accel_chip", None)
        # per motor, e.g. accel_chip_stepper_y: adxl345 bed (bed slinger)
        self.motor_accel_chips = {}
        for n in self.names:
            for key in ("accel_chip_" + n.replace(" ", "_"),
                        "accel_chip_" + n):
                if config.get(key, None):
                    self.motor_accel_chips[n] = config.get(key)
                    break

        self.kinematics_name = config.getsection("printer").get(
            "kinematics", None, note_valid=False)
        self.enabled = False          # user state
        self.user_choice = None       # last ENABLE/DISABLE (auto-enable
                                      # never overrides it)
        self.forced = False           # ENABLE FORCE=1: ignore fingerprints
        self._watching = False
        self._busy_since = None       # a print's driver difference: seen since
        self._auto_done = False       # auto-enable: decided
        self._auto_print_t = None     # ... a print runs without it since
        self._auto_why = None         # ... what speaks against it (text)
        self.broken = None            # set when the plugin must stay off
        self.calibrating = None       # stepper calibrated (probes attached)
        self.step_history = "last-edge"
        self.toolhead = None
        self.steppers = {}
        # the live tables and their provenance (tables.py)
        self.store = tables.TableStore(self.names, self.harmonics,
                                       self.printer.command_error)
        self.store.push = self._push
        self.profile = None           # last loaded/saved profile dict
        self.profile_error = None     # why the profile could not be loaded
        self.profile_problems = {}    # name -> list of fingerprint diffs
        self.driver_diffs = {}        # name -> the diffs (last full check)
        # live progress for Moonraker clients; replaced, never mutated, so
        # that klippy's status diffing sees every change
        self.progress = None
        self.recent = []
        self.last_report = None
        # stop request (API phase_correction/stop): the running measurement
        # ends before its next point
        self.stop_request = False
        self.last_run = None          # outcome of the last measurement
        self.run_warnings = []        # notes of the running measurement
        self._ids = {}                # stepper -> tables_id (cache)
        self._scan_delay = 0.0        # scan time asked of the toolhead
        self._accel_chips = []        # filled at connect
        self.has_numpy = importlib.util.find_spec("numpy") is not None
        self.printer.register_event_handler("klippy:connect", self._connect)
        self.printer.register_event_handler("klippy:ready", self._ready)
        self.printer.register_event_handler("stepper:sync_mcu_position",
                                            self._sync_mcu_position)
        self.homing_moves = 0
        # a whole rail homing (home_rails_begin..end): the retract between
        # the homing moves is an ordinary move
        self.homing_rails = False
        for ev, cb in (("homing:home_rails_begin", self._home_rails_begin),
                       ("homing:homing_move_begin", self._homing_move_begin),
                       ("homing:homing_move_end", self._homing_move_end),
                       ("homing:home_rails_end", self._home_rails_end),
                       ("gcode:command_error", self._homing_reset)):
            self.printer.register_event_handler(ev, cb)
        gcode = self.printer.lookup_object("gcode")
        cmds = ["STATUS", "ENABLE", "DISABLE", "CALIBRATE", "VERIFY", "LOAD",
                "SAVE", "RESTORE", "STOP"]
        if self.debug:
            # tests: change the live state without calibration
            cmds += ["SET", "TABLE", "REF"]
        for cmd in cmds:
            gcode.register_command("PHASE_CORRECTION_" + cmd,
                                   getattr(self, "cmd_" + cmd),
                                   desc=getattr(self, "cmd_%s_help" % cmd))
        # the G-code queue is busy while a measurement runs: its stop
        # request comes over the API (Moonraker: POST
        # /printer/phase_correction/stop)
        webhooks = self.printer.lookup_object("webhooks")
        webhooks.register_endpoint(
            "phase_correction/stop",
            safe_webhook(self.printer, self._handle_stop))

    # accelerometers --------------------------------------------------------
    def _find_accel_chips(self):
        return sorted(name for name, _ in self.printer.lookup_objects()
                      if accel.is_chip(name))

    def accel_for(self, name, axis, first=()):
        """(chip, source) that measures this motor; first: command
        parameters [(value, source)] that come before the config."""
        rt = self.printer.lookup_object("resonance_tester", None)
        return accel.pick(name, axis, list(first) + [
            (self.motor_accel_chips.get(name),
             "accel_chip_%s (printer.cfg)" % name),
            (self.accel_chip, "accel_chip (printer.cfg)")],
            list(getattr(rt, "accel_chip_names", []) or []),
            self._accel_chips)

    def accel_status(self):
        """{stepper: {"chip", "source"}}: what a measurement would use now
        (axis from the kinematics; without numpy a guess)."""
        out = {}
        for n in self.names:
            axis = "xy" if "corexy" in str(self.kinematics_name) \
                else (n[-1:] if n[-1:] in "xy" else "x")
            chip, source = self.accel_for(n, axis)
            out[n] = {"chip": chip, "source": source,
                      "found": chip in self._accel_chips}
        return out

    # setup -----------------------------------------------------------------
    def _fw_version(self):
        try:
            return self.printer.get_start_args().get(
                "software_version") or "version unknown"
        except Exception:
            return "version unknown"

    def _connect(self):
        self.toolhead = self.printer.lookup_object("toolhead")
        # the reports' directory from the first start
        try:
            os.makedirs(self.results_dir, exist_ok=True)
        except OSError:
            logging.exception("phase_correction: %s", self.results_dir)
        self._accel_chips = self._find_accel_chips()
        kin = {s.get_name(): s
               for s in self.toolhead.get_kinematics().get_steppers()}
        # firmware compatibility first, before any stepper is wrapped
        try:
            ffi, flib, plib = core.get_ffi()
        except RuntimeError as e:
            raise self.printer.config_error("phase_correction: %s" % e)
        for n in self.names:
            if n not in kin:
                raise self.printer.config_error(
                    "phase_correction: unknown stepper %s" % n)
            if not hasattr(kin[n], "_stepqueue"):
                raise self.printer.config_error(
                    "phase_correction: unsupported firmware (stepper %s has "
                    "no step queue; %s) - needs the K1 series Klipper"
                    % (n, self._fw_version()))
            tmc = None
            for drv in TMC_DRIVERS:
                tmc = self.printer.lookup_object("%s %s" % (drv, n), None)
                if tmc is not None:
                    break
            if tmc is None:   # any other driver module with phase tracking
                for oname, obj in self.printer.lookup_objects():
                    if oname.endswith(" " + n) and hasattr(
                            obj, "get_phase_offset"):
                        tmc = obj
                        break
            if tmc is None or not hasattr(tmc, "get_phase_offset") or \
                    not hasattr(tmc, "mcu_tmc"):
                raise self.printer.config_error(
                    "phase_correction: %s needs a Trinamic driver with "
                    "register access (SPI or UART)" % n)
            self.steppers[n] = CorrectedStepper(self, n, kin[n], tmc)
        lim = ffi.new("int[2]")
        plib.phase_sk_limits(lim, lim + 1)
        if (lim[0], lim[1]) != (MAXH, NSPD):
            raise self.printer.config_error(
                "phase_correction: C helper limits %d/%d differ from the "
                "Python side %d/%d (stale build?)"
                % (lim[0], lim[1], MAXH, NSPD))
        for n, st in self.steppers.items():
            vmin, vfull = st.speed_params()[:2]
            if vfull <= vmin:
                raise self.printer.config_error(
                    "phase_correction: %s: speed_full (%.2f) must be above "
                    "speed_min (%.2f)" % (n, vfull, vmin))
        # before the steppers' own step generators, in every step generation
        self.toolhead.step_generators.insert(0, self._reconcile)
        if self.link_guard_on:
            try:
                self.guard = linkguard.LinkGuard(self, self.link_budget)
                self.guard.setup()
            except Exception:
                # the guard must never stop klippy from starting
                logging.exception("phase_correction: link guard setup")
                self.guard = None
                self.guard_failed = "setup error (klippy.log)"
            for name, g in (self.guard.guards.items() if self.guard
                            else ()):
                logging.info("phase_correction: link guard on '%s' (%s, "
                             "MCU %s): budget %s, tolerance %.1f..%.1f us",
                             name, g.kind, ", ".join(g.mcus),
                             "%.1f KB/s" % (g.budget / 1000.0) if g.budget
                             else "none (backlog only)" if g.use_backlog
                             else "none (file output)",
                             g.base * 1e6, g.max * 1e6)
        # a bad or missing profile must never stop klippy from starting
        try:
            self._load_profile(missing_ok=True)
        except ProfileError as e:
            self.profile_error = str(e)
            logging.error("phase_correction: profile not loaded: %s", e)

    def _ready(self):
        self.auto_deadline = self.reactor.monotonic() + AUTO_SETTLE_S
        self.reactor.register_timer(self._auto_enable,
                                    self.reactor.monotonic() + 1.5)

    def homing_muted(self):
        """Correction muted: a homing / probing move or a rail homing."""
        return bool(self.homing_moves or self.homing_rails)

    def _flush_before_mute(self):
        if not self.homing_muted() and any(
                st.attached for st in self.steppers.values()):
            # generate everything queued so far with the correction: the
            # step generation then stands at the end of the last move
            # (speed 0, shift 0), where muting changes nothing
            self.toolhead.flush_step_generation()

    def _home_rails_begin(self, *args):
        self._flush_before_mute()
        self.homing_rails = True

    def _homing_move_begin(self, hmove):
        self._flush_before_mute()
        self.homing_moves += 1

    def _homing_move_end(self, hmove):
        self.homing_moves = max(0, self.homing_moves - 1)

    def _home_rails_end(self, *args):
        # the homing gave the motors their angle references (after a power
        # cycle the first ones)
        try:
            if self.store.has() and not self.broken:
                self._check_and_report(drivers=False)
        except Exception:
            logging.exception("phase_correction: check after homing")
        self._auto_enable_busy(self.reactor.monotonic(), homed=True)
        self._homing_reset()

    def _homing_reset(self, *args):
        # home_rails_end and every command error (a failed homing)
        self.homing_moves = 0
        self.homing_rails = False

    def _sync_mcu_position(self, stepper):
        st = self.steppers.get(stepper.get_name())
        if st is not None:
            st.measure_fine()

    def measure_fine_all(self):
        """Call at a flushed standstill."""
        for st in self.steppers.values():
            st.measure_fine()

    def _respond(self, msg):
        self.printer.lookup_object("gcode").respond_info(msg)

    # auto-enable -----------------------------------------------------------
    def _auto_enable(self, eventtime):
        """Enable from the saved profile once, at a standstill, unless the
        user already switched phase correction on or off."""
        if self.user_choice is not None or self._auto_done:
            self._start_watch()
            return self.reactor.NEVER
        try:
            if not self.at_standstill(eventtime) or self.gcode_busy():
                # something is moving, or a startup macro runs (it may set
                # a driver for a while): try later.  Unless a print started
                # right after the restart: no quiet moment until its end
                if not self._auto_enable_busy(eventtime):
                    self._auto_say_waiting(eventtime)
                # a lasting difference: no need to look twice a second
                return eventtime + (WATCH_S if self._auto_print_t == "said"
                                    else 0.5)
            if self.profile_error:
                msg = ("phase_correction: WARNING: profile not loaded (%s) "
                       "- correction off, the printer works normally "
                       "without it. Fix or delete the file, or recalibrate."
                       % self.profile_error)
                logging.warning(msg)
                self._respond(msg)
                # a LOAD of a repaired profile is watched like any other
                self._auto_done = True
                self._start_watch()
                return self.reactor.NEVER
            if self.printer.get_start_args().get("debugoutput") is None:
                self.measure_fine_all()
                # the MSCNT reads let other code run (a print may have
                # started): switch only at a standstill, no yield from here
                if not self.at_standstill(self.reactor.monotonic()):
                    return self.reactor.monotonic() + 0.5
                if self.user_choice is not None:
                    # switched by hand while the reads yielded
                    self._start_watch()
                    return self.reactor.NEVER
            self.check_profile()
            if self.profile_problems and eventtime < self.auto_deadline:
                # a startup [delayed_gcode] may still be setting the
                # drivers (SET_TMC_FIELD): look again a bit later
                return eventtime + 2.0
            if self.auto_enable and self.store.has():
                self.enabled = True
                logging.info("phase_correction: enabled from %s",
                             self.profile_path)
            if self.profile_problems:
                off = [n for n in self.names
                       if self.store.has(n) and not self.admitted(n)]
                msg = ("phase_correction: WARNING: correction off for %s - "
                       "profile does not match the current driver setup "
                       "(%s). The printer works normally without it. Set "
                       "the setting back, or recalibrate: "
                       "PHASE_CORRECTION_CALIBRATE." % (
                           ", ".join(off), self.problem_text()))
                logging.warning(msg)
                self._respond(msg)
            drv = self.driver_note_text()
            if drv:
                msg = "phase_correction: advice: %s" % drv
                logging.info(msg)
                self._respond(msg)
            info = self.driver_note_text(infos=True)
            if info:
                logging.info("phase_correction: driver info: %s", info)
            if not self.store.has() and not self.broken:
                self._respond("phase_correction: not calibrated yet. Home "
                              "all axes, then PHASE_CORRECTION_CALIBRATE "
                              "measures the motors (about 12 min for X and "
                              "Y; the bed must be clear).")
        except Exception:
            logging.exception("phase_correction: auto enable failed")
        self._auto_done = True
        self._start_watch()
        return self.reactor.NEVER

    def _auto_enable_busy(self, eventtime, homed=False):
        """The auto-enable of a printer that got work right after the
        restart (G28, a print): at the end of a homing or any time after
        it, also while moving (the shift then fades in, stepper.reconcile).
        A command runs, so a driver may be at a setting of the moment (a
        homing current): only a setup that matches for every motor counts,
        anything else is looked at again later.  No MSCNT read here (it
        yields, the command would move on): the homing has just measured
        the angles.  True if switched on."""
        if self.user_choice is not None or self._auto_done \
                or not self.auto_enable or self.broken \
                or self.profile_error or not self.store.has():
            return False
        if self.calibrating is not None or self.progress is not None \
                or self._measuring:
            # a measurement puts the state it started with back at its end
            return False
        try:
            if not homed and self.homing_muted():
                return False
            if not any(st.last_read is not None and st.reference() is not None
                       for n, st in self.steppers.items()
                       if self.store.has(n)):
                return False
            before = (self.profile_problems, dict(self.driver_diffs))
            self.check_profile()
            if self.profile_problems:
                # no verdict: perhaps a setting of the moment
                self._auto_why = self.problem_text()
                (self.profile_problems, self.driver_diffs) = before
                return False
            self.enabled = self._auto_done = True
        except Exception:
            logging.exception("phase_correction: auto enable while busy")
            return False
        logging.info("phase_correction: enabled from %s (%s)",
                     self.profile_path,
                     "after homing" if homed else "while busy")
        if self._auto_print_t == "said":
            self._respond("phase_correction: correction is on now")
        return True

    def _auto_say_waiting(self, eventtime):
        """A print runs without its correction: say so, once."""
        if self._auto_print_t == "said" or not self.auto_enable \
                or self.broken or not self.store.has():
            return
        if not self.is_printing():
            self._auto_print_t = None
            return
        if self._auto_print_t is None:
            self._auto_print_t = eventtime
        if eventtime - self._auto_print_t < AUTO_SAY_S:
            return
        self._auto_print_t = "said"
        why = self._auto_why
        if self.profile_error:
            why = "profile not loaded: %s" % self.profile_error
        msg = ("phase_correction: info: this print runs without the "
               "correction so far (%s). It switches on by itself once the "
               "checks pass." % (why or "no homing since the restart"))
        logging.warning(msg)
        self._respond(msg)

    def at_standstill(self, eventtime):
        """Nothing queued or moving and no print running or paused: the
        moment the correction may be attached or detached without a jump
        (a flush then starts every motor from rest)."""
        if self.is_printing() or self.homing_muted() or \
                self.progress is not None or self.calibrating is not None:
            return False
        print_time, est_print_time, lookahead_empty = \
            self.toolhead.check_busy(eventtime)
        return lookahead_empty and est_print_time >= print_time

    def _start_watch(self):
        if not self._watching:
            self._watching = True
            self.reactor.register_timer(self._watch,
                                        self.reactor.monotonic() + WATCH_S)

    def _watch(self, eventtime):
        """A driver change after startup (SET_TMC_CURRENT, SET_TMC_FIELD, a
        macro) makes the tables wrong for that motor.  While the printer
        stands still the correction is switched off for the motor (or on
        again when the setup matches again) and the status tells the
        truth."""
        try:
            if self.broken:
                return self.reactor.NEVER
            if not self.store.has() or self.gcode_busy():
                return eventtime + WATCH_S
            if not self.at_standstill(eventtime):
                self._watch_print(eventtime)
                return eventtime + WATCH_S
            self._busy_since = None
            self._check_and_report()
        except Exception:
            logging.exception("phase_correction: profile watch failed")
        return eventtime + WATCH_S

    def _watch_print(self, eventtime):
        """K1: Qmode puts X/Y into stealthChop at 1.0 A during a print and
        Qmode_exit back into spreadCycle at the configured current.  A
        difference that stays for WATCH_BUSY_S counts: the correction then
        goes off for that motor by fading out with the next step
        generations (no pause), and comes back the same way when the setup
        matches again.  A field a macro sets for a moment does not count."""
        if not self.enabled or not self.is_printing():
            return
        before = self.profile_problems
        self.check_profile()
        if not self.profile_problems:
            self._busy_since = None
            if before:
                self._check_and_report()
            return
        if self._busy_since is None:
            self._busy_since = eventtime
            self.profile_problems = before
            return
        if eventtime - self._busy_since < WATCH_BUSY_S:
            self.profile_problems = before
            return
        self._check_and_report()

    def gcode_busy(self):
        """A G-code command is running (the G-code mutex is held, as
        idle_timeout checks it): a macro may change a driver setting for a
        while and back; only settings that stay after the command count."""
        try:
            return self.printer.lookup_object("gcode").get_mutex().test()
        except Exception:
            return False

    def _check_and_report(self, drivers=True):
        """check_profile() and say what changed (no yield)."""
        before = dict(self.profile_problems)
        self.check_profile(drivers)   # no yield: still at the standstill
        if self.profile_problems != before and self.enabled:
            gone = sorted(set(self.profile_problems) - set(before))
            back = sorted(set(before) - set(self.profile_problems))
            parts = []
            if gone:
                parts.append("correction off for %s (%s)" % (
                    ", ".join(gone), "; ".join(
                        ", ".join(self.profile_problems[n]) for n in gone)))
            if back:
                parts.append("setup matches the profile again for %s"
                             % ", ".join(back))
            if parts:
                # a motor switched off: WARNING with the way back
                msg = ("phase_correction: %sdriver setup changed - %s%s" % (
                    "WARNING: " if gone else "", "; ".join(parts),
                    ". The printer works normally without it. Set the "
                    "setting back, or recalibrate." if gone else ""))
                logging.warning(msg)
                self._respond(msg)

    # reconcile -------------------------------------------------------------
    def admitted(self, name):
        """May this stepper's saved tables drive the motor?"""
        return self.store.has(name) and (
            self.forced or name not in self.profile_problems)

    def is_active(self, name):
        if self.broken:
            return False
        if name == self.calibrating:
            return True     # identification probes of the motor under test
        return self.enabled and self.admitted(name)

    def fatal(self, msg):
        """Permanently fall back to stock behaviour."""
        self.enabled = False
        self.broken = msg
        logging.error("phase_correction: %s", msg)
        self.reactor.register_callback(
            lambda e: self._respond(
                "phase_correction: WARNING: correction DISABLED until the "
                "next restart, the printer runs without it: %s" % msg))

    def _reconcile(self, flush_time):
        need = 0.0
        for st in self.steppers.values():
            st.reconcile()
            need = max(need, st.scan_need())
        if need > self.toolhead.kin_flush_delay:
            # the wrapper reads further back than the toolhead keeps moves
            # for (an input shaper's window is the limit): keep them longer.
            # Only ever raised, so no flush is needed for it.
            self._scan_delay = need
            self.toolhead.kin_flush_times.append(need)
            self.toolhead.kin_flush_delay = max(
                self.toolhead.kin_flush_times + [0.001])
            logging.info("phase_correction: step generation scan time "
                         "%.6f s for the velocity window", need)
        if self.guard is not None:
            try:
                if self.measuring():
                    self.guard_hold()
                else:
                    self.guard_release()
                self.guard.update(flush_time)
            except Exception:
                # never let the guard break step generation
                logging.exception("phase_correction: link guard")
                self._guard_failed()

    # link guard ------------------------------------------------------------
    def mcu_section(self, mcu_name):
        """The parsed [mcu] / [mcu NAME] settings (serial, baud), {}
        when unknown."""
        try:
            st = self.printer.lookup_object("configfile").get_status(
                self.reactor.monotonic())
            # the settings have their section names in lower case
            return st["settings"].get("mcu" if mcu_name == "mcu" else
                                      "mcu " + mcu_name.lower(), {}) or {}
        except Exception:
            logging.exception("phase_correction: [mcu] settings of '%s'",
                              mcu_name)
            return {}

    def measuring(self):
        """A measurement moves the printer (calibration, verification):
        the link guard holds the configured tolerance meanwhile."""
        return self._measuring or self.progress is not None \
            or self.calibrating is not None

    def guard_hold(self):
        if self.guard is not None and not self.guard.held:
            self.guard.hold()

    def guard_release(self):
        """After a measurement: its notes go to the run's warnings."""
        if self.guard is None or not self.guard.held:
            return
        for note in self.guard.release():
            logging.info("phase_correction: %s", note)
            if note not in self.run_warnings:
                self.run_warnings.append(note)
            self.notify("phase_correction: " + note)

    def _guard_failed(self):
        """The guard itself broke: steppers back to compression_error."""
        guard, self.guard = self.guard, None
        self.guard_failed = "error (klippy.log)"
        for st in self.steppers.values():
            try:
                if st.attached:
                    st.set_max_error(self.compression_error)
            except Exception:
                logging.exception("phase_correction: link guard reset")
        del guard   # the broken guard goes; its state is not kept

    def link_error(self, st):
        """Compression tolerance for a stepper that attaches now."""
        if self.guard is None:
            return self.compression_error
        return self.guard.error_for(st)

    def notify(self, msg):
        """Console message from a step generator callback (not from inside
        it)."""
        self.reactor.register_callback(lambda e: self._respond(msg))

    # helpers ---------------------------------------------------------------
    def _push(self, name):
        self._ids.pop(name, None)
        st = self.steppers.get(name)
        if st is not None:          # before connect: pushed when attaching
            st.push_tables()

    def idle(self):
        self.toolhead.wait_moves()
        self.toolhead.flush_step_generation()

    def set_limits(self, accel=None, square=None):
        """Temporary toolhead limits for a measurement (this Klipper has
        no set_max_velocities): the acceleration and the square corner
        velocity, None = leave as it is.  Caller: flushed standstill."""
        th = self.toolhead
        if accel is not None:
            th.max_accel = accel
        if square is not None:
            th.square_corner_velocity = square
        th._calc_junction_deviation()

    def is_printing(self):
        now = self.reactor.monotonic()
        pstats = self.printer.lookup_object("print_stats", None)
        if pstats is not None and pstats.get_status(now)["state"] in (
                "printing", "paused"):
            return True
        # a print streamed by the host leaves print_stats at standby, also
        # when it is paused: PAUSE is still seen by [pause_resume]
        pr = self.printer.lookup_object("pause_resume", None)
        return bool(pr is not None and pr.get_status(now).get("is_paused"))

    def check_not_printing(self, gcmd, allow=False):
        # every switch waits for the motion queue to drain (a pause in the
        # middle of a print), so refuse it while a print is running unless
        # the caller explicitly accepts that pause
        if allow and gcmd.get_int("ALLOW_PRINT", 0):
            return
        if self.is_printing():
            raise gcmd.error("phase correction: not while printing "
                             "(ALLOW_PRINT=1 accepts a short pause)")

    def set_enabled(self, on):
        """Switch correction at a flushed standstill."""
        if not on and not self.enabled and not any(
                st.attached for st in self.steppers.values()):
            # nothing to switch: no flush, so a disabled plugin leaves the
            # step stream exactly as without it
            return
        self.idle()
        self.enabled = bool(on)
        self.idle()

    # profile ---------------------------------------------------------------
    def check_profile(self, drivers=True):
        """Compare each stepper's calibration provenance with the live
        driver setup (cheap: cached register values).  drivers=False keeps
        the driver part from the last full check."""
        problems = {}
        for n in self.names:
            if not self.store.has(n):
                continue
            saved = (self.store.provenance[n] or {}).get("fingerprint")
            if not saved:
                problems[n] = ["no fingerprint (set by hand)"]
                continue
            if drivers:
                self.driver_diffs[n] = profiles.fingerprint_diff(
                    saved, self.steppers[n].fingerprint())
            d = self.driver_diffs.get(n)
            if d:
                problems[n] = list(d)
        self.profile_problems = problems

    def driver_note_text(self, infos=False):
        """Driver settings the data sheets warn against, all motors, one
        entry per text (STATUS lists them per motor); infos: the remarks
        that need no action instead."""
        per_motor = []
        for n in self.names:
            try:
                st = self.steppers[n]
                notes = st.driver_infos() if infos else st.driver_notes()
            except Exception:
                logging.exception("phase_correction: driver notes %s", n)
                continue
            per_motor += [(n, t) for t in notes]
        return "; ".join(merge_motor_notes(per_motor))

    def problem_text(self):
        return "; ".join("%s: %s" % (n, ", ".join(d))
                         for n, d in self.profile_problems.items())

    def _load_profile(self, path=None, missing_ok=False, keep_missing=False):
        """Parse and validate the whole file, then publish it.  Raises
        ProfileError and leaves the live state untouched on any problem.
        keep_missing: motors the file has no entry for keep their current
        tables.  Caller must be at a flushed standstill (or before
        ready)."""
        path = os.path.expanduser(path or self.profile_path)
        if not os.path.exists(path):
            if missing_ok:
                return False
            raise ProfileError("no profile %s" % path)
        data = profiles.read(path)
        parsed, warnings = profiles.parse(data, self.names, self.harmonics)
        for w in warnings:
            logging.warning("phase_correction: %s", w)
        for n in self.names:
            p = parsed[n]
            if keep_missing and not p["present"]:
                logging.info("phase_correction: %s not in %s - current "
                             "tables kept", n, path)
                continue
            prov = {k: p[k] for k in ("fingerprint", "calibrated", "adopted",
                                      "model", "source")} \
                if profiles.has_tables(p["tables"]) else None
            self.store.replace(n, p["tables"], prov)
        self.profile = data
        self.profile_error = None
        self.forced = False
        logging.info("phase_correction: loaded %s", path)
        return True

    def tables_ids(self):
        """{stepper: id of the tables in use, or None} (see
        profiles.tables_id); cached until the tables change (_push)."""
        for n in self.names:
            if n not in self._ids:
                self._ids[n] = profiles.tables_id(self.store.tables[n],
                                                  self.harmonics)
        return {n: self._ids[n] for n in self.names}

    def previous_status(self):
        """Saved time of the previous profile (RESTORE), or None."""
        path = profiles.previous_path(self.profile_path)
        try:
            st = os.stat(path)
        except OSError:
            return None
        if getattr(self, "_prev_cache", (None,))[0] != st.st_mtime:
            try:
                prev = profiles.read(path)
                saved = (prev.get("saved") or "?"
                         if isinstance(prev, dict) else None)
            except ProfileError:
                saved = None
            self._prev_cache = (st.st_mtime, saved)
        return self._prev_cache[1]

    def save_profile(self, extra=None):
        """Write the profile -> its path.  Whatever fails on the way is a
        command error and the file stays as it was: the callers answer
        "profile NOT SAVED", also after a measurement, where an internal
        error would shut Klipper down with the new tables unsaved."""
        try:
            return self._save_profile(extra)
        except self.printer.command_error:
            raise
        except Exception as e:
            logging.exception("phase_correction: saving the profile")
            raise self.printer.command_error(
                "cannot save %s (%s: %s)" % (self.profile_path,
                                             type(e).__name__, e))

    def _save_profile(self, extra=None):
        data = profiles.build(self.names, self.harmonics, self.store.tables,
                              self.store.provenance, extra)
        try:
            # the profile it replaces stays as profile.prev.json
            profiles.backup_previous(self.profile_path, data)
            profiles.write_atomic(self.profile_path, data)
        except ProfileError as e:
            raise self.printer.command_error(str(e))
        except Exception as e:
            logging.exception("phase_correction: writing the profile")
            raise self.printer.command_error(
                "cannot write %s (%s: %s)" % (self.profile_path,
                                              type(e).__name__, e))
        self.profile = data
        self.profile_error = None
        return self.profile_path

    def get_names(self, gcmd):
        """The steppers a command works on; STEPPER= one of them."""
        n = gcmd.get("STEPPER", None)
        if n is None:
            return list(self.names)
        if n not in self.names:
            raise gcmd.error("Unknown phase correction stepper %s" % n)
        return [n]

    # user commands ---------------------------------------------------------
    cmd_STATUS_help = "Report phase correction state"

    def cmd_STATUS(self, gcmd):
        want_mscnt = gcmd.get_int("MSCNT", 0)
        if want_mscnt:
            self.check_not_printing(gcmd)
            self.idle()
        saved = (self.profile or {}).get("saved", "-")
        lines = ["phase correction %s: %s%s, profile %s (saved %s)" % (
            VERSION, "ENABLED" if self.enabled else "disabled",
            " (FORCE)" if self.forced else "", self.profile_path, saved)]
        if self.profile_error:
            lines.append("profile NOT loaded: %s" % self.profile_error)
        if self.guard is not None:
            for name, g in sorted(self.guard.guards.items()):
                if g.failed:
                    lines.append("link guard '%s': failed, %s" % (
                        name, g.failed))
                    continue
                lines.append(
                    "link guard '%s' (%s, MCU %s): step compression %.1f us "
                    "(base %.1f, peak %.1f, %d changes, raised %d%% of the "
                    "time)%s, %s, budget %s, backlog %d B%s" % (
                        name, g.kind, ", ".join(g.mcus), g.error * 1e6,
                        g.base * 1e6, g.peak_error * 1e6, g.changes,
                        g.status()["raised_pct"],
                        "" if g.attached() else " for the next move",
                        "%.1f KB/s" % (g.rate / 1000.0) if g.stats_ok
                        else "no serial statistics" if g.stats_ok is False
                        else "no data yet",
                        "%.1f KB/s" % (g.budget / 1000.0) if g.budget
                        else "none (backlog only)", g.backlog,
                        " - held for a measurement" if g.holding else ""))
        elif self.guard_failed:
            lines.append("link guard failed, %s; compression_error applies"
                         % self.guard_failed)
        elif not self.link_guard_on:
            lines.append("link guard off (link_guard: False)")
        for n in self.names:
            st = self.steppers[n]
            ref = st.reference()
            if ref is not None:
                ref_txt = "ok"
            elif st.reversed:
                ref_txt = "none - " + st.REVERSED_TEXT
            elif st.stuck:
                ref_txt = "none - " + st.stuck
            elif not st.ref_ok:
                ref_txt = "MSCNT mismatch"
            else:
                ref_txt = "unknown (motor never enabled)"
            line = "%s: %s, reference %s" % (
                n, "active" if st.attached else "inactive", ref_txt)
            vmin, vfull, f0, f1, band = st.speed_params()
            line += (", period %.3f mm, fade-in %.1f..%.1f mm/s, "
                     "fade-out %.0f..%.0f mm/s" % (st.period(), vmin,
                                                    vfull, f0, f1))
            if n in self.profile_problems:
                line += ", PROFILE MISMATCH: " + ", ".join(
                    self.profile_problems[n])
            model = (self.store.provenance[n] or {}).get("model")
            if model:
                line += ", model %s" % model
            lines.append(line)
            for note in st.driver_notes():
                lines.append("  driver: %s" % note)
            for note in st.driver_infos():
                lines.append("  driver info: %s" % note)
            for d, dn in ((1, "+"), (0, "-")):
                parts = []
                for h in self.harmonics:
                    t = self.store.tables[n][d][h]
                    if t:
                        parts.append("H%d %d pts max %.3f rad" % (
                            h, len(t), max(p[1] for p in t)))
                if parts:
                    lines.append("  dir%s: %s" % (dn, ", ".join(parts)))
            if want_mscnt and st.raw_reference() is not None:
                try:
                    mscnt, pred, err = st.mscnt_error()
                    lines.append("  MSCNT %d predicted %.1f error %.1f "
                                 "(sub-step offset %.1f)"
                                 % (mscnt, pred, err, st.fine))
                except Exception as e:
                    lines.append("  MSCNT read failed: %s" % e)
        gcmd.respond_info("\n".join(lines))

    cmd_ENABLE_help = ("Enable phase correction (FORCE=1 ignores profile check, "
                       "ALLOW_PRINT=1 allows it during a print)")

    def cmd_ENABLE(self, gcmd):
        if self.broken:
            raise gcmd.error("phase_correction disabled: %s" % self.broken)
        self.check_not_printing(gcmd, allow=True)
        if not self.store.has():
            raise gcmd.error("no calibration - run PHASE_CORRECTION_CALIBRATE")
        force = bool(gcmd.get_int("FORCE", 0))
        self.idle()
        self.check_profile()
        if self.profile_problems and not force:
            raise gcmd.error(
                "profile does not match the driver setup (%s); recalibrate "
                "or use FORCE=1" % self.problem_text())
        self.measure_fine_all()
        self.forced = force
        self.user_choice = True
        self.set_enabled(True)
        missing = [n for n in self.names if self.store.has(n)
                   and self.steppers[n].reference() is None]
        msg = "phase correction enabled%s" % (" (FORCE)" if force else "")
        if missing:
            msg += " (waits for a valid motor angle: %s)" % ", ".join(missing)
        gcmd.respond_info(msg)

    cmd_DISABLE_help = ("Disable phase correction (calibration kept; "
                        "ALLOW_PRINT=1 allows it during a print)")

    def cmd_DISABLE(self, gcmd):
        self.check_not_printing(gcmd, allow=True)
        self.user_choice = False
        self.set_enabled(False)
        self.forced = False
        gcmd.respond_info("phase correction disabled")

    MODES = {"calibrate": "calibration", "verify": "verification"}

    def _measure(self, gcmd, module, cls):
        """Run a measurement; its module (numpy) is imported on demand.
        Its outcome is kept in last_run (status) for clients."""
        run = {"mode": self.MODES.get(module, module),
               "started": time.strftime("%Y-%m-%d %H:%M:%S"),
               "stepper": gcmd.get("STEPPER", None)}
        before = self.last_report
        # before the link guard hold: a measurement refused during a print
        # must leave the print's guard as it is
        self.check_not_printing(gcmd)
        self.run_warnings = []
        self.stop_request = False
        error = None
        self._measuring = True
        try:
            self.guard_hold()
            if self.broken:
                raise gcmd.error("phase_correction disabled: %s" % self.broken)
            try:
                mod = importlib.import_module("." + module, __name__)
            except ImportError as e:
                raise gcmd.error("phase correction measurements need numpy "
                                 "in the klippy environment (%s) - see the "
                                 "README" % e)
            getattr(mod, cls)(self, gcmd).run()
        except Exception as e:
            error = str(e)
            raise
        finally:
            self.set_progress()
            self._measuring = False
            try:
                self.guard_release()
            except Exception:
                logging.exception("phase_correction: link guard")
                self._guard_failed()
            run.update(finished=time.strftime("%Y-%m-%d %H:%M:%S"),
                       ok=error is None, error=error,
                       stopped=bool(self.stop_request),
                       report=self.last_report
                       if self.last_report != before else None,
                       warnings=list(self.run_warnings))
            self.stop_request = False
            self.last_run = run

    cmd_CALIBRATE_help = ("Calibrate phase correction (moves the printer): "
                          "[STEPPER=] [SPEEDS=mm/s,..] [HARMONICS=1,2,..]")

    def cmd_CALIBRATE(self, gcmd):
        self._measure(gcmd, "calibrate", "Calibration")

    cmd_VERIFY_help = ("Measure phase correction ON vs OFF (moves the printer): "
                       "[STEPPER=] [SPEEDS=] [REPEATS=3]")

    def cmd_VERIFY(self, gcmd):
        self._measure(gcmd, "verify", "Verification")

    cmd_STOP_help = ("Stop the running measurement before its next point "
                     "(the G-code queue is busy then: PHASE_CORRECTION_STOP "
                     "from a macro, or the API phase_correction/stop)")

    def cmd_STOP(self, gcmd):
        if not self.progress:
            gcmd.respond_info("no phase correction measurement is running")
            return
        self.stop_request = True
        gcmd.respond_info("phase correction %s: stopping after this point"
                          % self.progress.get("mode", ""))

    def _handle_stop(self, web_request):
        """Stop the running measurement before its next point.  A
        calibration keeps the previous tables, a verification restores the
        correction state."""
        running = bool(self.progress)
        if running:
            self.stop_request = True
        web_request.send(plain({"stopping": running,
                                "mode": (self.progress or {}).get("mode")}))

    cmd_RESTORE_help = ("Swap the profile with the previous one "
                        "(profile.prev.json, kept by every calibration / "
                        "SAVE that changed the tables)")

    def cmd_RESTORE(self, gcmd):
        self.check_not_printing(gcmd)
        prev = profiles.previous_path(self.profile_path)
        if not os.path.exists(prev):
            raise gcmd.error("no previous profile (%s)" % prev)
        self.idle()
        # files first (each step atomic, undone on failure), then memory:
        # a failure leaves files and memory as they were
        try:
            new = profiles.read(prev)
            profiles.parse(new, self.names, self.harmonics)
            cur = profiles.read(self.profile_path) \
                if os.path.exists(self.profile_path) else None
        except ProfileError as e:
            raise gcmd.error("previous profile not loaded (current tables "
                             "kept): %s" % e)
        try:
            profiles.swap_files(self.profile_path, prev, cur, new)
        except ProfileError as e:
            raise gcmd.error("profile not restored (files and tables "
                             "unchanged): %s" % e)
        try:
            self._load_profile()
        except ProfileError as e:
            try:
                profiles.swap_files(self.profile_path, prev, new, cur)
                undo = "files swapped back"
            except ProfileError as e2:
                undo = "files NOT swapped back (%s)" % e2
            raise gcmd.error("profile not restored, current tables kept "
                             "(%s; %s)" % (e, undo))
        self.check_profile()
        self.idle()
        msg = "restored the profile saved %s" % (
            (self.profile or {}).get("saved") or "?")
        if os.path.exists(prev):
            msg += "; the replaced one is now the previous profile " \
                   "(RESTORE again swaps back)"
        if self.profile_problems:
            msg += " - profile mismatch, correction off for %s" \
                % self.problem_text()
        gcmd.respond_info(msg)

    cmd_LOAD_help = "Load a calibration profile (FILE= optional)"

    def cmd_LOAD(self, gcmd):
        self.check_not_printing(gcmd)
        self.idle()
        try:
            f = gcmd.get("FILE", None)
            path = os.path.expanduser(f) if f else None
            if path is not None and not os.path.isabs(path):
                path = os.path.join(self.results_dir, path)
            self._load_profile(path=path, keep_missing=True)
        except ProfileError as e:
            raise gcmd.error("profile not loaded (previous tables kept): %s"
                             % e)
        self.check_profile()
        self.idle()
        if self.profile_problems:
            gcmd.respond_info("loaded - profile mismatch, correction off for "
                              "%s" % self.problem_text())
        else:
            gcmd.respond_info("loaded")

    cmd_SAVE_help = ("Save current tables to the profile file (ADOPT=1: "
                     "accept the current driver setup for them)")

    def cmd_SAVE(self, gcmd):
        adopted = []
        adopt = gcmd.get_int("ADOPT", 0)
        if adopt:
            # adopting can admit a motor that was excluded: switch at a
            # standstill, not in the middle of a print
            self.check_not_printing(gcmd)
            self.idle()
            # explicit user decision: the tables stay valid for the setup
            # that is configured now (e.g. after a harmless config change)
            now = time.strftime("%Y-%m-%d %H:%M:%S")
            for n in self.names:
                if self.store.has(n):
                    self.store.adopt(n, self.steppers[n].fingerprint(), now)
                    adopted.append(n)
        path = self.save_profile()
        if adopt:
            self.check_profile()
            self.idle()
        msg = "saved %s" % path
        if adopted:
            msg += " (current driver setup adopted for %s)" % ", ".join(
                adopted)
        elif self.profile_problems:
            msg += " - still mismatched: %s (ADOPT=1 accepts the current " \
                   "setup)" % self.problem_text()
        gcmd.respond_info(msg)

    # debug commands ----------------------------------------------------------
    def _dbg_args(self, gcmd):
        self.check_not_printing(gcmd)
        n = gcmd.get("STEPPER")
        if n not in self.names:
            raise gcmd.error("Unknown phase correction stepper %s" % n)
        dirs = {"POS": (1,), "NEG": (0,), "BOTH": (0, 1)}.get(
            gcmd.get("DIR", "BOTH").upper())
        if dirs is None:
            raise gcmd.error("DIR must be POS, NEG or BOTH")
        h = gcmd.get_int("H")
        if h not in self.harmonics:
            raise gcmd.error("H must be one of %s" % self.harmonics)
        return n, dirs, h

    cmd_SET_help = "Debug: constant STEPPER= DIR= H= MAG=<rad> PHA=<rad>"

    def cmd_SET(self, gcmd):
        n, dirs, h = self._dbg_args(gcmd)
        mag = gcmd.get_float("MAG", minval=0.0, maxval=MAX_TOTAL_MAG)
        pha = gcmd.get_float("PHA", 0.0, minval=-100.0, maxval=100.0)
        self.idle()
        self.store.set_by_hand(n, dirs, h,
                               [(0.0, mag, pha)] if mag > 0 else [])
        self.check_profile()
        self.idle()

    cmd_TABLE_help = ("Debug: STEPPER= DIR= H= SPEEDS=.. MAGS=.. PHAS=.. "
                      "| CLEAR=1")

    def cmd_TABLE(self, gcmd):
        n, dirs, h = self._dbg_args(gcmd)
        if gcmd.get_int("CLEAR", 0):
            pts = []
        else:
            def fl(key):
                try:
                    return [float(x) for x in gcmd.get(key).split(",") if x]
                except ValueError:
                    raise gcmd.error("%s: comma separated numbers" % key)
            v, m, p = fl("SPEEDS"), fl("MAGS"), fl("PHAS")
            if not (len(v) == len(m) == len(p)) or not 1 <= len(v) <= NSPD:
                raise gcmd.error("SPEEDS/MAGS/PHAS: 1..%d equal lists" % NSPD)
            pts = list(zip(v, m, p))
        self.idle()
        self.store.set_by_hand(n, dirs, h, pts)
        self.check_profile()
        self.idle()

    cmd_REF_help = "Debug (batch tests): STEPPER= MSCNT= fixed reference"

    def cmd_REF(self, gcmd):
        n = gcmd.get("STEPPER")
        if n not in self.names:
            raise gcmd.error("Unknown phase correction stepper %s" % n)
        self.check_not_printing(gcmd)
        self.idle()
        st = self.steppers[n]
        st.debug_ref = (st.stepper.get_mcu_position(),
                        gcmd.get_int("MSCNT", minval=0, maxval=1023))
        self.idle()

    # live progress (Moonraker clients) ---------------------------------
    RECENT_MAX = 96

    def set_progress(self, **kw):
        self.progress = dict(kw) if kw else None
        msg = None
        if kw:
            eta = kw.get("eta")
            msg = "Phase correction %s: %s %d/%d" % (
                kw.get("mode", ""), kw.get("stepper", ""),
                kw.get("index", 0), kw.get("total", 0))
            if kw.get("speed"):
                msg += " %.0f mm/s" % kw["speed"]
            if eta is not None:
                msg += ", %d:%02d left" % (int(eta) // 60, int(eta) % 60)
        self._display_message(msg)

    def push_recent(self, item):
        self.recent = (self.recent + [item])[-self.RECENT_MAX:]

    def clear_recent(self):
        self.recent = []

    def _display_message(self, msg):
        ds = self.printer.lookup_object("display_status", None)
        if ds is not None and hasattr(ds, "message"):
            ds.message = msg

    def meta(self):
        """What a report is measured on."""
        args = self.printer.get_start_args()
        kin = None
        if self.toolhead is not None:
            kin = type(self.toolhead.get_kinematics()).__module__.split(".")[-1]
        steppers = {}
        for n, st in self.steppers.items():
            fp = st.fingerprint()
            fp["period_mm"] = round(st.period(), 4)
            steppers[n] = fp
        return {"time": time.strftime("%Y-%m-%d %H:%M:%S"),
                "plugin": VERSION,
                "software": args.get("software_version"),
                "firmware": core.FIRMWARE,
                "step_history": self.step_history,
                "kinematics": kin, "harmonics": self.harmonics,
                "steppers": steppers}

    def get_status(self, eventtime):
        # plain(): no numpy values towards webhooks (json refuses them)
        return plain(self._status())

    def _status(self):
        return {"version": VERSION,
                "enabled": self.enabled,
                "active": {n: st.attached for n, st in self.steppers.items()},
                "steppers": list(self.names),
                "harmonics": list(self.harmonics),
                "calibrating": self.calibrating,
                "profile": self.profile_path,
                "profile_ok": not self.profile_problems,
                "profile_problems": {n: list(v) for n, v in
                                     self.profile_problems.items()},
                "profile_error": self.profile_error,
                "forced": self.forced,
                "models": {n: (self.store.provenance[n] or {}).get("model")
                           for n in self.names},
                "reversed": [n for n, st in self.steppers.items()
                             if st.reversed],
                "stuck": {n: st.stuck for n, st in self.steppers.items()
                          if st.stuck},
                "saved": (self.profile or {}).get("saved"),
                "broken": self.broken,
                "link": self.guard.status() if self.guard else {},
                "progress": self.progress,
                "recent": self.recent,
                "last_report": self.last_report,
                "last_run": self.last_run,
                "tables_id": self.tables_ids(),
                # the calibration session each motor's tables come from
                "sources": {n: (self.store.provenance.get(n) or {}).get(
                    "source") for n in self.names},
                "previous": self.previous_status(),
                "checks": {"numpy": self.has_numpy,
                           "accelerometer": bool(self._accel_chips),
                           "accel": self.accel_status(),
                           "auto_enable": self.auto_enable}}


def _check_speeds(name, vals):
    """A speed list from the config: finite, > 0, distinct, at most
    speeds.MAX_SPEEDS of them."""
    if any(not math.isfinite(v) or v <= 0.0 for v in vals):
        raise ValueError("%s: speeds must be positive numbers" % name)
    if len(set(vals)) != len(vals):
        raise ValueError("%s: distinct speeds" % name)
    if len(vals) > speeds.MAX_SPEEDS:
        raise ValueError("%s: at most %d speeds" % (name, speeds.MAX_SPEEDS))
    return sorted(vals)


def load_config(config):
    return PhaseCorrection(config)
