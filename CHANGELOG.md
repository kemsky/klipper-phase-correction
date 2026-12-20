# Changelog

This is the K1 edition of [klipper-phase-correction](https://github.com/tetsu97/klipper-phase-correction):
the same measurement, correction and report code as upstream 0.16.1, ported
to the step generator of the Creality K1 series Klipper and cut down to
what a K1 has: one motor per axis, UART links, no Moonraker by default.
Upstream's changelog up to 0.16.1 applies to everything the two share.

## 0.16.1-k1 (2026-12-20)

First version. **Tested against the K1's host software in batch mode and
with unit tests, and installed on one real K1 Max. A real verification
there measured 66 % (X) and 75 % (Y) less motor vibration on average;
between 10 and 65 mm/s motor speed Y lost 49 % to 92 % and X 57 % to 86 %
(14 % at 31 mm/s), nothing at 94 mm/s, 32 % more on Y at 136 mm/s; in the
calibration the accelerometer dropped samples and the UART link forced
the step compression up to 25 us (README, Use).** In batch mode with a
fake accelerometer a calibration finds a known motor error (94 of 94 and
92 of 94 points) and the verification reports 8 % and 9 % of the motor
vibration left.  On the printer: `install.sh` installs and removes the
plugin, Klipper comes up with it (it reads the TMC2226 drivers), and the
unit tests pass there (Python 3.8.2, numpy 1.16.4).

### Changed for the K1 series Klipper

* The wrapper (`phase_sk.c`) is each corrected stepper's own kinematics
  object instead of a wrapper inside a `syncemitter`, and a step generator
  that runs first brings it in line before every step generation. The
  state between wrapper and inner kinematics flows accordingly: the step
  queue, step distance, trap queue and commanded position come from the
  wrapper (klippy writes them there), the active axes and generation
  windows from the inner one.
* An input shaper update on this Klipper installs a new shaper over each
  stepper; the plugin wraps that one and hands it its generation state.
* `FORCE_MOVE`, which the K1 start-up macros use, replaces the stepper's
  kinematics for the move and puts the plugin's wrapper back afterwards.
* K1 defaults: `compression_error` 4 µs (the UART link of the K1 carries
  the full correction at 2 µs only to about 150 mm/s), and
  `calibration_max_speed` 450 mm/s (reaches 318 mm/s motor speed, the
  K1's wall speeds; 250 stopped at 177 mm/s).
* `Qmode` switches X/Y to stealthChop at 1.0 A during a print and
  `Qmode_exit` back to spreadCycle: a driver difference that lasts more
  than 10 s in a print now counts, and the correction fades out and back
  in without a pause.
* Python 3.8 (the K1's interpreter); `importlib.util` is imported
  explicitly.
* The layout check compares what the plugin reads from the firmware's
  `stepper_kinematics` with what klippy knows (step queue, trap queue,
  step distance, commanded position, generation windows).
* `install.sh` is POSIX sh (a K1 has BusyBox, no `bash`, no `gcc`, no
  `systemctl`) and runs on the printer or from a computer with
  `--host root@<printer>`: the computer cross-builds the C helper for the
  CPU of the K1 in Docker (o32, NaN-2008, `-mfp64`) and pushes it, the
  printer side makes the symlink, puts `[phase_correction]` into
  `printer.cfg` before the `SAVE_CONFIG` block (with a copy of the file),
  restarts Klipper through `/etc/init.d/S55klipper_service` and checks
  that the plugin came up; otherwise it is removed again.  Nothing changes
  while a print runs or when the service script would replace
  `printer.cfg` (their `Version` headers differ).  `-u` undoes it and
  gives `printer.cfg` back byte for byte.  No Moonraker update entry, no
  web panel.
* The C helper is built with `-ffp-contract=off` everywhere (no fused
  multiply-add: the same arithmetic on every builder).
* The calibration centre comes from the K1 Klipper's probe point
  (`[resonance_tester]`, kept on its `VibrationPulseTest` there), else
  from the middle of the bed.

### Removed

Web panel, report relay, patched Mainsail build, KlipperScreen menu, PNG
graphs, `PHASE_CORRECTION_PLOT`, `PROMPT`, `GUIDE`, `TRIM`, `LIVE`,
`REFIT`, `CLEAR`, `SETTINGS`, `CALIBRATE_LUT`, `DIRECT_TEST`,
`SHAKETUNE`, `WOBBLESCOPE`, `VIBRATION_TEST`; `MERGE=1`, `SPLIT=1`,
`JOINT=1`, `WARM=1`, `SPEEDS=suggested`, `AXES=3d`, `MOVES=1`, the `lut:`
and `file:` verification arms; motor groups (AWD), IDEX, hybrid CoreXY,
per-motor harmonic lists (`harmonics_<stepper>`), panel settings, raw
data keeping, links into the upstream documentation.

### Added

* `tests/k1.sh`: lint (with the syntax of `install.sh` in BusyBox sh),
  unit tests, `install.sh` on a fake K1 with BusyBox's shell and tools
  (`install`: the config edit, `-u`, the restart guards, the rollbacks),
  batch-mode step stream comparison against the K1 series Klipper
  (`platform`), every K1 printer config (`smoke`), the step data on the
  UART link (`budget`), a calibration and a verification end to end with
  a fake accelerometer (`calib`), and `detail`.
* The unit tests run on the printer itself too (`PC_TEST_HARNESS=` names a
  cross-built C harness); they need numpy 1.16 there.
