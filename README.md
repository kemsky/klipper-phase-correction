# Phase correction for the Creality K1 series

K1 edition of [klipper-phase-correction](https://github.com/tetsu97/klipper-phase-correction):
step-timing phase correction for the X and Y motors of a Creality K1, K1 Max,
K1C or K1 SE on the stock K1 series Klipper.

Stepper motors do not follow the commanded microstep angle perfectly: the
rotor runs a little ahead or behind, periodically, with every electrical
cycle. That ripple shakes the toolhead and is one cause of fine vertical
banding on walls. The plugin measures the ripple with the printer's own
accelerometer and cancels it by shifting when each STEP pulse lands.
Nothing is flashed; with the correction switched off the step stream is
bit-identical to stock. How it works, what it achieves and what it cannot
do is described by the [upstream project](https://github.com/tetsu97/klipper-phase-correction#readme);
this text covers what is different on the K1.

> [!IMPORTANT]
> **Status: installs, loads and calibrates on a real K1 Max.** In Docker
> with the real K1 series Klipper and
> the stock printer configs of all four models: the plugin loads, a
> disabled plugin leaves the step stream exactly as stock, the correction
> changes the step timing as intended (also through input shapers, homing
> macros and `FORCE_MOVE`), and a **calibration finds a known motor error
> through the real motion pipeline: with a simulated accelerometer the
> verification reports 8 % and 9 % of the motor vibration left**
> ([tests](#testing)). On one real K1 Max, `install.sh` installs and
> removes the plugin and restarts Klipper through the printer's own
> service script; Klipper comes up with the plugin, which reads the
> TMC2226 drivers over the UART; the unit tests pass on the printer
> itself. A real `PHASE_CORRECTION_CALIBRATE` on that printer takes about
> 25 minutes and ends with the correction enabled. A real
> `PHASE_CORRECTION_VERIFY` there (240 runs over 4.9 to 136.5 mm/s motor
> speed) measured **66 % (X) and 75 % (Y) less motor vibration** on
> average; between 10 and 65 mm/s Y lost 49 % to 92 % and X 57 % to 86 %
> (14 % at 31 mm/s), and nothing was left of it at the top speed
> ([the table](#use)). **Not verified:** whether that shows in a print,
> the 230400 baud links under load in a print, the CPU load while
> printing.

## What is different on the K1

| | Upstream plugin | K1 edition |
|---|---|---|
| Klipper | Klipper v0.14+ / Kalico (step generator `motion_queuing`) | Creality's K1 series Klipper (Klipper of 2023), Python 3.8 |
| How the correction is attached | a wrapper inside the step generator's `syncemitter` | the wrapper **is** each corrected stepper's kinematics object, brought in line before every step generation |
| MCU link | USB / CAN: rarely a limit | **230400 baud UART** (about 17.6 KB/s budgeted): the corrected step data reaches that at about 300 mm/s; a link guard coarsens the compression above ([Link budget](#link-budget)) |
| Step compression | 2 µs | 4 µs by default (keeps about 90 % of the correction by upstream's measurement, about two thirds of the step data) |
| Drivers | many Trinamic drivers | TMC2226 over UART (`[tmc2209 stepper_x]` in the stock config) |
| Chopper mode | usually spreadCycle | **stealthChop at every speed after a restart** (`stealthchop_threshold: 0`); `Qmode_exit` switches to spreadCycle. The correction is refused in the other mode ([Chopper mode](#chopper-mode)) |
| Interface | G-code, web panel, API, report relay | G-code (`PHASE_CORRECTION_*`), the object's status; no web panel, no Moonraker needed |
| Homing | Klipper's G28 | X/Y through Klipper's homing (muted while homing); the K1 start-up macros use `FORCE_MOVE`, which is never corrected |

## Requirements

* A K1 series printer on the **K1 series Klipper** it ships with (the
  2023 Klipper that Creality maintains for the K1, K1 Max, K1C and K1 SE).
  The step generator of other Klipper and Kalico versions is refused at
  start; for those use the upstream plugin.
* A computer with Docker and SSH for the install.  A K1 has no C compiler,
  so `./install.sh --host` builds the plugin's small C helper (`phase_sk.c`)
  for the CPU of the K1 there and pushes it with the plugin.  `CROSS=`
  names a mipsel cross gcc instead of Docker; with a compiler on the
  printer (e.g. from Entware) the plugin builds the helper itself at the
  first start.
* `numpy` in Klipper's Python, for the calibration and the verification
  only (the same requirement as Klipper's own `SHAPER_CALIBRATE`).  Without
  it the plugin loads and the correction works with an existing profile;
  `PHASE_CORRECTION_CALIBRATE` and `_VERIFY` cannot run.  The K1 Max tested
  has numpy 1.16.4, which came with Helper-Script.
* The stock config's accelerometer: `[adxl345]` on the nozzle MCU and
  `[resonance_tester]`. Both are in the stock `printer.cfg`.
* SSH access as root.  No Moonraker, Mainsail or Fluidd is needed.

A K1 has BusyBox only: no `bash`, no `gcc`, no `systemctl`.  `install.sh`
is written for that `/bin/sh` and asks the running Klipper through its
Unix socket itself.  `./install.sh --check --host root@<printer>` says
what is missing on yours; it changes nothing.

## Install

From a computer that reaches the printer over SSH:

```bash
./install.sh --check --host root@192.168.1.100    # what is missing: changes nothing
./install.sh --host root@192.168.1.100            # install
./install.sh -u --host root@192.168.1.100         # remove it again: Uninstall below
```

`./install.sh --host` cross-builds the C helper (a Docker image with a
mipsel gcc, about a minute the first time), pushes the plugin over SSH to
`/usr/data/k1-phase-correction` (SSH asks for the password) and then, on
the printer:

1. makes the symlink `/usr/share/klipper/klippy/extras/phase_correction`;
2. adds to `/usr/data/printer_data/config/printer.cfg`, before Klipper's
   `SAVE_CONFIG` block (Klipper rewrites everything after that block):

   ```ini
   [phase_correction]
   steppers: stepper_x, stepper_y
   ```

   and keeps a copy of the file as it was next to it;
3. restarts Klipper with the printer's own service script
   (`/etc/init.d/S55klipper_service`), waits until it is up and shows what
   the plugin logged.

`PHASE_CORRECTION_STATUS` answers when the section is loaded.  The script
changes nothing and restarts nothing while a print runs, nor when the
service script would replace `printer.cfg` (Creality's start script does
that when the file's `Version` header differs from the vendor's config);
`--force` overrides both, `--no-restart` leaves the running Klipper
alone.  If Klipper does not come up with the plugin, the plugin is
removed again and Klipper restarted a second time.  A second
`./install.sh --host` on an unchanged, running installation does not
restart Klipper.

Exit codes: 0 done, 1 failed, 2 wrong call, 3 nothing done because a print
runs or the config would be replaced.

On the printer itself (`sh install.sh` in a copy of this repository) the
same runs without the pushing.  It needs the C helper in the copy
(`phase_correction/phase_sk-<hash>.so`, which `--host` leaves in its
checkout) or a compiler on the printer.

### Uninstall

From the same computer:

```bash
./install.sh -u --host root@192.168.1.100            # link and config section
./install.sh -u --purge --host root@192.168.1.100    # also the pushed files
```

Or in an SSH shell on the printer, with the copy of the script the
install left there:

```bash
sh /usr/data/k1-phase-correction/install.sh -u
```

Either removes the symlink, takes `[phase_correction]` out of
`printer.cfg` (a section written by hand is commented out, never deleted)
and restarts Klipper through the service script, then checks that it is
up without the plugin.  Nothing changes while a print runs.  Afterwards
`PHASE_CORRECTION_STATUS` is an unknown command again and the printer
moves as stock.

What stays, and how to remove it:

* **The calibration** -- the profile and the reports -- in
  `/usr/data/printer_data/config/phase_correction/`.  A later install
  uses it again.  To erase it:
  `rm -r /usr/data/printer_data/config/phase_correction`
* **Copies of `printer.cfg`** from before the script changed it,
  `printer.cfg.before-phase_correction.<date>` next to it.  Delete them
  when you no longer want them.
* **The pushed files** (the plugin and the script) in
  `/usr/data/k1-phase-correction`, without `--purge`.

`--no-restart` removes the link and the section and leaves the running
Klipper alone; the plugin then stays loaded until Klipper's next
restart.  `--force` restarts although a print runs.  Exit codes as
above.

## Use

1. **Home** the printer (`G28`) and clear the bed: the calibration moves
   the toolhead across it at up to 450 mm/s, along the diagonals of the
   motors. It cannot be paused; `PHASE_CORRECTION_STOP` (or the emergency
   stop) ends it and keeps the previous calibration.
2. **Calibrate**, about 12 minutes for two motors:

   ```gcode
   PHASE_CORRECTION_CALIBRATE
   ```

   The new tables are saved as `phase_correction/profile.json` next to
   `printer.cfg` and the correction is switched on.
3. **Verify**, about 7 minutes: a randomised ON/OFF comparison that tells
   how much of the motor vibration is really gone on your printer:

   ```gcode
   PHASE_CORRECTION_VERIFY
   ```

That is all: the profile loads and the correction switches on at every
start, once the printer is homed.

What the verification measured on the K1 Max tested (0.9° motors at 16
microsteps, mzv input shapers; 240 runs, 3 repeats; motor vibration in
µm RMS of the motor harmonics, off -> on, with the 95 % interval):

| Motor speed | X | Y |
|---|---|---|
| 5 mm/s | 4.61 -> 0.90 (-81 %) | 4.28 -> 1.14 (-74 %) |
| 10 mm/s | 3.97 -> 0.57 (-86 %) | 3.60 -> 0.30 (-92 %) |
| 21 mm/s | 1.58 -> 0.74 (-57 %) | 1.78 -> 0.49 (-73 %) |
| 45 mm/s | 0.50 -> 0.22 (-57 %) | 0.65 -> 0.19 (-70 %) |
| 65 mm/s | 0.44 -> 0.19 (-63 %) | 0.61 -> 0.31 (-49 %) |
| 94 mm/s | 0.23 -> 0.20 (-10 %) | 0.39 -> 0.25 (-36 %) |
| 136 mm/s | 0.12 -> 0.15 (+25 %, not significant) | 0.16 -> 0.21 (+32 %) |
| average | 1.56 -> 0.53 (**-66 %**) | 1.56 -> 0.38 (**-75 %**) |
| all vibration from 20 Hz | 2.12 -> 1.60 (-24 %) | 1.58 -> 0.99 (-38 %) |

Read with its caveats: below 31 mm/s (X) and 10 mm/s (Y) the first
harmonic is under the accelerometer's noise; the accelerometer dropped
samples during strokes; and the UART link could not carry the full
correction during the calibration (the step compression had to be raised
to 25 µs), so the tables at the top speeds are the least founded -- and
that is where the correction stops helping.

| Command | What it does |
|---|---|
| `PHASE_CORRECTION_CALIBRATE` | measure the motors, save the profile, enable. `[STEPPER=] [SPEEDS=mm/s,..] [HARMONICS=1,2,4] [MODEL=table\|static] [GAPS=0\|1]` |
| `PHASE_CORRECTION_VERIFY` | ON vs OFF with confidence intervals. `[STEPPER=] [SPEEDS=] [REPEATS=3] [ARMS=off,on] [SWEEP=1]` |
| `PHASE_CORRECTION_STATUS` | state, tables, angle reference, link guard. `MSCNT=1` reads the driver counters |
| `PHASE_CORRECTION_ENABLE` / `DISABLE` | on / off until the next restart (`FORCE=1` ignores a profile mismatch; `ALLOW_PRINT=1` allows a short pause in a print) |
| `PHASE_CORRECTION_STOP` | end the running calibration or verification before its next point |
| `PHASE_CORRECTION_RESTORE` | swap the profile with the previous one (`profile.prev.json`, kept by every calibration) |
| `PHASE_CORRECTION_SAVE` / `LOAD` | write / load the profile. `SAVE ADOPT=1` accepts the current driver setup for the tables |
| `PHASE_CORRECTION_SET`, `TABLE`, `REF` | only with `debug: True`: set tables by hand (tests) |

For clients of Klipper's status objects (Moonraker and what runs on it)
the object is `phase_correction` (`enabled`, `active`, `progress`, `link`,
...), and `POST /printer/phase_correction/stop` stops a measurement.

The speeds are **motor** speeds in mm/s of travel along one motor
(electrical period 1.44 mm on the K1, K1 Max and K1 SE, 0.8 mm on the K1C).

### Chopper mode

The motor error differs between stealthChop and spreadCycle, and the
calibration stores which one it measured (with current, microsteps and the
other driver fields). After a restart the stock config runs stealthChop at
every speed; after `Qmode_exit` the drivers are in spreadCycle at the
configured current until the next restart. The plugin notices and switches
the correction off for a motor whose mode does not match its calibration,
with the reason in the console and in `PHASE_CORRECTION_STATUS`.

* Calibrate in the mode you print in. To print in spreadCycle set
  `stealthchop_threshold: 999999` in `[tmc2209 stepper_x]` and
  `[tmc2209 stepper_y]`, restart and calibrate again. Upstream recommends
  spreadCycle for printing.
* Keep CoolStep off on X/Y (the stock config has it off: no `driver_SEMIN`
  in the `[tmc2209 ...]` sections). It lowers the current with the load,
  and the motor error changes with the current.
* `Qmode` (quiet mode) switches X/Y to stealthChop at 1.0 A during a
  print. A difference that lasts more than 10 s in a print counts: the
  correction then fades out without a pause and comes back after
  `Qmode_exit`.

## Link budget

The K1 talks to its MCUs over 230400 baud UART: about 20.7 KB/s, 17.6 KB/s
budgeted. Stock moves cost almost nothing (constant step intervals compress
to a few messages), the correction costs: the step intervals are modulated,
so step compression needs many more `queue_step` messages. Measured in
batch mode with a typical correction (H1, H2, H4), one diagonal move, X and
Y together (`tests/k1.sh budget`):

| toolhead speed | stock | tolerance 2 µs | **4 µs (default)** | 8 µs | 25 µs (correction on, stock tolerance) |
|---|---|---|---|---|---|
| 50 mm/s | 0.0 KB/s | 8.1 | 5.9 | 5.6 | 3.0 |
| 100 mm/s | 0.1 | 11.8 | 10.3 | 5.9 | 5.9 |
| 150 mm/s | 0.1 | **17.7** | 11.8 | 8.9 | 2.6 |
| 200 mm/s | 0.2 | 19.8 | 11.8 | 11.8 | 3.1 |
| 250 mm/s | 0.3 | 22.0 | 14.7 | 14.7 | 4.7 |
| 300 mm/s | 0.3 | 23.5 | **17.6** | 16.3 | 4.6 |
| 400 mm/s | 0.8 | 25.8 | 23.1 | 11.2 | 8.8 |
| 500 mm/s | 1.0 | 28.8 | 28.4 | 14.5 | 14.0 |

Bold: the budget. With the default the correction is complete up to about
300 mm/s toolhead speed (about 210 mm/s per motor). Faster than that the
**link guard** raises the compression tolerance of the corrected steppers
step by step instead of letting the link overflow ("Timer too close"),
which keeps part of the correction; `PHASE_CORRECTION_STATUS` shows the
link's rate, budget and tolerance. A print with slower outer walls than
inner walls (the usual case) therefore gets its full correction where it
matters. A pure X or Y move turns both motors at half the toolhead speed
and needs less than the diagonal.

`compression_error:` sets the tolerance (0.5 to 25 µs): 2 for the full
correction on slow prints, a larger value for fast ones.

## Configuration

All options of `[phase_correction]` with their defaults:

```ini
[phase_correction]
steppers: stepper_x, stepper_y     # the motors to correct
harmonics: 1, 2, 4                 # ripple orders to correct (up to 8 of 1..16)
# --- how the correction fades with speed (defaults in electrical units)
# speed_min: 0.9                    # mm/s: no correction below
# speed_full: 4.3                   # mm/s: full correction from
# blend_band: 4.3                   # mm/s: direction blend around standstill
# fade_start: 0  fade_end: 0        # both 0: fade out above the calibrated speeds
# --- step data
compression_error: 0.000004        # s, step compression tolerance (see above)
link_guard: True                   # coarsen the compression when a link cannot keep up
# link_budget: auto                 # bytes/s each UART link carries (auto: from baud)
# --- behaviour
auto_enable: True                  # switch on from the profile at every start
# results_dir: ~/printer_data/config/phase_correction
# profile: <results_dir>/profile.json
debug: False                       # PHASE_CORRECTION_SET / TABLE / REF
# --- calibration and verification (command parameters override)
# calibration_speeds: 18, 26.1, 36, ...   # motor mm/s; default: fixed electrical frequencies
# verify_speeds: ...
calibration_max_speed: 450         # toolhead mm/s (a motor turns at 0.71 x)
calibration_accel: 4000            # motor mm/s^2 of the measured strokes
calibration_travel_speed: 150      # mm/s between the strokes
calibration_margin: 10             # mm kept from the axis limits
# calibration_center: 110, 110     # default: first [resonance_tester] probe point
# calibration_z_height: 10         # default: the same point's Z
calibration_model: table           # table | static
# accel_chip: adxl345              # default: [resonance_tester] accel_chip
```

## What the K1 edition left out

The full plugin also has a web panel, a report relay, a patched Mainsail
build, a KlipperScreen menu, PNG graphs, `TRIM`, `LIVE`, `REFIT`, `MERGE`,
`SPLIT`, `JOINT`, `WARM`, `CALIBRATE_LUT`, comparisons with Shake&Tune and
Wobblescope, motor groups (AWD), IDEX and per-motor harmonic lists. A K1
has one motor per axis, a UART link and no Moonraker by default, so none of
that applies; the measurement and the correction are the same code,
the reports are JSON only (upstream's fields minus those of the removed
features). Profiles use the upstream format.

## Testing

`tests/k1.sh` runs everything in the Docker image of the K1 series Klipper
(Python 3.8 as on the printer; `tests/k1.sh` builds it from
`tests/docker/klipper/Dockerfile`, which fetches
[Creality's K1 series Klipper](https://github.com/CrealityOfficial/K1_Series_Klipper)
itself -- the first build needs the network):

```bash
tests/k1.sh                 # all stages, about two minutes
tests/k1.sh platform        # one or more stages
```

| Stage | What it checks |
|---|---|
| `lint` | Python 3.8 compatibility (vermin), pyflakes, the syntax of `install.sh` in dash, bash and BusyBox sh |
| `unit` | the unit tests: profile limits, models, tables, link guard, the C helper against stub headers, ... |
| `install` | `install.sh` on a fake K1, with BusyBox's `sh` and tools as on the printer: the section goes before `SAVE_CONFIG`, `-u` gives `printer.cfg` back byte for byte, nothing changes while a print runs, a start that fails with the plugin is rolled back, the paths of `--host` |
| `platform` | Klipper in batch mode with the stock K1 config and an input shaper: **correction off is bit-identical to stock** (moves, `SET_KINEMATIC_POSITION`, `SET_INPUT_SHAPER`, DISABLE/ENABLE); the correction shifts the step times with the same net travel and step count; K1 homing and `FORCE_MOVE` stay in order |
| `smoke` | every `config/K1*/printer.cfg` (K1, K1 Max, K1C, K1 SE, two board revisions) loads with the plugin |
| `budget` | the step data the correction needs on the UART link (the table above) |
| `calib` | **a calibration and a verification end to end**: a fake ADXL345 computes its samples from the steps the steppers really made plus a known motor error (per motor, direction and speed); the calibration has to find it through Klipper's motion pipeline and the verification has to show it gone |
| `detail` | the steps around the first difference, on vs off (`PLATFORM=skp`) |

The `calib` stage on the K1 config: 94 of 94 (X) and 92 of 94 (Y) points
corrected; the profile's tables have the size of the error; the
verification reports **−92 % / −91 % motor vibration** (2.4 → 0.2 µm)
and −49 % / −59 % of all vibration from 20 Hz. This exercises the K1
step generator with the probes and the finished tables, but not the
things that make a real calibration fail: the real accelerometer's noise,
axes and sample rate, frame resonances, the chopper.

The unit tests also run on a printer itself, with its own Python, numpy
and C helper: all 268 pass on the K1 Max tested (Python 3.8.2, numpy
1.16.4, a 32-bit process).  How to do that is in
[tests/README.md](tests/README.md).

Only `lint`, `unit` and the shell syntax run in CI; the other stages need
the K1 image. See [tests/README.md](tests/README.md).

## Safety properties

* With the correction off, or without a calibration, the step stream is
  bit-identical to stock (checked by the `platform` stage).
* At standstill the shift is exactly zero; it fades in from about 0.9 mm/s
  motor speed, so `SET_KINEMATIC_POSITION` and switching on or off never
  make the motor jump.
* Homing moves are never corrected. `FORCE_MOVE` (the K1 start-up macros)
  uses its own kinematics object and is not corrected either.
* A profile that does not match the driver setup (current, chopper mode,
  microsteps) is not used: the printer runs stock and the console says why.
* The wrapper's view of the firmware's data structures is checked before
  anything is written; a mismatch switches the correction off.
* Switching, loading and measuring is refused during a print unless the
  command says `ALLOW_PRINT=1`.
* Above the link budget the compression is coarsened instead of overflowing
  the link.

## License

GNU GPLv3, like Klipper; see [LICENSE](LICENSE). The correction model and
the calibration follow Prusa's Buddy firmware (GPLv3). This edition is a
port of tetsu97's klipper-phase-correction (GPLv3).
