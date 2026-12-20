# Tests

Everything runs in the Docker image of the K1 series Klipper (Python 3.8,
as on the printer).  From the repository root:

    tests/k1.sh                 # all stages
    tests/k1.sh platform        # one or more stages

`tests/k1.sh` builds the two images if they do not exist: `k1-klipper`
from `docker/klipper/Dockerfile`, which fetches Creality's K1 series
Klipper itself at the commit the tests ran against (`docker/klipper/
README.md`), and `k1-pc` on top of it (`docker/Dockerfile`: numpy, the
linters, BusyBox).  The first build needs the network and takes a few
minutes, the images are 2.3 and 2.4 GB; after that nothing does.  Every
stage prints `RESULT OK` or `FAIL`.

## Stages

| Stage | What it checks |
|---|---|
| `lint` | Python 3.8 compatibility (vermin, target 3.8) and pyflakes on the plugin and the tests; the syntax of `install.sh` in dash, bash and BusyBox sh |
| `unit` | `test_*.py`: no Klipper needed. Profile limits and parsing, the models that turn measured points into tables, the table store, the link guard, the fingerprint, homing mute, fading, the C helper built against stub headers of the K1 Klipper's layout (`csk/`), the calibration and verification against synthetic responses |
| `install` | `docker/k1_install.py`: `install.sh` on a fake K1 (below) |
| `dicts` | builds the firmware dictionaries of the K1 boards (the other Klipper stages need them; built once per run) |
| `platform` | `docker/k1_platform.py`: Klipper in batch mode (`klippy.py -o`, no hardware) with the stock K1 printer config and an input shaper; the MCU step streams are decoded (`k1/` holds the G-code programs) |
| `smoke` | `docker/k1_smoke.py`: every `config/K1*/printer.cfg` of the K1 series Klipper loads with the plugin, homes and moves |
| `budget` | `docker/k1_budget.py`: the step data the correction needs on the K1's 230400 baud UART link, per toolhead speed and compression tolerance (README, Link budget) |
| `calib` | `docker/k1_calib.py` with `docker/fake_adxl345.py`: a calibration and a verification end to end with a fake accelerometer (below) |
| `detail` | `docker/k1_detail.py`: the steps around the first difference between the "on" and the "zero" run of one program (`PLATFORM=skp`) |

Only `lint`, `unit` and the shell syntax run in CI (`.github/workflows`);
the other stages need the K1 image.

## install: install.sh on a fake K1

No printer, no Klipper: a Klipper tree with the chelper headers of the
K1 series Klipper, a `printer.cfg` laid out like the real one (includes,
a macro with `[...]` in its body, a `SAVE_CONFIG` block at the end), a
stub in place of Klipper's Python that answers as a running Klipper
would (state, print job, the plugin's status), and a fake of
`/etc/init.d/S55klipper_service` that counts the restarts, starts a
"process" and plays the log lines and the answers of the next start.
`install.sh` runs with `/bin/sh`, bash and BusyBox's `sh` -- once with a
compiler, once with BusyBox's tools only and without one, as on the
printer -- and once as what `--host` runs on the printer (the pushed
copy for an install, a temporary copy for a check or `-u`).

Checked, per run (172 checks in all): the check before anything; an
install (link, the section before `SAVE_CONFIG`, one backup that is the
original, one restart, Klipper up with the plugin, the stamp); a second
install without restart; `-u` refused while a print runs, nothing
changed; `--force`; `-u` giving `printer.cfg` back byte for byte; a
start that fails with the plugin named in the log, and one after which
Klipper is gone: rolled back, as it was; a start that fails for another
reason: the plugin stays; a `Version` header the service script would
replace: refused, then `--force`; `--no-restart`; no numpy; no service
script; `--purge`; a section written by hand.

## On the printer itself

The unit tests need no Klipper and run on the printer with its own
Python, numpy and CPU.  Copy `phase_correction/` and `tests/` there, and
build the C harness of `test_phase_sk.py` and `test_fade.py` for the
K1's CPU the way `install.sh` builds the plugin's helper (same image,
same flags):

```bash
docker build -q -t phase-sk-mipsel-builder - <<'DOCKERFILE'
FROM debian:bookworm-slim
RUN apt-get update && apt-get install -y --no-install-recommends \
        gcc-mipsel-linux-gnu libc6-dev-mipsel-cross binutils-mipsel-linux-gnu \
    && rm -rf /var/lib/apt/lists/* \
    && mkdir -p /usr/mipsel-linux-gnu/include/gnu \
    && : > /usr/mipsel-linux-gnu/include/gnu/stubs-o32_hard_2008.h
DOCKERFILE
docker run --rm --user "$(id -u):$(id -g)" -e HOME=/tmp -v "$PWD:/pc:ro" -v "$PWD:/out" \
    phase-sk-mipsel-builder mipsel-linux-gnu-gcc -shared -fPIC -O2 \
    -ffp-contract=off -nostdlib -march=mips32r2 -mabi=32 -EL -mnan=2008 -mfp64 \
    -I /pc/tests/csk -o /out/harness.so /pc/tests/csk/harness.c
```

and on the printer:

```bash
PC_TEST_HARNESS=/path/to/harness.so /usr/share/klippy-env/bin/python \
    -W ignore -m unittest discover -s tests -p 'test_*.py'
```

Result on the K1 Max tested (Python 3.8.2, numpy 1.16.4): 268 tests, OK.
The tests use `numpy.random.RandomState`, not `default_rng`, because of
the numpy there.

## calib: a calibration against a known motor error

Klipper's batch mode has no accelerometer, so the stage puts a fake
ADXL345 in place of the real module (`docker/fake_adxl345.py`; everything
else of the module stays).  Its samples are computed from what the
steppers really did: the fake reads the times of the steps from the step
queue's history, fits a line to the cruise and takes each step's residual
as the shift the plugin commands (a correction shifts *when* a step
lands, and nothing else), and adds a motor error that the calibration
does not know: per motor, per direction and with a phase lag over speed.

So the calibration's probes change the "measurements" only if the wrapper
really moved the steps, through Klipper's planning, the wrapper, the
step compression and the step history; the lock-in, the fits and the
models of the plugin then have to find the error.  Checked after the
run: the profile holds tables of about the size of the error for both
motors, and the verification reports at most 30 % of the motor vibration
left per motor and no more vibration in the whole band.

Result on the K1 config (K1, TMC2226): 94 of 94 and 92 of 94 points
corrected, motor vibration -92 % and -91 %, all vibration -49 % and
-59 %; Klipper peaks at 88 MB of memory in all (calibration and
verification).  `VERBOSE=1` prints the per-speed cells and the spectra,
`FAKE_DEBUG=1` what the fake read back per stroke.

The stage also runs on a printer itself, against that printer's Klipper
and CPU (no motion: batch mode): `REUSE_C_HELPER=1` keeps the shipped
`c_helper.so` and the pushed `phase_sk-<hash>.so`; `SRC`, `PC`, `DICTS`
and `WORK` (a directory on a disk) name the K1 series Klipper, a checkout
with the plugin and this file's neighbour `fake_adxl345.py`, the firmware
dictionaries and the work directory.  `K1_CALIB_CFG` is a JSON file
`{section: {option: value}}` that brings the stock config closer to a
user's, `K1_CALIB_GCODE` a file of G-code that goes before the
calibration (a `G28`), `K1_CALIB_CMD` replaces the calibration command
(for a short sweep), `CALIB_ONLY=1` leaves out the verification.

## platform: what is compared

Each program `k1/t_<name>.gcode` runs four times:

| run | |
|---|---|
| `on` | the plugin with the correction on (tables set by `PHASE_CORRECTION_TABLE`, a fixed angle reference by `PHASE_CORRECTION_REF`) |
| `zero` | the same with all table magnitudes 0: attached, flushed and compressed like `on`, only without a shift, so `on - zero` is the correction alone |
| `off` | the same G-code with ENABLE replaced by DISABLE |
| `stock` | a config without `[phase_correction]`, the plugin's commands replaced by `M400` |

Checked per stepper:

* **`off` is bit-identical to `stock`** (step clocks and directions).
* `on` and `zero` have the same net travel.
* The step streams of `on` and `zero` can be aligned stretch by stretch
  (same directions, lengths within two steps); a stretch of at most four
  steps may stay unpaired on either side: the correction is finer than a
  microstep and takes one step further out and one more back at a slow
  turnaround, or a step lands here or there during a diagonal move on
  which the motor nominally stands still.
* Over the aligned steps `on - zero` has an rms of at least 1 µs (for
  `stock`, no commands: the streams are identical), with a mean of about
  zero per stretch.
* Steps stay in order in every run.

`home` (K1 homing: `G28 X Y`, `M84`, `G28 X`) and `fm` (`FORCE_MOVE`) are
checked within each run only (steps in order): batch mode takes the print
time after a homing or a long flush from the wall clock.

Klipper's batch mode can exit before a large output file is written
completely; a truncated file is detected and the run repeated.

## Environment

`K1_DIR=<checkout>` tests that working tree of the K1 series Klipper
instead of the copy in the image; `K1_IMAGE`, `PC_IMAGE` (see `k1.sh`);
`MODEL` (default
`K1_CR4CU220812S12`), `PLATFORM` (programs of the `platform` stage, or
the program of `detail`), `K1_MCU`, `K1_NOZ`, `K1_BED` (boards whose
firmware dictionaries are built; defaults as in the K1 series Klipper's
own `docker/test-plugins.sh`).
