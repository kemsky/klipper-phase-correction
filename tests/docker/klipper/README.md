# The image of the K1 series Klipper

The `Dockerfile` here builds an image with the cross toolchains, klippy's
Python environment (Python 3.8, as on the printer) and scripts that build
the K1 firmware and test the klippy plugins of Creality's K1 series
Klipper.  It fetches that Klipper itself, so nothing else is needed:

    docker build -t k1-klipper tests/docker/klipper

The first build needs the network (Debian, PyPI, GitHub) and takes a few
minutes; the image is 2.3 GB.  It takes Creality's K1 series Klipper at
commit `e09f36e6` (2025-12-13), the one the tests of this repository ran
against.  `--build-arg K1_KLIPPER=<commit|tag|branch>` takes another one,
`--build-arg K1_REPOSITORY=<url>` another repository.

The tests of this repository (`tests/k1.sh`) use the image: without
`K1_DIR=` against the copy in it, with `K1_DIR=<checkout>` against that
working tree.

Mount a working tree at `/src`, so that results land in `out/` and belong
to your user.  Neither task needs network access:

    docker run --rm --network none -v "$PWD:/src" k1-klipper build    # all K1 firmware -> out/firmware
    docker run --rm --network none -v "$PWD:/src" k1-klipper build K1_mcu0_110_G32 K1_noz0_110_G30
    docker run --rm --network none -v "$PWD:/src" k1-klipper test     # plugin tests, logs in out/test
    docker run --rm --network none -v "$PWD:/src" k1-klipper test tmc # only test/klippy/tmc.test
    docker run --rm -it -v "$PWD:/src" k1-klipper menuconfig K1_mcu0_110_G32   # then: ... k1-klipper make
    docker run --rm -it -v "$PWD:/src" k1-klipper shell               # anything else

`build` produces, per board, `<hw version>-<fw version>.bin` as the printer's
updater expects (for example `mcu0_110_G32-mcu0_004_000.bin`), plus the `.elf`,
`.hex` and `.dict` of the same build.

`test` imports every module in `klippy/extras` and `klippy/kinematics`, builds
the MCU dictionaries for `test/configs`, runs `test/klippy/*.test` against them
and finally loads every `config/K1*/printer.cfg` with dictionaries built from
the K1 firmware, pushing a few gcode commands through.  That last step is what
checks the Creality plugins (`prtouch_v2`, `fan_feedback`, `custom_macro`, ...)
against the firmware commands they use.  `test` exits non-zero only for
failures that the K1 series Klipper does not have as shipped; those are listed
separately as "does not build as shipped" and "known failures as shipped".

Any other command runs in `/src`, for example `docker run --rm -v "$PWD:/src"
k1-klipper make`.  `docker run --rm k1-klipper help` shows all commands.
