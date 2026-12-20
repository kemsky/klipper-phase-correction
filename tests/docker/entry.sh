#!/bin/bash
# Runs in the test image (tests/k1.sh): the K1 series Klipper is at /src,
# the plugin at /pc.  Stages (arguments, default: all):
#   dicts     firmware dictionaries of the K1 boards (built once per run)
#   lint      Python 3.8 compatibility (vermin) and pyflakes
#   unit      the unit tests (tests/test_*.py); no Klipper needed
#   platform  stock equivalence and the correction's effect (batch mode)
#   smoke     every config/K1*/printer.cfg loads with the plugin
#   budget    step data the correction needs on the K1's 230400 baud link
#   calib     a calibration and a verification end to end, with a fake
#             accelerometer that computes its samples from the steps made
#   detail    the steps around the first differing direction, on vs zero
#   install   install.sh on a fake K1 (BusyBox sh there too): the section
#             before SAVE_CONFIG, -u, the restart guards, rollbacks
# Every stage prints RESULT OK or FAIL; the exit code is non-zero on a
# failure.
set -u
export PYTHONDONTWRITEBYTECODE=1
. /usr/local/bin/common.sh               # JOBS, make_build_tree (of the image)
SRC_DIR=/src
DICTS=${DICTS:-/tmp/k1-dicts}
K1_MCU=${K1_MCU:-K1_mcu0_110_G32}
K1_NOZ=${K1_NOZ:-K1_noz0_110_G30}
K1_BED=${K1_BED:-K1_bed0_110_G21}
export DICTS K1_MCU K1_NOZ K1_BED

dicts() {
    local pair
    for d in "$K1_MCU" "$K1_NOZ" "$K1_BED" linuxprocess; do
        [ -f "$DICTS/$d.dict" ] || break
        return 0
    done
    make_build_tree
    cd "$BUILD_DIR"
    mkdir -p "$DICTS"
    for pair in "src/configs/${K1_MCU}_defconfig $K1_MCU" \
                "src/configs/${K1_NOZ}_defconfig $K1_NOZ" \
                "src/configs/${K1_BED}_defconfig $K1_BED" \
                "test/configs/linuxprocess.config linuxprocess"; do
        set -- $pair
        if make distclean >/dev/null 2>&1 && cp "$1" .config \
                && make olddefconfig >/dev/null 2>&1 \
                && make -j"$JOBS" >"$DICTS/$2.log" 2>&1 \
                && cp out/klipper.dict "$DICTS/$2.dict"; then
            echo "    $2"
        else
            echo "    FAIL building $2"
            tail -5 "$DICTS/$2.log"
            return 1
        fi
    done
}

rc=0
stages=${*:-"lint unit install dicts platform smoke budget calib"}
for s in $stages; do
    echo "==> $s"
    case $s in
        dicts)
            dicts || rc=1 ;;
        lint)
            (cd /pc && vermin --no-tips -q=vv --eval-annotations \
                    -t=3.8- phase_correction/*.py \
                && python -m pyflakes phase_correction/*.py \
                    tests/docker/*.py tests/*.py tests/_pc.py \
                && sh -n install.sh && bash -n install.sh \
                && busybox sh -n install.sh) || rc=1 ;;
        unit)
            (cd /pc && python -W ignore -m unittest discover -s tests \
                    -p 'test_*.py') || rc=1 ;;
        install)
            python /pc/tests/docker/k1_install.py || rc=1 ;;
        platform)
            dicts && (cd /pc && python tests/docker/k1_platform.py \
                    ${PLATFORM:-}) || rc=1 ;;
        smoke)
            dicts && python /pc/tests/docker/k1_smoke.py || rc=1 ;;
        budget)
            dicts && python /pc/tests/docker/k1_budget.py || rc=1 ;;
        calib)
            dicts && python /pc/tests/docker/k1_calib.py || rc=1 ;;
        detail)
            dicts && (cd /pc && python tests/docker/k1_detail.py \
                    ${PLATFORM:-skp}) || rc=1 ;;
        *)
            echo "unknown stage $s: lint unit install dicts platform smoke budget calib detail"
            rc=1 ;;
    esac
done
echo "RESULT $([ $rc = 0 ] && echo OK || echo FAIL) (tests/k1.sh $*)"
exit $rc
