#!/bin/bash
# Test the K1 edition in the Docker image of the K1 series Klipper (Python
# 3.8, as on the printer; see tests/docker/klipper/Dockerfile).  Nothing
# needs the network once the two images exist.
#
#   tests/k1.sh [stage ...]
#   stages: dicts lint unit install platform smoke budget calib detail
#            (default: all but dicts and detail; see docker/entry.sh)
#     dicts     firmware dictionaries of the K1 boards (the Klipper stages
#               need them; built once per run)
#     lint      Python 3.8 compatibility, pyflakes, the shell syntax
#     unit      the unit tests (tests/test_*.py)
#     install   install.sh on a fake K1, with BusyBox's sh
#     platform  Klipper in batch mode with a real K1 config: correction off
#               is bit-identical to stock, on has an effect (tests/k1/)
#     smoke     every config/K1*/printer.cfg loads with the plugin
#     budget    step data the correction needs on the K1's 230400 baud link
#     calib     a calibration and a verification with a fake accelerometer
#     detail    the steps around the first difference, on vs zero
#
#   K1_DIR    a checkout of the K1 series Klipper to test instead of the
#             copy in the image (it is mounted at /src); default: none
#   K1_IMAGE  the image of the K1 series Klipper (default k1-klipper).  It
#             is built from tests/docker/klipper if it does not exist; the
#             first build needs the network.  Built anew (another K1_KLIPPER,
#             see that Dockerfile)?  Remove PC_IMAGE too, so that it is
#             rebuilt on top of it:  docker rmi k1-pc
#   PC_IMAGE  test image built on top of it (default k1-pc)
#   PLATFORM  programs of the platform stage (default: all in tests/k1/)
#   MODEL=    etc. are passed through to the stages (k1_platform.py)
set -eu
here=$(cd "$(dirname "$0")/.." && pwd)
K1_DIR=${K1_DIR:-}
K1_IMAGE=${K1_IMAGE:-k1-klipper}
PC_IMAGE=${PC_IMAGE:-k1-pc}
mount=()
if [ -n "$K1_DIR" ]; then
    K1_DIR=$(realpath "$K1_DIR")
    if [ ! -d "$K1_DIR/klippy" ] || [ ! -d "$K1_DIR/config" ]; then
        echo "no K1 series Klipper checkout at $K1_DIR (set K1_DIR=)" >&2
        exit 2
    fi
    mount=(-v "$K1_DIR:/src:ro")
fi
docker image inspect "$K1_IMAGE" >/dev/null 2>&1 \
    || docker build -t "$K1_IMAGE" "$here/tests/docker/klipper"
docker image inspect "$PC_IMAGE" >/dev/null 2>&1 \
    || docker build -t "$PC_IMAGE" -f "$here/tests/docker/Dockerfile" \
        "$here/tests/docker"
# The test image's own entry point (that of the K1 series Klipper) is
# replaced: it wants to drop root's privileges itself and prints a note
# about "sources baked into the image" when it cannot recognise the bind
# mount.  entry.sh runs as the user who calls this, so nothing in the
# working tree becomes root's.
exec docker run --rm --network none --entrypoint /bin/bash \
    --user "$(id -u):$(id -g)" -e HOME=/tmp \
    -e PLATFORM -e MODEL -e DICTS -e K1_MCU -e K1_NOZ -e K1_BED \
    -e VERBOSE -e FAKE_DEBUG -e CALIB_TIMEOUT \
    ${mount[@]+"${mount[@]}"} -v "$here:/pc" "$PC_IMAGE" \
    /pc/tests/docker/entry.sh "$@"
