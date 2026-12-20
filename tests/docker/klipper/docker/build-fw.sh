#!/usr/bin/env bash
# Build K1 series firmware images (runs inside the k1-klipper container).
#
#   build-fw.sh [TARGET ...]
#
# TARGET is a board name from src/configs (for example K1_mcu0_110_G32, with
# or without the _defconfig suffix). Without arguments every K1_* board is
# built, one after another, the same way scripts/ci-build.sh does it.
#
# The results of every target are collected in OUT_DIR (out/firmware by
# default), named "<hw version>-<fw version>" as the printer's updater
# expects (e.g. mcu0_110_G32-mcu0_004_000.bin):
#   .bin    flashable image, CRC16 and length stamped by tool/host_crc16.c
#   .elf    same build with symbols, for addr2line / gdb
#   .hex    Intel hex of the same image
#   .dict   MCU protocol dictionary consumed by klippy
set -euo pipefail

. "$(dirname "$0")/common.sh"

OUT_DIR=${OUT_DIR:-$SRC_DIR/out/firmware}

if [ $# -eq 0 ]; then
    set -- $(cd "$SRC_DIR/src/configs" && ls K1_*_defconfig | sed 's/_defconfig$//')
fi

# Validate every target before building anything.
for target in "$@"; do
    name=${target%_defconfig}
    if [ ! -f "$SRC_DIR/src/configs/${name}_defconfig" ]; then
        echo "Unknown target '$target'. Available:" >&2
        ls -d "$SRC_DIR"/src/configs/*_defconfig | sed 's#.*/##; s/_defconfig$//; s/^/  /' >&2
        exit 1
    fi
done

make_build_tree
cd "$BUILD_DIR"

failed=()
for target in "$@"; do
    name=${target%_defconfig}
    echo "==> Building $name"
    if ! {
        make distclean && cp "src/configs/${name}_defconfig" .config \
            && make olddefconfig && make -j"$JOBS"
    }; then
        failed+=("$name")
        continue
    fi

    # The Makefile copies klipper.bin to "<board_hw_version>-<board_fw_version>.bin"
    mkdir -p "$OUT_DIR"
    for bin in out/*.bin; do
        [ "$bin" != out/klipper.bin ] || continue
        stem=${bin#out/}
        stem=${stem%.bin}
        cp "$bin" "$OUT_DIR/"
        cp out/klipper.dict "$OUT_DIR/$stem.dict"
        cp out/klipper.elf "$OUT_DIR/$stem.elf"
        cp out/klipper.hex "$OUT_DIR/$stem.hex"
    done
done

echo
echo "Firmware images in $OUT_DIR:"
ls -l "$OUT_DIR"/*.bin
if [ ${#failed[@]} -ne 0 ]; then
    echo "FAILED: ${failed[*]}" >&2
    exit 1
fi
