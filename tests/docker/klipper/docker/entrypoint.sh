#!/usr/bin/env bash
# Entry point of the k1-klipper image: maps the task names onto the scripts in
# /usr/local/bin and runs everything else as a command in /src.
#
# When started as root on a bind-mounted working tree, the process drops to
# the owner of that tree, so that files created in it (out/, .config, ...)
# belong to the user who ran docker instead of to root.
set -euo pipefail

SRC_DIR=${SRC_DIR:-/src}

usage() {
    cat <<EOF
K1 series Klipper build/test image

Usage: docker run --rm [-it] [-v \$PWD:$SRC_DIR] k1-klipper COMMAND [ARGS]

  build [TARGET ...]   Build K1 firmware -> out/firmware/<hw>-<fw>.{bin,elf,hex,dict}
                       TARGET is a board from src/configs (default: all K1_*)
  test [TEST ...]      Test the klippy plugins: import test, dictionaries for
                       test/configs, test/klippy/*.test, config/K1*/printer.cfg
                       TEST limits this to test/klippy/<TEST>.test files
  menuconfig TARGET    Edit a board config (src/configs/TARGET_defconfig), then
                       build it with "make"
  shell                Start a shell in $SRC_DIR
  help                 Show this help

Anything else is run as a command in $SRC_DIR, e.g. "make", "make menuconfig",
"python klippy/klippy.py --import-test".

Sources are in $SRC_DIR: the copy baked into the image, or the working tree
mounted there. Environment: JOBS (parallel make jobs), KEEP_BUILD=1 (keep the
scratch tree a task builds in), K1_MCU/K1_NOZ/K1_BED (boards whose firmware
dictionaries the K1 configs are tested against).
EOF
}

list_boards() {
    ls -d "$SRC_DIR"/src/configs/*_defconfig | sed 's#.*/##; s/_defconfig$//; s/^/  /' >&2
}

# Drop root privileges and run this script again as the owner of $SRC_DIR.
drop_to_tree_owner() {
    [ "$(id -u)" = 0 ] || return 0          # started with "docker run --user"
    mountpoint -q "$SRC_DIR" || return 0    # baked-in copy: root-owned anyway
    local uid gid
    uid=$(stat -c %u "$SRC_DIR")
    gid=$(stat -c %g "$SRC_DIR")
    [ "$uid" != 0 ] || return 0
    # Hand the terminal over, otherwise menuconfig and the shell cannot use it.
    if [ -t 0 ]; then
        chown "$uid:$gid" "$(readlink -f /dev/stdin)" 2>/dev/null || true
    fi
    export HOME=/tmp/home-$uid
    mkdir -p "$HOME"
    chown "$uid:$gid" "$HOME"
    exec setpriv --reuid="$uid" --regid="$gid" --clear-groups "$0" "$@"
}

require_tty() {
    [ -t 0 ] || { echo "'$1' needs a terminal: run docker with -it" >&2; exit 1; }
}

drop_to_tree_owner "$@"
# Without a passwd entry (docker run --user ...) HOME may be missing or "/".
if [ "$(id -u)" != 0 ] && { [ -z "${HOME:-}" ] || [ ! -w "$HOME" ]; }; then
    export HOME=/tmp
fi

cmd=${1:-help}
if [ $# -gt 0 ]; then
    shift
fi

case "$cmd" in
    help|-h|--help)
        usage
        exit 0
        ;;
esac

cd "$SRC_DIR"
if ! mountpoint -q "$SRC_DIR"; then
    echo "Note: using the sources baked into the image, results stay inside the container." >&2
    echo "      Mount the working tree with -v \$PWD:$SRC_DIR to build local changes." >&2
fi

case "$cmd" in
    build)
        build-fw.sh "$@"
        ;;
    test)
        test-plugins.sh "$@"
        ;;
    menuconfig)
        require_tty menuconfig
        name=${1:-}
        name=${name%_defconfig}
        if [ -z "$name" ] || [ ! -f "src/configs/${name}_defconfig" ]; then
            echo "menuconfig needs a TARGET, one of:" >&2
            list_boards
            exit 1
        fi
        # Not "make distclean": that would also delete out/, with the results
        # of earlier "build" and "test" runs in it. Dropping .config is enough,
        # the Makefile rebuilds whatever the new configuration affects.
        rm -f .config .config.old
        cp "src/configs/${name}_defconfig" .config
        make olddefconfig
        make menuconfig
        echo "Configuration saved in $SRC_DIR/.config. Build it with: docker run --rm [-v \$PWD:$SRC_DIR] k1-klipper make"
        ;;
    shell)
        require_tty shell
        exec bash
        ;;
    *)
        exec "$cmd" "$@"
        ;;
esac
