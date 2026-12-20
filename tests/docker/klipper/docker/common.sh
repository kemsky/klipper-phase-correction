# Shared helpers for build-fw.sh and test-plugins.sh (sourced, not executed).

SRC_DIR=${SRC_DIR:-/src}
JOBS=${JOBS:-$(nproc)}

# The parts of the tree needed to build the firmware and to run klippy.
# Everything else (docs, gcodes, fw, .git, ...) is left out of the copy.
BUILD_PARTS="Makefile src lib scripts tool klippy config test"

# Copy the build-relevant parts of $SRC_DIR into a scratch directory and set
# BUILD_DIR to its path (not echoed: in a "$(...)" substitution the EXIT trap
# below would fire in the subshell and delete the directory right away).
# Firmware is built there, because "make distclean" deletes out/ and .config:
# this way a build never wipes what is in the working tree, and the test runs
# do not leave c_helper.so / __pycache__ behind in it either. Only results
# are copied back into $SRC_DIR/out.
# Set KEEP_BUILD=1 to keep the scratch tree (its location is printed on stderr).
make_build_tree() {
    BUILD_DIR=$(mktemp -d /tmp/klipper-build.XXXXXX)
    tar -C "$SRC_DIR" --exclude=__pycache__ -cf - $BUILD_PARTS | tar -C "$BUILD_DIR" -xf -
    if [ "${KEEP_BUILD:-0}" = 1 ]; then
        echo "Keeping build tree: $BUILD_DIR" >&2
    else
        trap "rm -rf '$BUILD_DIR'" EXIT
    fi
}

# Print the last lines of a log file, to show why something failed. Like the
# rest of the task reports this goes to stdout: stdout and stderr are separate
# streams for docker, which would interleave them unpredictably in a log.
show_log_tail() {
    echo "--- last lines of $1:"
    tail -n "${2:-30}" "$1"
}

# Show why a "make" log failed: with parallel jobs the error is rarely at the
# end, so print the error lines when there are any, and the end otherwise.
show_build_errors() {
    local errors
    errors=$(grep -E "error:|Error [0-9]|undefined reference|overflowed by|No such file" "$1" \
             | head -n 10 || true)
    if [ -n "$errors" ]; then
        echo "--- errors in $1:"
        echo "$errors"
    else
        show_log_tail "$1" 15
    fi
}
