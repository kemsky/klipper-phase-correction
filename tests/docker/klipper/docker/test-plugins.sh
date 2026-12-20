#!/usr/bin/env bash
# Test the klippy host modules ("plugins"), runs inside the k1-klipper container.
#
#   test-plugins.sh [TEST ...]
#
# Everything runs in a scratch copy of the tree (see common.sh); results end
# up in out/test. The steps:
#   1. import test: every module in klippy/extras and klippy/kinematics
#   2. data dictionaries for test/configs/*.config (the MCU protocol of each
#      kind of board the tests can emulate)
#   3. the regression tests in test/klippy/*.test, run against those dictionaries
#   4. every config/K1*/printer.cfg loaded against dictionaries built from the
#      K1 firmware, pushing a few gcode commands through: this is what checks
#      the Creality plugins (prtouch_v2, fan_feedback, custom_macro, ...) and
#      the firmware commands they use against each other
#
# The exit code is non-zero when something fails that this repository does not
# fail as shipped; those known failures are listed separately (see
# KNOWN_BROKEN and known_failure), so that they do not hide new regressions.
#
# With TEST arguments only those test/klippy files are run in step 3 (a bare
# name gets ".test" appended, shell patterns are allowed: "tmc", "*.test"),
# with the dictionaries of the last full run.
# The dictionaries for step 4 come from these boards (names as in src/configs):
K1_MCU=${K1_MCU:-K1_mcu0_110_G32}
K1_NOZ=${K1_NOZ:-K1_noz0_110_G30}
K1_BED=${K1_BED:-K1_bed0_110_G21}
set -euo pipefail

. "$(dirname "$0")/common.sh"

OUT_DIR=$SRC_DIR/out/test
DICT_DIR=$OUT_DIR/dict
LOG_DIR=$OUT_DIR/log
K1_DIR=$OUT_DIR/k1
# klippy on an emulated MCU has no sensor data to wait for, and a klippy that
# dies from an uncaught exception never exits (its logger thread keeps
# running), so no single run may take longer than this.
RUN_TIMEOUT=${RUN_TIMEOUT:-120}

# Test configs that do not build in this repository as shipped. They are
# reported, but do not fail this run; the klippy tests needing their
# dictionaries are reported as skipped. Details in out/test/log/<name>.log.
#   AVR, lpc176x, rp2040, hostsimulator: src/Makefile compiles src/prtouch_v2.c
#       for every board with GPIO, and that file needs ARM board headers
#   same70q20b, stm32h743 (Cortex-M7):   src/generic/armcm_boot.c uses NVIC->IPR,
#       which the vendored CMSIS header does not define
#   stm32f031:                           the firmware does not fit in flash
KNOWN_BROKEN=${KNOWN_BROKEN_CONFIGS:-"at90usb1286 atmega1280 atmega1284p atmega2560 atmega328 atmega644p hostsimulator lpc176x rp2040 same70q20b stm32f031 stm32h743"}

failed=()
import_ok=1
n_dict_ok=0
n_dict_failed=0
n_dict_broken=()
n_dict_no_toolchain=()
n_test_ok=0
n_test_skipped=()
missing_dicts=()
n_test_known=0
known_failures=()
n_k1_ok=0
n_k1_known=0
n_k1_fail=0

make_build_tree
cd "$BUILD_DIR"
mkdir -p "$LOG_DIR"

# The repository ships a prebuilt klippy/chelper/c_helper.so for MIPS. klippy
# only rebuilds it when the sources are newer, which is never the case in a
# fresh copy, so remove it and compile it for this machine here; nothing can
# run without it, and this keeps the compiler warnings out of the test output.
rm -f klippy/chelper/c_helper.so
echo "==> Building klippy C helper"
if python klippy/chelper/__init__.py >"$LOG_DIR/c_helper.log" 2>&1; then
    echo "    ok"
else
    show_build_errors "$LOG_DIR/c_helper.log"
    echo "FAILED: klippy C helper, see $LOG_DIR/c_helper.log"
    exit 1
fi

# build_dict <config file> <dict file> <log file>
build_dict() {
    make distclean && cp "$1" .config && make olddefconfig && make -j"$JOBS" \
        && cp out/klipper.dict "$2"
}

# cross_prefix <config file>: toolchain prefix of the MCU architecture
cross_prefix() {
    if grep -q '^CONFIG_MACH_AVR=y' "$1"; then echo avr-
    elif grep -q '^CONFIG_MACH_PRU=y' "$1"; then echo pru-
    elif grep -qE '^CONFIG_MACH_(LINUX|SIMU)=y' "$1"; then echo ''
    else echo arm-none-eabi-
    fi
}

# known_failure <klippy output or log>: say why klippy failed "as shipped", if
# it is one of the failures this repository produces without any change:
#   trsync  klippy/mcu.py hands the negative message tag of the "trsync_state"
#           response to a uint32_t argument of the C helper, which cffi
#           rejects on Python 3. Hits every config with a real endstop or
#           probe on a firmware with 96 or more commands. Upstream Klipper
#           meanwhile uses non-negative message ids; the K1 configs are not
#           affected because they home with virtual endstops.
known_failure() {
    if grep -q 'trdispatch_mcu_alloc' "$1" \
            && grep -q "OverflowError: can't convert negative number to unsigned" "$1"
    then
        echo trsync
    fi
}

# run_klippy <log file> <detail file> <evidence file> <command...>: run one
# klippy test with a timeout, appending the command output to the log file.
# Returns 0 when it passed, 1 when it failed as shipped (run_known then says
# why; found in the evidence file, "-" for the command output) and 2 when it
# failed unexpectedly (the output is then also appended to the detail file,
# unless that is "-").
run_klippy() {
    local log=$1 det=$2 evidence=$3 out rc
    shift 3
    out=$(mktemp)
    run_known=
    rc=0
    timeout "$RUN_TIMEOUT" "$@" >"$out" 2>&1 || rc=$?
    cat "$out" >>"$log"
    if [ $rc -ne 0 ]; then
        if [ "$evidence" = - ]; then
            evidence=$out
        fi
        run_known=$(known_failure "$evidence") || true
        if [ -n "$run_known" ]; then
            rc=1
        else
            rc=2
            [ "$det" = - ] || cat "$out" >>"$det"
        fi
    fi
    rm -f "$out"
    return $rc
}

# build_dict_or_report <config file> <name>
build_dict_or_report() {
    local cfg=$1 name=$2
    if build_dict "$cfg" "$DICT_DIR/$name.dict" >"$LOG_DIR/$name.log" 2>&1; then
        echo "    ok   $name"
        n_dict_ok=$((n_dict_ok + 1))
        return 0
    fi
    case " $KNOWN_BROKEN " in
        *" $name "*)
            echo "    --   $name (does not build as shipped)"
            n_dict_broken+=("$name")
            ;;
        *)
            echo "    FAIL $name"
            show_build_errors "$LOG_DIR/$name.log"
            n_dict_failed=$((n_dict_failed + 1))
            failed+=("dict $name")
            ;;
    esac
    return 1
}

# build_all_dicts: step 2
build_all_dicts() {
    echo "==> Building data dictionaries for test/configs"
    mkdir -p "$DICT_DIR" "$LOG_DIR"
    rm -f "$DICT_DIR"/*.dict
    local cfg name prefix
    for cfg in test/configs/*.config; do
        name=$(basename "$cfg" .config)
        prefix=$(cross_prefix "$cfg")
        if [ -n "$prefix" ] && ! command -v "${prefix}gcc" >/dev/null; then
            n_dict_no_toolchain+=("$name")
            continue
        fi
        build_dict_or_report "$cfg" "$name" || true
    done
}

# select_test <test file>: print the test file(s) to run. It follows the
# parsing of scripts/test_klippy.py: a DICTIONARY line either precedes the
# CONFIG lines it belongs to (printers.test) or follows its CONFIG line (all
# other files). Printed on stdout, one item per line:
#   the file itself            when it can run as is
#   "SKIP: <dictionaries>"     when every config in it needs a dictionary
#                              that does not exist
#   "NOTE ..." and file names  for a file with several configs, whose configs
#                              without dictionary are left out: one file in
#                              test/filtered per remaining config (same depth
#                              as test/klippy, so relative paths still work),
#                              so that one failing config does not hide the rest
select_test() {
    python3 - "$DICT_DIR" "test/filtered/$(basename "$1")" "$1" <<'EOF'
import os, sys
dictdir, filtered, fname = sys.argv[1:]

def words(line):
    return line.split('#', 1)[0].split()

def missing_of(w):
    names = [v.split('=', 1)[-1] for v in w[1:]]
    return [n for n in names if not os.path.exists(os.path.join(dictdir, n))]

lines = open(fname).readlines()
first_config = next((l for l in lines if words(l)[:1] == ['CONFIG']), None)
first_dict = next((l for l in lines if words(l)[:1] == ['DICTIONARY']), None)
dict_precedes = (first_config is not None and first_dict is not None
                 and lines.index(first_dict) < lines.index(first_config))

header, blocks, block = [], [], None
pending, state = [], []         # DICTIONARY lines waiting for their CONFIG, and
for line in lines:              # the missing dictionaries they name
    w = words(line)
    if w[:1] == ['CONFIG']:
        block = {'lines': [line], 'pre': pending, 'missing': list(state)}
        pending = []
        blocks.append(block)
    elif w[:1] == ['DICTIONARY']:
        if dict_precedes:
            pending.append(line)
            state = missing_of(w)
        elif block is None:
            header.append(line)
        else:
            block['lines'].append(line)
            block['missing'] += missing_of(w)
    elif block is None:
        header.append(line)
    else:
        block['lines'].append(line)

kept = [b for b in blocks if not b['missing']]
dropped = len(blocks) - len(kept)
if blocks and not kept:
    print("SKIP: %s" % ' '.join(sorted({m for b in blocks for m in b['missing']})))
elif len(blocks) <= 1:
    print(fname)
else:
    print("NOTE %s: %d of %d configs skipped, their boards do not build"
          % (os.path.basename(fname), dropped, len(blocks)))
    current = None
    for b in blocks:
        if b['pre']:
            current = b['pre'][-1]
        if b['missing']:
            continue
        cfg = os.path.basename(words(b['lines'][0])[1])
        part = "%s--%s" % (filtered, cfg)
        with open(part, 'w') as f:
            f.writelines(header)
            if dict_precedes:
                f.write(current)
            f.writelines(b['lines'])
        print(part)
EOF
}

# run_klippy_tests <test files>: step 3
run_klippy_tests() {
    echo "==> test/klippy"
    local test name selected part label det
    local n_ok n_known n_fail run_known rc out
    local -a known
    mkdir -p test/filtered "$LOG_DIR"
    # Relative references such as "CONFIG linuxtest.cfg" or "GCODE move.gcode"
    cp test/klippy/*.cfg test/klippy/*.gcode test/filtered/ 2>/dev/null || true
    for test in "$@"; do
        name=${test#test/klippy/}
        selected=$(select_test "$test") || selected=$test
        case $selected in
            SKIP:*)
                n_test_skipped+=("$name")
                read -r -a dicts <<< "${selected#SKIP:}"
                missing_dicts+=("${dicts[@]}")
                continue
                ;;
            NOTE*)
                echo "    ${selected%%$'\n'*}"
                selected=${selected#*$'\n'}
                ;;
        esac
        n_ok=0
        n_known=0
        n_fail=0
        known=()
        det=$(mktemp)
        while read -r part; do
            [ -n "$part" ] || continue
            label=${part#test/filtered/$name--}
            out=$(mktemp)
            rc=0
            run_klippy "$LOG_DIR/$name.log" "$out" - \
                    python scripts/test_klippy.py -d "$DICT_DIR" "$part" || rc=$?
            case $rc in
                0)
                    n_ok=$((n_ok + 1))
                    ;;
                1)
                    n_known=$((n_known + 1))
                    case " ${known[*]} " in
                        *" $run_known "*) ;;
                        *) known+=("$run_known") ;;
                    esac
                    ;;
                *)
                    echo "-------- unexpected failure in $label:" >>"$det"
                    cat "$out" >>"$det"
                    n_fail=$((n_fail + 1))
                    ;;
            esac
            rm -f "$out"
        done < <(printf '%s\n' "$selected")
        if [ $n_fail -ne 0 ]; then
            echo "    FAIL $name ($n_ok passed, $n_known known failures as shipped, $n_fail failed)"
            cat "$det"
            failed+=("$name")
        else
            if [ $n_known -ne 0 ]; then
                echo "    ok   $name ($n_ok passed, $n_known known failures as shipped: ${known[*]})"
                n_test_known=$((n_test_known + n_known))
                known_failures+=("${known[@]}")
            else
                echo "    ok   $name"
            fi
            n_test_ok=$((n_test_ok + 1))
        fi
        rm -f "$det"
    done
}

# show_errors <klippy log>: the ERROR/WARNING lines without their timestamp,
# each followed by the message line of the exception that was logged with it.
show_errors() {
    awk '
        /^\[(ERROR|WARNING)\]/ {
            sub(/^\[[A-Z]+\] [0-9-]+ [0-9:,]+ \[root\] /, "")
            print
            ctx = 60
            next
        }
        /^\[[A-Z]+\]/ { ctx = 0; next }
        ctx > 0 && /^[A-Za-z_.]*([Ee]rror|[Ee]xception):/ { ctx = 0; print "  " $0; next }
        ctx > 0 { ctx-- }
    ' "$1" | cut -c1-200
}

# test_k1_configs: step 4
test_k1_configs() {
    local board cfg name log detail last_detail= last_name=
    echo "==> Building K1 firmware dictionaries ($K1_MCU, $K1_NOZ, $K1_BED)"
    for board in $K1_MCU $K1_NOZ $K1_BED; do
        if [ ! -f "src/configs/${board}_defconfig" ]; then
            echo "    FAIL $board (no src/configs/${board}_defconfig)"
            failed+=("dict $board")
        elif build_dict "src/configs/${board}_defconfig" "$DICT_DIR/$board.dict" \
                >"$LOG_DIR/$board.log" 2>&1; then
            echo "    ok   $board"
        else
            echo "    FAIL $board"
            show_build_errors "$LOG_DIR/$board.log"
            failed+=("dict $board")
        fi
    done
    echo "==> K1 printer configs (config/K1*/printer.cfg)"
    mkdir -p "$K1_DIR"
    # Commands that need no feedback from real hardware: reporting, sensorless
    # X/Y homing, XY moves, heaters, fans and macros. Z is left alone: homing
    # it needs the prtouch sensor, and klippy refuses to move an unhomed axis.
    local gcode=test/k1-smoke.gcode
    cat > "$gcode" <<'EOF'
M115
M105
G28 X Y
G1 X50 Y50 F3000
M104 S200
M140 S60
M106 S255
M107
M204 S3000
M900 K0.04
M117 k1-klipper plugin test
M104 S0
M140 S0
G1 X110 Y110 F3000
M84
EOF
    for cfg in "$SRC_DIR"/config/K1*/printer.cfg; do
        name=$(basename "$(dirname "$cfg")")
        log="$K1_DIR/$name.log"
        : > "$log"
        if run_klippy "$log" - "$log" python klippy/klippy.py "$cfg" \
                -d "$DICT_DIR/$K1_MCU.dict" -d "nozzle_mcu=$DICT_DIR/$K1_NOZ.dict" \
                -d "leveling_mcu=$DICT_DIR/$K1_BED.dict" -d "rpi=$DICT_DIR/linuxprocess.dict" \
                -i "$gcode" -o "$K1_DIR/$name.debug" -l "$log"; then
            echo "    ok   $name"
            n_k1_ok=$((n_k1_ok + 1))
        elif [ -n "$run_known" ]; then
            echo "    --   $name (known failure as shipped: $run_known)"
            n_k1_known=$((n_k1_known + 1))
        else
            echo "    FAIL $name"
            # The config errors of all K1 configs are usually one and the same.
            detail=$(show_errors "$log") || detail="(nothing logged to $log)"
            if [ "$detail" = "$last_detail" ]; then
                echo "         (same as for $last_name)"
            else
                echo "$detail" | sed 's/^/         /'
            fi
            last_detail=$detail
            last_name=$name
            n_k1_fail=$((n_k1_fail + 1))
            failed+=("K1 $name")
        fi
    done
}

# ---------------------------------------------------------------------------
echo "==> klippy import test"
# -W: shaper_calibrate.py has "is 0" SyntaxWarnings, they are not what is tested here.
if timeout "$RUN_TIMEOUT" python -W ignore::SyntaxWarning klippy/klippy.py --import-test; then
    echo "    ok"
else
    echo "    FAIL"
    import_ok=0
    failed+=("import-test")
fi

if [ $# -eq 0 ]; then
    build_all_dicts
    set -- test/klippy/*.test
    full=1
else
    # Bare names refer to test/klippy/<name>.test; patterns are expanded there.
    expanded=()
    for pattern in "$@"; do
        [[ $pattern == */* ]] || pattern="test/klippy/$pattern"
        while read -r test; do
            [[ $test == *.test ]] && expanded+=("$test")
        done < <(compgen -f -- "$pattern"; compgen -f -- "$pattern.test")
    done
    if [ ${#expanded[@]} -eq 0 ]; then
        echo "No test in test/klippy matches: $*"
        exit 1
    fi
    mapfile -t sorted < <(printf '%s\n' "${expanded[@]}" | sort -u)
    set -- "${sorted[@]}"
fi

if [ ! -d "$DICT_DIR" ]; then
    echo "==> No dictionaries in $DICT_DIR, run a full 'test' first; skipping test/klippy"
    failed+=("no dictionaries")
else
    run_klippy_tests "$@"
fi

# The K1 configs talk to a linux process mcu ([mcu rpi]) as well.
k1_run=0
if [ "${full:-0}" = 1 ] && [ -f "$DICT_DIR/linuxprocess.dict" ]; then
    test_k1_configs
    k1_run=1
fi

# ---------------------------------------------------------------------------
echo
echo "==> Summary"
echo "    import test:  $([ $import_ok = 1 ] && echo ok || echo FAIL)"
if [ "${full:-0}" = 1 ]; then
    echo "    dictionaries: $n_dict_ok built, $n_dict_failed failed, ${#n_dict_broken[@]} not buildable as shipped, ${#n_dict_no_toolchain[@]} without toolchain"
fi
echo "    test/klippy:  $n_test_ok passed, ${#n_test_skipped[@]} skipped"
if [ ${#missing_dicts[@]} -ne 0 ]; then
    echo "                  skipped tests need dictionaries that were not built:"
    echo "                  $(printf '%s\n' "${missing_dicts[@]}" | sort -u | tr '\n' ' ' | sed 's/ $//')"
fi
if [ $n_test_known -ne 0 ]; then
    echo "                  $n_test_known of the configs run fail as shipped ($(printf '%s\n' "${known_failures[@]}" | sort -u | tr '\n' ' ' | sed 's/ $//'))"
fi
if [ $k1_run = 1 ]; then
    echo "    K1 configs:   $n_k1_ok passed, $n_k1_known known failures as shipped, $n_k1_fail failed"
fi
echo "    logs in $OUT_DIR"
if [ ${#failed[@]} -ne 0 ]; then
    echo "FAILED: ${failed[*]}"
    exit 1
fi
echo "All runnable tests passed"
