#!/bin/sh
# Install or remove the phase correction plugin (K1 edition) on a Creality K1
# series printer: one symlink and one section in printer.cfg.  No file of
# Klipper's is changed, nothing is flashed.
#
#   ./install.sh                          on the printer: link, printer.cfg,
#                                         restart Klipper, check the start
#   ./install.sh --host root@192.168.1.100
#                                         from a computer: build the C helper
#                                         for the K1's CPU (Docker), push the
#                                         plugin over SSH, then the same
#   ./install.sh --check   [--host ...]   only report what is missing
#   ./install.sh -u        [--host ...]   remove the link and the section
#   ./install.sh -u --purge [--host ...]  also remove the pushed plugin
#
#   --no-restart    leave the running Klipper alone (says what is left to do)
#   --force         restart although a print runs, or although the printer's
#                   start script would replace printer.cfg (see below)
#   -h              this text
#
#   KLIPPER_PATH=   /usr/share/klipper
#   PY=             /usr/share/klippy-env/bin/python   (Klipper's Python)
#   CONFIG=         /usr/data/printer_data/config/printer.cfg
#   SERVICE=        /etc/init.d/S55klipper_service
#   CROSS=          a mipsel cross gcc prefix for --host without Docker, e.g.
#                   mipsel-linux-gnu- (o32, NaN-2008, -mfp64)
#   POLL=           seconds between two checks while Klipper starts (2)
#
# A stock K1 has no C compiler, so the plugin cannot build its small C helper
# (phase_sk.c) there as it would elsewhere.  --host builds it on the
# computer for the CPU of the K1 (Ingenic XBurst II) and pushes it with the
# plugin.  numpy, which only PHASE_CORRECTION_CALIBRATE and _VERIFY need, is
# not needed for the install.
#
# The restart is "$SERVICE restart", the printer's own way (there is no
# systemctl).  Nothing is restarted while a print runs.  Checked before
# every restart, because that start script does the same at every boot: it
# replaces printer.cfg by the vendor's when the two differ in their
# "Version" header.

set -u

SRC_PATH=$(cd "$(dirname "$0")" && pwd)
PKG=phase_correction
PKGDIR=${SRC_PATH}/${PKG}
KLIPPER_PATH=${KLIPPER_PATH:-/usr/share/klipper}
PY=${PY:-}
CONFIG=${CONFIG:-/usr/data/printer_data/config/printer.cfg}
SERVICE=${SERVICE:-/etc/init.d/S55klipper_service}
LOG=${LOG:-/usr/data/printer_data/logs/klippy.log}
PIDFILE=${PIDFILE:-/var/run/klippy.pid}
STAMP=${PKGDIR}/.started     # content_id() of the files Klipper started with
# From a computer, a check and an uninstall run a temporary copy of this
# script on the printer (nothing is pushed for them); PC_REMOTE=1 is set
# there by the computer
REMOTE_DIR=${REMOTE_DIR:-/usr/data/k1-phase-correction}   # where --host pushes to
IMAGE=phase-sk-mipsel-builder
HEADERS="itersolve.h trapq.h stepcompress.h list.h compiler.h"
# The CPU of the K1: Ingenic XBurst II, MIPS32r2, little endian, o32 ABI,
# NaN-2008, 64-bit floating-point registers (the ELF flags of Klipper's own
# c_helper.so there).  -nostdlib: the helper takes sin, floor, fmax, calloc
# and free from the libc of the printer when it is loaded.
# -ffp-contract=off: no fused multiply-add; core.py, building on a printer
# with gcc, passes the same flag.
XFLAGS="-Wall -O2 -shared -fPIC -ffp-contract=off -nostdlib -march=mips32r2 -mabi=32 -EL -mnan=2008 -mfp64"
SECTION="[phase_correction]"
BEGIN="# >>> phase_correction: added by its install.sh, removed by install.sh -u >>>"
END="# <<< phase_correction <<<"
SAVE="#*# <---------------------- SAVE_CONFIG ---------------------->"

usage() {
    sed -n '2,/^set -u/p' "$0" | sed '$d' | sed 's/^# \{0,1\}//'
}

HOST=; UNINSTALL=0; CHECK=0; RESTART=1; FORCE=0; PURGE=0
while [ $# -gt 0 ]; do
    case "$1" in
        -u|--uninstall) UNINSTALL=1 ;;
        -c|--check) CHECK=1 ;;
        --no-restart) RESTART=0 ;;
        --force) FORCE=1 ;;
        --purge) PURGE=1 ;;
        --host)
            [ $# -ge 2 ] || { echo "[ERROR] --host needs a target: --host root@192.168.1.100"; exit 2; }
            HOST=$2; shift ;;
        --host=*) HOST=${1#--host=} ;;
        -h|--help) usage; exit 0 ;;
        *) echo "[ERROR] unknown option $1 (-h for help)"; exit 2 ;;
    esac
    shift
done

missing=0
BACKUP=
LOGFROM=1
UNCHANGED=0                 # the running Klipper already has these very files
TRANSIENT=0
if [ "${PC_REMOTE:-0}" = 1 ] && { [ "$CHECK" = 1 ] || [ "$UNINSTALL" = 1 ]; }; then
    TRANSIENT=1
fi

say() {   # LEVEL text...: one console line; ERROR makes the exit status 1
    _level=$1; shift
    echo "[${_level}] $*"
    [ "$_level" = ERROR ] && missing=1
    return 0
}

sha256() {
    if command -v sha256sum >/dev/null 2>&1; then
        sha256sum | cut -d' ' -f1
    else
        shasum -a 256 | cut -d' ' -f1
    fi
}

fingerprint() {   # the first 16 digits of core.py's name of the C helper
    for h in ${HEADERS}; do
        [ -r "${1}/${h}" ] || return 1
    done
    cat "${PKGDIR}/phase_sk.c" $(for h in ${HEADERS}; do echo "${1}/${h}"; done) \
        | sha256 | cut -c1-16
}

build_helper() {   # $1 = the .so to make, $2 = the chelper headers of the printer
    if [ -n "${CROSS:-}" ]; then
        echo "[BUILD] ${CROSS}gcc"
        "${CROSS}gcc" ${XFLAGS} -I "$2" -o "$1" "${PKGDIR}/phase_sk.c"
        return $?
    fi
    if ! command -v docker >/dev/null 2>&1; then
        say ERROR "no Docker and no CROSS=: the C helper cannot be built on this"
        echo "        computer (Docker, or a mipsel cross gcc: CROSS=mipsel-linux-gnu-)"
        return 1
    fi
    echo "[BUILD] the C helper for the K1's CPU (Docker image ${IMAGE}: about"
    echo "        a minute the first time)"
    # Debian's mipsel gcc with the NaN-2008 encoding: its libc headers are
    # for the other encoding and lack one (empty) stub file, made here.
    docker build -q -t "$IMAGE" - <<EOF || return 1
FROM debian:bookworm-slim
RUN apt-get update && apt-get install -y --no-install-recommends \\
        gcc-mipsel-linux-gnu libc6-dev-mipsel-cross binutils-mipsel-linux-gnu \\
    && rm -rf /var/lib/apt/lists/* \\
    && mkdir -p /usr/mipsel-linux-gnu/include/gnu \\
    && : > /usr/mipsel-linux-gnu/include/gnu/stubs-o32_hard_2008.h
EOF
    docker run --rm --user "$(id -u):$(id -g)" -e HOME=/tmp \
        -v "$2:/hdr:ro" -v "${PKGDIR}:/pc" "$IMAGE" \
        mipsel-linux-gnu-gcc ${XFLAGS} -I /hdr \
        -o "/pc/$(basename "$1")" /pc/phase_sk.c
}

# -------------------------------------------------------------- from a computer
if [ -n "${HOST}" ]; then
    SSH="ssh -o ConnectTimeout=15"
    args=""
    [ "$UNINSTALL" = 1 ] && args="$args -u"
    [ "$CHECK" = 1 ] && args="$args --check"
    [ "$RESTART" = 0 ] && args="$args --no-restart"
    [ "$FORCE" = 1 ] && args="$args --force"
    [ "$PURGE" = 1 ] && args="$args --purge"
    if [ "$UNINSTALL" = 1 ]; then
        # Nothing is built or pushed to remove something: this script alone
        # runs on the printer, from a temporary copy (as for a check below).
        remote="d=\$(mktemp -d) && trap 'rm -rf \"\$d\"' EXIT && tar xzf - -C \"\$d\""
        remote="$remote && PC_REMOTE=1 KLIPPER_PATH='${KLIPPER_PATH}' sh \"\$d/install.sh\"${args}"
        tar czf - -C "$SRC_PATH" install.sh | $SSH "$HOST" "$remote"
        exit $?
    fi
    if [ ! -f "${PKGDIR}/phase_sk.c" ] || [ ! -f "${PKGDIR}/__init__.py" ]; then
        echo "[ERROR] no ${PKG} package next to $0"
        exit 1
    fi
    tmp=$(mktemp -d) || exit 1
    trap 'rm -rf "$tmp"' EXIT
    echo "[SSH]   ${HOST}: the headers of its Klipper (they decide which C helper fits)"
    if ! $SSH "$HOST" "cd '${KLIPPER_PATH}/klippy/chelper' && tar cf - ${HEADERS}" \
            | tar xf - -C "$tmp" 2>/dev/null; then
        echo "[ERROR] cannot read ${KLIPPER_PATH}/klippy/chelper on ${HOST}:"
        echo "        not a K1 series printer, or SSH did not connect"
        exit 1
    fi
    if ! fp=$(fingerprint "$tmp"); then
        echo "[ERROR] ${HOST} has a Klipper without ${HEADERS}: not the K1 series Klipper"
        exit 1
    fi
    lib="${PKGDIR}/phase_sk-${fp}.so"
    echo "[SSH]   ${HOST}: its Klipper needs phase_sk-${fp}.so"
    if [ -f "$lib" ]; then
        echo "[BUILD] $(basename "$lib") is built already"
    elif [ "$CHECK" = 1 ]; then
        if [ -n "${CROSS:-}" ] || command -v docker >/dev/null 2>&1; then
            echo "[BUILD] $(basename "$lib") would be built on this computer"
        else
            echo "[ERROR] no Docker and no CROSS=: the C helper cannot be built on this computer"
            exit 1
        fi
    else
        build_helper "$lib" "$tmp" || {
            echo "[ERROR] the C helper could not be built (see above)"
            exit 1
        }
    fi
    if [ "$CHECK" = 1 ]; then
        # A check leaves nothing on the printer: a copy of the plugin and of
        # this script goes through /tmp (a RAM disk there) and is removed again.
        remote="d=\$(mktemp -d) && trap 'rm -rf \"\$d\"' EXIT && tar xzf - -C \"\$d\""
        remote="$remote && PC_REMOTE=1 KLIPPER_PATH='${KLIPPER_PATH}' sh \"\$d/install.sh\"${args}"
        tar czf - -C "$SRC_PATH" --exclude='__pycache__' --exclude='*.pyc' \
                --exclude="${PKG}/phase_sk-*" "$PKG" install.sh \
            | $SSH "$HOST" "$remote"
        exit $?
    fi
    echo "[SSH]   ${HOST}: pushing the plugin to ${REMOTE_DIR}"
    tar czf - -C "$SRC_PATH" --exclude='__pycache__' --exclude='*.pyc' \
            --exclude="${PKG}/phase_sk-*" \
            "$PKG" install.sh README.md LICENSE \
        | $SSH "$HOST" "mkdir -p '${REMOTE_DIR}' && tar xzf - -C '${REMOTE_DIR}' && chown -R 0:0 '${REMOTE_DIR}' 2>/dev/null; true" || {
            echo "[ERROR] could not push the plugin"
            exit 1
        }
    cat "$lib" \
        | $SSH "$HOST" "cat > '${REMOTE_DIR}/${PKG}/$(basename "$lib")'" || {
            echo "[ERROR] could not push the C helper"
            exit 1
        }
    # The rest runs on the printer.
    exec $SSH "$HOST" "PC_REMOTE=1 KLIPPER_PATH='${KLIPPER_PATH}' sh '${REMOTE_DIR}/install.sh'${args}"
fi

# -------------------------------------------------------------- on the printer
CHELPER=${KLIPPER_PATH}/klippy/chelper
LINK=${KLIPPER_PATH}/klippy/extras/${PKG}
if [ ! -d "${KLIPPER_PATH}/klippy/extras" ] || [ ! -d "$CHELPER" ]; then
    echo "[ERROR] no K1 series Klipper at ${KLIPPER_PATH} (no klippy/extras or klippy/chelper):"
    echo "        on the printer it is /usr/share/klipper; set KLIPPER_PATH= if yours is elsewhere"
    exit 1
fi

if [ -z "$PY" ]; then
    for p in /usr/share/klippy-env/bin/python "${KLIPPER_PATH}/klippy-env/bin/python" \
             "${KLIPPER_PATH}/klippy/env/bin/python" "${HOME}/klippy-env/bin/python"; do
        if [ -x "$p" ]; then
            PY=$p
            break
        fi
    done
fi
have_py=0
if [ -n "$PY" ] && [ -x "$PY" ]; then
    have_py=1
fi

ours() {   # is $1 a symlink to this plugin directory?
    [ -L "$1" ] || return 1
    t=$(readlink -f "$1")
    [ "$t" = "$(readlink -f "$PKGDIR")" ] && return 0
    # a check or an uninstall from a computer runs a temporary copy: the
    # link to the copy install.sh pushes counts as ours too
    if [ "$TRANSIENT" = 1 ]; then
        [ "$t" = "$(readlink -f "${REMOTE_DIR}/${PKG}")" ]
    else
        return 1
    fi
}

klippy() {   # STATE | PRINTING | PLUGIN | ALL: what the running Klipper says
    if [ "$have_py" != 1 ]; then
        echo unknown
        return 0
    fi
    "$PY" - "$@" 2>/dev/null <<'PYEOF' || echo offline
# A client of Klipper's Unix socket in the protocol of the K1 series Klipper
# (that of Klipper before 2020): a JSON request, a JSON answer, each ended
# by \x03.  No libraries, no Moonraker.
import json, os, socket, sys


def offline():
    print("offline")
    sys.exit(0)


try:
    s = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    s.settimeout(10.0)
    s.connect(os.environ.get("KLIPPY_UDS", "/tmp/klippy_uds"))
except OSError:
    offline()


def call(method, params, ident):
    s.sendall(json.dumps({"id": ident, "method": method,
                          "params": params}).encode() + b"\x03")
    buf = b""
    while b"\x03" not in buf:
        chunk = s.recv(65536)
        if not chunk:
            raise EOFError
        buf += chunk
    return json.loads(buf.split(b"\x03", 1)[0].decode())


def status(r, name):
    return ((r.get("result") or {}).get("status") or {}).get(name, {})


def query(name):
    return status(call("objects/query", {"objects": {name: None}}, 2), name)


def state():
    return (call("info", {}, 1).get("result") or {}).get("state") or "unknown"


def plugin():
    # objects/query answers {} for what does not exist: ask the list first
    objects = call("objects/list", {}, 1).get("result") or {}
    if "phase_correction" not in objects.get("objects", []):
        return "not loaded (no phase_correction object)"
    st = query("phase_correction")
    return ("version %s, enabled %s, active %s, profile %s, "
            "stuck %s, broken %s"
            % (st.get("version"), st.get("enabled"),
               json.dumps(st.get("active"), sort_keys=True),
               st.get("profile") or "none",
               json.dumps(st.get("stuck"), sort_keys=True),
               st.get("broken")))


what = sys.argv[1]
try:
    if what == "STATE":
        print(state())
    elif what == "PRINTING":
        print(query("print_stats").get("state") or "unknown")
    elif what == "PLUGIN":
        print(plugin())
    else:                                  # ALL: one connection for the report
        print(state())                      # (each client that disconnects
        print(query("print_stats").get("state") or "unknown")   # makes the
        print(plugin())                     # K1 Klipper log an ERROR line)
except (EOFError, OSError, ValueError, socket.timeout):
    offline()
PYEOF
}

klippy_running() {
    # the pid is checked to be a number first: BusyBox's kill -0 "" succeeds
    [ -r "$PIDFILE" ] || return 1
    _pid=$(cat "$PIDFILE" 2>/dev/null)
    case "${_pid}" in
        ''|*[!0-9]*) return 1 ;;
    esac
    [ "${_pid}" -gt 1 ] && kill -0 "${_pid}" 2>/dev/null
}

section_line() {   # the line of [phase_correction] in printer.cfg, or nothing
    grep -n -E '^\[phase_correction\][[:space:]]*(#.*)?$' "$CONFIG" 2>/dev/null \
        | head -n 1 | cut -d: -f1
}

helper_report() {   # HELPER = the helper file to keep, "" when gcc builds it
    HELPER=
    if ! fp=$(fingerprint "$CHELPER"); then
        say ERROR "cannot read ${HEADERS} in ${CHELPER}"
        return 1
    fi
    HELPER="${PKGDIR}/phase_sk-${fp}.so"
    pushed="${REMOTE_DIR}/${PKG}/phase_sk-${fp}.so"
    if [ -f "$HELPER" ]; then
        say OK "C helper: $(basename "$HELPER") fits this Klipper"
    elif [ "$TRANSIENT" = 1 ] && [ -f "$pushed" ]; then
        HELPER=""
        say OK "C helper: $(basename "$pushed") is on the printer (pushed by ./install.sh --host)"
    elif command -v gcc >/dev/null 2>&1; then
        HELPER=
        say OK "gcc $(gcc -dumpversion 2>/dev/null): builds the C helper at the first start"
    elif [ "$TRANSIENT" = 1 ]; then
        say NOTE "C helper: built on the computer and pushed by ./install.sh --host"
    else
        say ERROR "no C helper for this Klipper and no gcc. From a computer with Docker,"
        echo "        ./install.sh --host <this printer>   builds it and pushes it"
    fi
    [ -n "$HELPER" ]
}

report() {
    if [ -L "$LINK" ]; then
        echo "plugin:  $(readlink "$LINK")"
        echo "Klipper: ${KLIPPER_PATH} (linked)"
    else
        echo "plugin:  ${PKGDIR}"
        echo "Klipper: ${KLIPPER_PATH} (not linked)"
    fi
    if [ "$TRANSIENT" = 1 ]; then
        echo "         (a temporary copy of this script, for this run only)"
    fi
    echo "Python:  ${PY:-not found; set PY=}"
    echo "config:  ${CONFIG}"
    echo
    if [ "$TRANSIENT" = 1 ] && [ -f "${PKGDIR}/__init__.py" ] \
            && [ -d "${REMOTE_DIR}/${PKG}" ] \
            && [ "$(readlink -f "${REMOTE_DIR}/${PKG}")" != "$(readlink -f "$PKGDIR")" ]; then
        a=$(cat "${REMOTE_DIR}/${PKG}"/*.py "${REMOTE_DIR}/${PKG}/phase_sk.c" 2>/dev/null | sha256)
        b=$(cat "${PKGDIR}"/*.py "${PKGDIR}/phase_sk.c" 2>/dev/null | sha256)
        if [ -n "$a" ] && [ "$a" = "$b" ]; then
            say OK "the installed plugin is this version"
        else
            say NOTE "the installed plugin is another version than this one: ./install.sh --host updates it"
        fi
    fi
    if ours "$LINK"; then
        say OK "linked: ${LINK}"
    elif [ -e "$LINK" ] || [ -L "$LINK" ]; then
        say ERROR "${LINK} exists and is not a link to ${PKGDIR}:"
        echo "        remove it by hand if it is an old copy, then run this again"
    elif [ "$UNINSTALL" = 1 ]; then
        say NOTE "${LINK} is not there"
    elif [ "$CHECK" = 1 ]; then
        say ERROR "not linked (${LINK}): run ./install.sh without --check"
    else
        say NOTE "not linked yet: ${LINK} is made below"
    fi
    if [ "$UNINSTALL" = 0 ]; then
        helper_report
        if [ "$have_py" != 1 ]; then
            say ERROR "Klipper's Python not found: set PY=<path to klippy-env/bin/python>"
        elif v=$("$PY" -c 'import numpy; print(numpy.__version__)' 2>/dev/null); then
            say OK "numpy ${v} in Klipper's Python: PHASE_CORRECTION_CALIBRATE can run"
        else
            say NOTE "no numpy in Klipper's Python: PHASE_CORRECTION_CALIBRATE and _VERIFY"
            echo "        cannot run until it is installed there; the correction itself"
            echo "        does not need it"
        fi
    fi
    if [ ! -f "$CONFIG" ]; then
        say ERROR "no printer.cfg at ${CONFIG}: set CONFIG="
    elif n=$(section_line); [ -n "$n" ]; then
        if grep -q -F "$BEGIN" "$CONFIG"; then
            say OK "${SECTION} is in printer.cfg (line ${n}, added by install.sh)"
        else
            say NOTE "${SECTION} is in printer.cfg (line ${n}, by hand): left as it is"
            if [ "$UNINSTALL" = 1 ]; then
                echo "        -u comments it out"
            fi
        fi
    elif [ "$UNINSTALL" = 1 ]; then
        say NOTE "${SECTION} is not in printer.cfg"
    elif [ "$CHECK" = 1 ]; then
        say NOTE "${SECTION} is not in printer.cfg yet: added below"
    fi
    if [ "$have_py" = 1 ] && [ -x "$SERVICE" ] && [ "$(id -u)" != 0 ]; then
        if [ ! -w "${KLIPPER_PATH}/klippy/extras" ] || [ ! -w "$(dirname "$CONFIG")" ]; then
            say ERROR "Klipper's directories belong to another user: run this as that user (root)"
        fi
    fi
    running=unknown; job=unknown; st=unknown
    if [ -x "$SERVICE" ] && klippy_running; then
        out=$(klippy ALL)
        running=$(printf '%s\n' "$out" | sed -n 1p)
        job=$(printf '%s\n' "$out" | sed -n 2p)
        st=$(printf '%s\n' "$out" | sed -n 3p)
        [ -n "$running" ] || running=offline
        [ -n "$job" ] || job=offline
        [ -n "$st" ] || st=offline
        say OK "Klipper runs (${running}); print job: ${job}"
    elif [ -x "$SERVICE" ]; then
        say NOTE "Klipper is not running: the service script starts it"
    else
        say NOTE "no ${SERVICE}: restart Klipper yourself"
    fi
    case "$st" in
        'not loaded'*|offline|unknown)
            say NOTE "the running Klipper: ${st}" ;;
        *)
            say OK "the running Klipper has the plugin: ${st}" ;;
    esac
}

content_id() {   # everything of the plugin Klipper runs (see STAMP)
    cat "${PKGDIR}"/*.py "${PKGDIR}/phase_sk.c" "$HELPER" 2>/dev/null | sha256
}

backup() {   # a copy of printer.cfg before it is changed; prints its path
    b=${CONFIG}.before-phase_correction.$(date +%Y%m%d-%H%M%S)
    cp -p "$CONFIG" "$b" && echo "$b"
}

add_section() {   # before Klipper's SAVE_CONFIG block, else at the end
    tmp=${CONFIG}.phase_correction.tmp
    lines=$(wc -l < "$CONFIG")
    n=$(grep -n -F "$SAVE" "$CONFIG" | head -n 1 | cut -d: -f1)
    {
        if [ -n "$n" ]; then
            head -n $((n - 1)) "$CONFIG"    # SAVE_CONFIG rewrites all after its marker
        else
            cat "$CONFIG"
            if [ -n "$(tail -c 1 "$CONFIG")" ]; then
                echo                        # end the last line
            fi
        fi
        echo
        echo "$BEGIN"
        echo "$SECTION"
        echo "steppers: stepper_x, stepper_y"
        echo "$END"
        if [ -n "$n" ]; then
            tail -n +"$n" "$CONFIG"
        fi
    } > "$tmp" || { rm -f "$tmp"; return 1; }
    if [ "$(grep -c -E '^\[phase_correction\]' "$tmp")" != 1 ] \
            || [ "$(wc -l < "$tmp")" -lt $((lines + 5)) ]; then
        rm -f "$tmp"
        return 1
    fi
    mv -f "$tmp" "$CONFIG"
}

remove_section() {   # the block this script added.  A section written by hand
    tmp=${CONFIG}.phase_correction.tmp   # is commented out, never deleted
    lines=$(wc -l < "$CONFIG")
    awk -v begin="$BEGIN" -v end="$END" \
        -v tag="# phase_correction (switched off by install.sh -u): " '
        function keep(line) {            # a section by hand: only what Klipper
            if (off && line !~ /^[ \t]*(#.*)?$/)   # would read gets the tag;
                print tag line            # comment lines (#*# data) and blank
            else                          # ones stay as they are
                print line
        }
        {
            if (skip) {
                if ($0 == end) skip = 0
                next
            }
            if (held) {
                held = 0
                if ($0 != begin) keep(last)   # our blank line before the block: dropped
            }
            if ($0 == begin) { skip = 1; next }
            if ($0 ~ /^\[phase_correction\][ \t]*(#.*)?$/) { off = 1; tagged = 1 }
            else if (off && /^\[/) off = 0
            if ($0 == "") { last = $0; held = 1; next }
            keep($0)
        }
        END { if (held) keep(last); exit(tagged ? 0 : 1) }' \
        "$CONFIG" > "$tmp"
    COMMENTED=$?
    if [ "$(grep -c -E '^\[phase_correction\]' "$tmp")" != 0 ] \
            || [ "$(wc -l < "$tmp")" -gt "$lines" ] || [ ! -s "$tmp" ]; then
        rm -f "$tmp"
        return 1
    fi
    mv -f "$tmp" "$CONFIG"
    return 0
}

# ------------------------------------------------------------------ the service
would_replace_config() {   # does the start script replace printer.cfg?
    rom=${KLIPPER_PATH}/config        # it does when the Version headers differ
    if [ ! -d "$rom" ] || [ ! -f "$CONFIG" ]; then
        return 1
    fi
    v=$(head -n 10 "$CONFIG" | grep -w Version | awk '{print $3}')
    if [ -z "$v" ]; then
        return 1
    fi
    for f in "${rom}"/*/printer.cfg; do
        if [ -f "$f" ] && [ "$(head -n 10 "$f" | grep -w Version | awk '{print $3}')" = "$v" ]; then
            return 1
        fi
    done
    return 0
}

show_log() {   # what the plugin logged since LOGFROM ("phase_correction: ...";
    if [ -f "$LOG" ]; then          # a client's list of objects is not that)
        tail -n +"$LOGFROM" "$LOG" | grep -F "phase_correction: " \
            | cut -c39- | cut -c1-150 | head -n 12 | sed 's/^/    /'
    fi
}

plugin_blamed() {   # do the new log lines name the plugin in an error?
    [ -f "$LOG" ] || return 1
    new=$(tail -n +"$LOGFROM" "$LOG")
    named=$(printf '%s\n' "$new" | grep -F "phase_correction" \
            | grep -E -i 'error|traceback|exception|not valid|not found|no module|refus|shut' \
            | head -n 1)
    [ -z "$named" ] || return 0
    # or a traceback through the plugin's code
    named=$(printf '%s\n' "$new" \
            | grep -E '^[[:space:]]*File ".*phase_correction/' | head -n 1)
    [ -n "$named" ]
}

wait_ready() {   # STATE = state of Klipper when it settled; LOGFROM = new log lines
    i=0
    STATE=unknown
    while [ "$i" -lt 75 ]; do          # up to 150 s
        sleep "${POLL:-2}"
        i=$((i + 1))
        STATE=$(klippy STATE)
        case "$STATE" in
            ready|error|shutdown)
                break ;;
        esac
        if [ "$i" -gt 15 ] && ! klippy_running; then
            STATE=dead
            break
        fi
    done
    LOGFROM=$((before + 1))
    if [ -f "$LOG" ] && [ "$(wc -l < "$LOG")" -lt "$before" ]; then
        LOGFROM=1                       # a new log file
    fi
}

preflight_restart() {   # what must hold before anything changes and Klipper
    if [ "$RESTART" != 1 ] || [ ! -x "$SERVICE" ]; then   # is restarted
        return 0
    fi
    st=$(klippy PRINTING)
    case "$st" in
        printing|paused)
            if [ "$FORCE" != 1 ]; then
                say ERROR "a print job is ${st}: nothing changes and nothing restarts until it"
                echo "        is done.  (--no-restart does it without a restart; --force restarts)"
                return 3
            fi ;;
    esac
    if would_replace_config && [ "$FORCE" != 1 ]; then
        say ERROR "nothing changes: ${SERVICE} would replace printer.cfg by the vendor's"
        echo "        when it starts Klipper, their Version headers differ.  Fix the header,"
        echo "        or --force"
        return 3
    fi
    return 0
}

restart() {   # the Klipper service, then wait for it
    if [ "$UNCHANGED" = 1 ]; then
        echo "[INSTALL] Klipper runs ready with these very files: not restarted"
        return 0
    fi
    if [ "$RESTART" != 1 ]; then
        say NOTE "Klipper is not restarted (--no-restart).  Restart it yourself while"
        echo "        nothing prints:  ${SERVICE} restart"
        return 0
    fi
    if [ ! -x "$SERVICE" ]; then
        say NOTE "no ${SERVICE} here: restart Klipper yourself while nothing prints"
        return 0
    fi
    echo "[RESTART] ${SERVICE} restart"
    before=$(wc -l < "$LOG" 2>/dev/null)
    before=${before:-0}
    if ! out=$("$SERVICE" restart 2>&1); then
        printf '%s\n' "$out" | tail -n 5 | sed 's/^/    /'
        say ERROR "the service script failed"
        return 1
    fi
    wait_ready
    return 0
}

rollback() {   # Klipper did not come up with the plugin: back to how it was
    # (unconditional: it ran before, and the plugin is what changed)
    echo
    echo "[ROLLBACK] Klipper did not start with the plugin: removing it again"
    rm -f "$LINK" "$STAMP"
    if [ -n "$BACKUP" ] && [ -f "$BACKUP" ]; then
        cp -p "$BACKUP" "$CONFIG"
    else
        remove_section || true
    fi
    before=$(wc -l < "$LOG" 2>/dev/null)
    before=${before:-0}
    "$SERVICE" restart >/dev/null 2>&1
    wait_ready
    echo "[ROLLBACK] Klipper is '$(klippy STATE)' again without the plugin;"
    echo "          the running Klipper: $(klippy PLUGIN)"
    say ERROR "the plugin is not installed.  The log lines above say why (also in ${LOG})"
}

purge() {
    if [ "$PURGE" != 1 ]; then
        return 0
    fi
    if [ "$SRC_PATH" = "$REMOTE_DIR" ] || [ "${PC_REMOTE:-0}" = 1 ]; then
        cd / && rm -rf "$REMOTE_DIR" && echo "[UNINSTALL] removed ${REMOTE_DIR}"
    else
        echo "[UNINSTALL] ${SRC_PATH} stays (only the copy in ${REMOTE_DIR} is removed)"
    fi
}

next_steps() {
    echo
    echo "Next:"
    echo "  1. Home the printer and clear the bed: the calibration moves the toolhead"
    echo "     across it at up to 450 mm/s."
    echo "  2. PHASE_CORRECTION_CALIBRATE    about 12 minutes for two motors"
    echo "  3. PHASE_CORRECTION_VERIFY       about 7 minutes"
}

report
if [ "$CHECK" = 1 ]; then
    if [ "$missing" = 0 ]; then
        echo "[OK] nothing missing"
    else
        echo "[CHECK] see above"
    fi
    exit "$missing"
fi
if [ "$missing" != 0 ]; then
    echo
    echo "[INSTALL] nothing done: fix the above first"
    exit 1
fi

if [ "$UNINSTALL" = 1 ]; then
    # Something to remove, so a restart may follow: what must hold for that
    # holds before anything changes.
    if ours "$LINK" || { [ -f "$CONFIG" ] && [ -n "$(section_line)" ]; }; then
        preflight_restart || exit $?
    fi
    changed=0
    if [ -e "$LINK" ] || [ -L "$LINK" ]; then
        if ours "$LINK"; then
            rm -f "$LINK" "$STAMP"
            echo "[UNINSTALL] removed ${LINK}"
            changed=1
        else
            say ERROR "${LINK} is not a link to ${PKGDIR}: not touched"
            echo "        (an old copy? remove it by hand)"
            exit 1
        fi
    fi
    if [ -f "$CONFIG" ] && [ -n "$(section_line)" ]; then
        if ! BACKUP=$(backup); then
            say ERROR "cannot copy ${CONFIG}: it is not changed"
            exit 1
        fi
        if ! remove_section; then
            say ERROR "cannot rewrite ${CONFIG}: it is not changed"
            exit 1
        fi
        echo "[UNINSTALL] ${SECTION} out of ${CONFIG} (the file as it was: ${BACKUP})"
        if [ "$COMMENTED" = 0 ]; then
            echo "          a section written by hand is commented out there"
        fi
        changed=1
    fi
    if [ "$changed" = 1 ]; then
        restart || exit $?
        if [ "$RESTART" = 1 ] && [ -x "$SERVICE" ]; then
            case "$STATE" in
                ready) echo "[UNINSTALL] Klipper is up again without the plugin" ;;
                *) echo "[UNINSTALL] Klipper did not come up (state: ${STATE}): see ${LOG}" ;;
            esac
        fi
    else
        echo "[UNINSTALL] nothing was installed"
    fi
    purge
    pdir=$(dirname "$CONFIG")/${PKG}
    rmdir "$pdir" 2>/dev/null          # never calibrated: the plugin's empty directory
    if [ -d "$pdir" ]; then
        echo "The profile and the reports stay in ${pdir}/"
    else
        echo "Nothing of the plugin is left in $(dirname "$CONFIG")/"
    fi
    exit 0
fi

# Does Klipper have to restart?  Not when it runs ready with these very
# files (the stamp of the last start that was checked); anything else (other
# files, not loaded, not ready) restarts.  Decided before anything changes.
if [ "$RESTART" = 1 ] && [ -x "$SERVICE" ] && [ -f "$STAMP" ] \
        && ours "$LINK" && [ -n "$(section_line)" ] \
        && [ "$(cat "$STAMP")" = "$(content_id)" ] \
        && [ "$(klippy STATE)" = ready ]; then
    st=$(klippy PLUGIN)
    case "$st" in
        'not loaded'*) ;;
        *) UNCHANGED=1 ;;
    esac
fi
preflight_restart || exit $?

if ! ours "$LINK"; then
    if ! ln -sfn "$PKGDIR" "$LINK"; then
        say ERROR "cannot make ${LINK}"
        exit 1
    fi
    echo "[INSTALL] ${LINK} -> ${PKGDIR}"
fi
for f in "${PKGDIR}"/phase_sk-*; do    # helpers of other sources are not loaded
    if [ -e "$f" ] && [ "$f" != "$HELPER" ]; then
        rm -f "$f"
    fi
done
if [ -z "$(section_line)" ]; then
    if ! BACKUP=$(backup); then
        say ERROR "cannot copy ${CONFIG}: it is not changed"
        exit 1
    fi
    if ! add_section; then
        say ERROR "cannot add the section to ${CONFIG}: it is not changed"
        exit 1
    fi
    echo "[INSTALL] ${SECTION} in ${CONFIG} (the file as it was: ${BACKUP})"
fi
restart || exit $?
if [ "$UNCHANGED" = 1 ] || [ "$RESTART" != 1 ] || [ ! -x "$SERVICE" ]; then
    next_steps
    exit 0
fi

case "$STATE" in
    dead)
        echo "[ERROR] Klipper is not running after the restart with the plugin"
        show_log
        rollback
        exit 1 ;;
    ready)
        st=$(klippy PLUGIN)
        case "$st" in
            'not loaded'*)
                say ERROR "Klipper is up, but did not load the plugin: ${st}"
                echo "    is ${SECTION} in the config Klipper reads (${CONFIG})?"
                exit 1 ;;
        esac
        echo "[OK] Klipper is up with the plugin: ${st}"
        show_log
        content_id > "$STAMP" 2>/dev/null
        next_steps
        exit 0 ;;
esac
echo "[ERROR] Klipper did not come up with the plugin (state: ${STATE})"
show_log
if plugin_blamed; then
    rollback
    exit 1
fi
echo "    The log does not name the plugin.  Its last lines:"
if [ -f "$LOG" ]; then
    tail -n +"$LOGFROM" "$LOG" | tail -n 12 | cut -c1-160 | sed 's/^/    /'
fi
echo "    (all of it: ${LOG}).  The plugin stays installed; -u removes it."
exit 1
