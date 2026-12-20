# Build and load the phase_sk C helper next to the Klipper chelper
#
# The helper is compiled against the installed chelper headers (itersolve.h,
# trapq.h, stepcompress.h) and loaded into chelper's FFI instance so that the
# 'struct stepper_kinematics *' pointers are interchangeable.
#
# A K1 has no compiler: its Klipper ships with its own helper built.  The
# plugin's  ./install.sh --host <printer>  builds this one on a computer, for
# the CPU of the K1 and the headers of that printer, and pushes it under the
# name below; get_ffi() finds it there and builds nothing.
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import hashlib
import logging
import os
import subprocess

import chelper                  # the K1 series Klipper (Klipper of 2023)

FIRMWARE = "Klipper"

HERE = os.path.dirname(os.path.realpath(__file__))
SRC = os.path.join(HERE, "phase_sk.c")
HEADERS = ("itersolve.h", "trapq.h", "stepcompress.h", "list.h", "compiler.h")

DEFS = """
    struct stepper_kinematics *phase_sk_alloc(void);
    void phase_sk_free(struct stepper_kinematics *sk);
    void phase_sk_limits(int *maxh, int *nspd);
    double phase_sk_lookback(void);
    int phase_sk_presync(struct stepper_kinematics *sk);
    void phase_sk_attach(struct stepper_kinematics *sk
        , struct stepper_kinematics *inner);
    void phase_sk_adopt(struct stepper_kinematics *sk
        , struct stepper_kinematics *inner);
    void phase_sk_detach(struct stepper_kinematics *sk);
    void phase_sk_peek(struct stepper_kinematics *in, struct trapq **tq
        , struct stepcompress **sc, double *step_dist
        , double *commanded_pos, double *pre_active, double *post_active);
    double phase_sk_pending(struct stepper_kinematics *sk);
    void phase_sk_set_mute(struct stepper_kinematics *sk, int mute);
    void phase_sk_set_params(struct stepper_kinematics *sk
        , double origin, double angle0, double k, double vmin, double vfull
        , double vfade0, double vfade1, double vband);
    int phase_sk_set_harmonics(struct stepper_kinematics *sk, int nh
        , int *h);
    int phase_sk_set_table(struct stepper_kinematics *sk, int dir, int slot
        , int n, double *v, double *mag_mm, double *pha);
"""

_cache = None


def _chelper_dir():
    return os.path.dirname(os.path.realpath(chelper.__file__))


def _fingerprint(incdir):
    h = hashlib.sha256()
    for path in [SRC] + [os.path.join(incdir, n) for n in HEADERS]:
        with open(path, "rb") as f:
            h.update(f.read())
    return h.hexdigest()


def _lib_path(fp):
    return os.path.join(HERE, "phase_sk-%s.so" % fp[:16])


def _build(incdir, fp):
    lib = _lib_path(fp)
    # per-process temp name: two klippy instances may build at once
    tmp = "%s.%d.tmp" % (lib, os.getpid())
    # the flags Klipper uses for its own chelper (chelper/__init__.py), and
    # -ffp-contract=off: no fused multiply-add, the same arithmetic as in
    # the helper install.sh cross-builds for the K1 (XFLAGS there)
    cmd = ["gcc", "-Wall", "-O2", "-shared", "-fPIC", "-flto",
           "-fwhole-program", "-fno-use-linker-plugin", "-ffp-contract=off",
           "-I", incdir, "-o", tmp, SRC, "-lm"]
    logging.info("phase_correction: building %s", lib)
    try:
        res = subprocess.run(cmd, capture_output=True, text=True)
    except OSError as e:
        raise RuntimeError(
            "phase_correction: cannot build the C helper (%s), and %s is "
            "not there. A K1 has no compiler by default: from a computer "
            "with Docker run the plugin's  ./install.sh --host <printer>  "
            "(it builds the helper for the K1's CPU and pushes it as that "
            "file), or install gcc" % (e, os.path.basename(lib)))
    if res.returncode != 0:
        raise RuntimeError("phase_correction: C build failed:\n%s"
                           % (res.stderr or res.stdout))
    os.replace(tmp, lib)
    return lib


def get_ffi():
    """(ffi, chelper_lib, phase_lib); builds the helper if needed."""
    global _cache
    if _cache is not None:
        return _cache
    ffi_main, ffi_lib = chelper.get_ffi()
    # this build hooks the step generator of Klipper before the
    # motion_queuing rework (the K1 series fork): refuse anything newer
    if hasattr(ffi_lib, "syncemitter_get_stepper_kinematics") or \
            hasattr(ffi_lib, "stepcompress_hp_enable"):
        raise RuntimeError(
            "phase_correction: this build is for the Creality K1 series "
            "Klipper. This Klipper/Kalico has a newer step generator "
            "(motion_queuing): use the plugin for current Klipper/Kalico "
            "from https://github.com/tetsu97/klipper-phase-correction")
    for fn in ("stepcompress_fill", "itersolve_set_stepcompress",
               "itersolve_get_commanded_pos", "stepcompress_set_invert_sdir"):
        if not hasattr(ffi_lib, fn):
            raise RuntimeError(
                "phase_correction: unsupported Klipper (no %s): needs the "
                "step generator of the K1 series Klipper" % fn)
    incdir = _chelper_dir()
    fp = _fingerprint(incdir)
    lib = _lib_path(fp)
    if not os.path.exists(lib):
        lib = _build(incdir, fp)
    try:
        ffi_main.cdef(DEFS)
    except Exception:
        # declared already: this module was imported again into the same
        # process (chelper's FFI instance lives on)
        ffi_main.cdef(DEFS, override=True)
    _cache = (ffi_main, ffi_lib, ffi_main.dlopen(lib))
    _remove_stale(lib)
    return _cache


def history_convention(flib):
    """Which step the firmware's step history (get_past_mcu_position)
    reports between two emitted steps: "last-edge" (the last step already
    emitted: Klipper before and after the motion_queuing rework, Kalico
    main) or "nearest-edge" (Kalico bleeding-edge-v2 with the
    high-precision step compression)."""
    try:
        getattr(flib, "stepcompress_hp_enable")
    except AttributeError:
        return "last-edge"
    return "nearest-edge"


def _remove_stale(keep):
    """Delete helpers of older sources/headers (an update would otherwise
    leave one behind)."""
    for name in os.listdir(HERE):
        path = os.path.join(HERE, name)
        if name.startswith("phase_sk-") and name.endswith(".so") \
                and path != keep:
            try:
                os.remove(path)
            except OSError:
                pass
