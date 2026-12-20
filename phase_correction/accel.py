# Which accelerometer measures which motor (no numpy: also used for the
# status at every start).
#
# Order, the first that is set wins:
#   ACCEL_CHIP_<STEPPER>=  command parameter for this motor
#   ACCEL_CHIP=            command parameter for all motors
#   accel_chip_<stepper>:  printer.cfg setting for this motor
#   accel_chip:            printer.cfg setting for all motors
#   [resonance_tester]     the chip of the axis the motor moves
#   the first accelerometer in the config
#
# A bed slinger's Y motor moves the bed: it needs the bed accelerometer
# (accel_chip_y in [resonance_tester], or accel_chip_stepper_y here), a
# toolhead chip does not see it.
#
# This file may be distributed under the terms of the GNU GPLv3 license.

ACCEL_OBJECTS = ("adxl345", "lis2dw", "lis3dh", "mpu9250", "icm20948",
                 "beacon")


def is_chip(name):
    """"adxl345", "adxl345 toolhead", "beacon" (not "beacon model x")."""
    p = name.split()
    return bool(p) and p[0] in ACCEL_OBJECTS and len(p) <= 2 and (
        p[0] != "beacon" or name == "beacon")


def from_resonance_tester(rt_names, axis):
    """The [resonance_tester] chip for a motor moving along axis ("x", "y"
    or "xy" for a CoreXY motor); rt_names: [(axis, chip)] as
    resonance_tester.accel_chip_names.  -> chip or None"""
    for chip_axis, chip in rt_names:
        if chip_axis == "xy" or chip_axis == axis or (
                len(axis) == 1 and axis in chip_axis):
            return chip
    # a CoreXY motor with separate X / Y chips: both see the toolhead;
    # take the X one (the Y one may sit on the bed of another machine)
    for want in ("x", "y"):
        for chip_axis, chip in rt_names:
            if want in axis and want in chip_axis:
                return chip
    return None


def rt_candidates(rt_names, axis):
    """Every [resonance_tester] chip that could measure a motor moving
    along axis (from_resonance_tester() takes the first)."""
    out = []
    for chip_axis, chip in rt_names:
        if (chip_axis == "xy" or chip_axis == axis
                or any(a in chip_axis for a in axis)) and chip not in out:
            out.append(chip)
    return out


AUTO = ("[resonance_tester]", "first accelerometer in the config")


def pick(name, axis, choices, rt_names, present):
    """-> (chip or None, where it comes from).  choices: [(value, source)]
    in order of precedence (command / settings, per motor before all).
    When the choice was automatic and other chips were possible too, the
    source names them (the order in the config decided: Kalico's
    [resonance_tester] accel_chips can list the toolhead, the bed and the
    frame)."""
    for value, source in choices:
        if value:
            return value, source
    chip = from_resonance_tester(rt_names, axis)
    if chip:
        others = [c for c in rt_candidates(rt_names, axis) if c != chip]
        return chip, AUTO[0] + (", also possible: %s" % ", ".join(others)
                                if others else "")
    for chip in present:
        others = [c for c in present if c != chip]
        return chip, AUTO[1] + (", also present: %s" % ", ".join(others)
                                if others else "")
    return None, "none found"


def ambiguous(source):
    """An automatic choice among several chips (pick())."""
    return isinstance(source, str) and source.startswith(AUTO) \
        and ", also " in source


def motor_axis(u):
    """"x", "y" or "xy": the toolhead directions a motor moves (u: its
    toolhead direction per motor mm)."""
    return "".join(a for i, a in enumerate("xy") if abs(u[i]) > 1e-9)
