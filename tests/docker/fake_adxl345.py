# The model.  A stepper follows the commanded trajectory x(t); its rotor
# adds a periodic error e of the electrical angle theta, which is what
# shakes the toolhead:
#
#     displacement of the toolhead along the motor's direction
#         d(t) = x(t) + sum_h x_h * sin(h * theta(x(t)) + phi_h)
#
# and the accelerometer delivers the second derivative of d, in mm/s^2 as
# Klipper's ADXL345 driver does.  A correction shift s(theta) = -e(theta)
# silences the motor.
#
# x(t) is the trajectory the plugin commands, read back from the printer
# as the times of the steps the motor made (the step queue's history): a
# correction shifts when each step lands, and nowhere else.  Per stroke
# the fake fits a line to the steps of the cruise; a step's residual from
# it is the shift the plugin commands at that step (plus the step
# compression's timing jitter, which is not coherent with theta and
# averages out).  The lock-in of the residuals over the electrical angle
# is the complex amplitude Z_h of the shift at each harmonic, and the
# samples carry the acceleration of Z_h + E_h, E_h being the motor's
# error.  So the probes of the calibration change what the "accelerometer"
# sees only if the wrapper really moved the steps.
#
# The error differs per motor, per direction and a little with speed.
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import bisect
import math
import os
import random
import sys

from . import adxl345_real as real

FS = 3200.0            # samples/s, as the stock config leaves the rate
NOISE = 30.0           # mm/s^2 (0.03 m/s^2), white, per axis
HARMONICS = (1, 2, 3, 4, 5, 6, 7, 8)
# motor -> harmonic -> (displacement um, phase rad); + 0.35 rad when the
# motor runs in the positive direction, -0.25 in the negative
ERROR = {
    "stepper_x": {1: (3.0, 0.4), 2: (1.5, -1.1), 4: (0.8, 2.0)},
    "stepper_y": {1: (2.4, -0.7), 2: (2.0, 1.3), 4: (1.0, 0.2)},
}
LAG = 0.001            # rad of extra phase lag per mm/s
PAUSE = 0.05           # s without a step: the stroke starts after the last
MAX_ENTRIES = 400000   # step queue entries read back per measurement


def interp(times, pos, t):
    """The trajectory between the steps, linear from one step to the next
    (the position the motor is commanded to, in steps)."""
    if not times:
        return 0.0
    i = bisect.bisect_right(times, t) - 1
    if i < 0:
        return pos[0]
    if i >= len(times) - 1:
        return pos[-1]
    t0, t1 = times[i], times[i + 1]
    w = (t - t0) / (t1 - t0) if t1 > t0 else 0.0
    return pos[i] + w * (pos[i + 1] - pos[i])


def median(xs):
    xs = sorted(xs)
    n = len(xs)
    return xs[n // 2] if n % 2 else 0.5 * (xs[n // 2 - 1] + xs[n // 2])


class Stroke:
    """One motor's last stroke in a measurement window: its cruise, and
    the complex amplitude of the commanded shift per harmonic."""

    def __init__(self, stepper, cs, t0, t1):
        mcu = stepper.get_mcu()
        to_print_time = mcu.clock_to_print_time
        data, n = stepper.dump_steps(
            MAX_ENTRIES, mcu.print_time_to_clock(t0 - 0.05),
            mcu.print_time_to_clock(t1 + 0.05))
        if n >= MAX_ENTRIES:
            raise RuntimeError("fake adxl345: more than %d step queue "
                               "entries" % MAX_ENTRIES)
        dist = stepper.get_step_dist()
        # as stepcompress_find_past_position() reads an entry: step k
        # (from 0) at first_clock + k*interval + k(k-1)/2*add, after it the
        # motor is at start_position + (k + 1), towards the sign of the
        # (signed) step count
        t, p = [], []
        for i in range(n):
            e = data[i]
            clock, interval, add, p0 = (int(e.first_clock), int(e.interval),
                                        int(e.add), int(e.start_position))
            sign = 1 if e.step_count > 0 else -1
            for k in range(abs(int(e.step_count))):
                t.append(to_print_time(
                    clock + k * interval + k * (k - 1) // 2 * add))
                p.append(p0 + sign * (k + 1))
        # the history lists its entries newest first: in time order
        order = sorted(range(len(t)), key=lambda i: t[i])
        t = [t[i] for i in order]
        p = [p[i] for i in order]
        first = 0
        for i in range(1, len(t)):
            if t[i] - t[i - 1] > PAUSE:
                first = i           # the stroke comes after the last pause
        t, p = t[first:], p[first:]
        self.steps = len(t)
        self.times, self.pos = t, p
        self.dist = dist
        self.v = 0.0
        self.move = (p[-1] - p[0]) * dist if len(p) > 1 else 0.0
        self.shift = {}
        self.t0, self.t1 = (t[0], t[-1]) if t else (t0, t1)
        if len(t) < 200 or abs(self.move) < 1.0:
            return
        # velocity over a window of about 10 ms; the cruise is where it
        # stays within 2 % of its median
        w = max(1, min(len(t) - 1, int(0.010 * len(t) / (t[-1] - t[0]))))
        vel = [(p[i + w] - p[i]) * dist / (t[i + w] - t[i])
               for i in range(len(t) - w)]
        vm = median(vel)
        if abs(vm) < 1.0:
            return
        self.v = vm
        cruise = [i for i in range(len(vel))
                  if abs(abs(vel[i]) - abs(vm)) < 0.02 * abs(vm)]
        k = len(cruise) // 10
        cruise = cruise[k:len(cruise) - k]
        if len(cruise) < 100:
            return
        lo, hi = cruise[0] + w, cruise[-1] + w + 1
        n = hi - lo
        mt = sum(t[lo:hi]) / n
        mxx = sum(p[lo:hi]) / n
        s_tt = sum((t[i] - mt) ** 2 for i in range(lo, hi))
        s_tx = sum((t[i] - mt) * p[i] for i in range(lo, hi))
        a = s_tx / s_tt if s_tt > 0.0 else 0.0       # steps per second
        # the residual of each cruise step from the line: the shift, in mm
        res, theta = [], []
        for i in cruise:
            res.append((p[i] - (mxx + a * (t[i] - mt))) * dist)
            theta.append(cs.angle_at_mcu(p[i]))
        for h in HARMONICS:
            re = im = 0.0
            for r, th in zip(res, theta):
                re += r * math.cos(h * th)
                im -= r * math.sin(h * th)
            self.shift[h] = complex(2.0 * re / len(res), 2.0 * im / len(res))


def synth(t0, t1, printer):
    """[(time, ax, ay, az)] over [t0, t1]: the motors' shift and error as
    toolhead acceleration (mm/s^2, toolhead frame) plus noise."""
    pc = printer.lookup_object("phase_correction")
    toolhead = printer.lookup_object("toolhead")
    st = toolhead.get_status(printer.get_reactor().monotonic())
    lo, hi = st["axis_minimum"], st["axis_maximum"]
    center = [(lo[i] + hi[i]) / 2.0 for i in range(3)]
    steppers = toolhead.get_kinematics().get_steppers()
    motors = []
    for name, cs in sorted(pc.steppers.items()):
        stroke = Stroke(cs.stepper, cs, t0, t1)
        if not stroke.v:
            continue               # this motor does not cruise in the stroke
        u = kin_pos_vector(steppers, name, center)
        per = cs.period()
        fe = abs(stroke.v) / per              # Hz, electrical
        sgn = 1.0 if stroke.v > 0.0 else -1.0
        terms = []
        for h in HARMONICS:
            c = stroke.shift.get(h, 0j)
            e = ERROR.get(name, {}).get(h)
            if e:
                x_um, phi = e
                ph = phi + (0.35 if sgn > 0 else -0.25) + LAG * abs(stroke.v)
                c += x_um * 1e-3 * complex(math.cos(ph), math.sin(ph))
            if abs(c) > 1e-12:
                # acceleration of c * sin(h theta): -(2 pi f)^2 times it
                terms.append((h, abs(c) * (2.0 * math.pi * h * fe) ** 2,
                              math.atan2(c.imag, c.real)))
        motors.append((cs, stroke, u, terms))

    def accel(m, t):
        # the phase follows the continuous electrical angle of the
        # commanded trajectory.  (The stepped position's angle is a
        # staircase; using it would modulate the tones with the step
        # timing, which the plugin would then rightly report as low
        # frequency vibration.  The plugin itself reads the staircase as
        # its reference and accepts its quantization.)
        cs, stroke, u, terms = m
        if not stroke.t0 <= t <= stroke.t1:
            return 0.0
        theta = cs.angle_at_mcu(
            interp(stroke.times, stroke.pos, t) / 1.0)
        return -sum(amp * math.sin(h * theta + ph) for h, amp, ph in terms)

    rng = random.Random(1234)
    out = []
    peak = 0.0
    for i in range(max(1, int((t1 - t0) * FS))):
        t = t0 + i / FS
        ax = ay = 0.0
        for m in motors:
            a = accel(m, t)
            peak = max(peak, abs(a))
            ax += a * m[2][0]
            ay += a * m[2][1]
        nz = (rng.gauss(0.0, NOISE), rng.gauss(0.0, NOISE),
              rng.gauss(0.0, NOISE))
        out.append((t, ax + nz[0], ay + nz[1], nz[2]))
    if os.environ.get("FAKE_DEBUG"):
        sys.stderr.write(
            "fake_adxl345: %.3f..%.3f s, %d samples, peak %.0f mm/s^2; %s\n"
            % (t0, t1, len(out), peak, "; ".join(
                "%s %.0f mm at %.0f mm/s, stroke %.3f..%.3f, %d terms, "
                "|Z| um for H1..8 %s, %d steps" % (
                    m[0].name, m[1].move, m[1].v, m[1].t0, m[1].t1,
                    len(m[3]), [round(abs(m[1].shift.get(h, 0j)) * 1e3, 2)
                                for h in HARMONICS],
                    m[1].steps)
                for m in motors) or "no cruising motor"))
    return out


def kin_pos_vector(steppers, name, center):
    """Toolhead (x, y) per 1 mm of motor 'name', the other motion motors
    fixed: the inverse of the kinematics' gradients (on a CoreXY a motor
    is x + y or x - y, so this is (0.5, 0.5) resp. (0.5, -0.5), not the
    gradient (1, 1)).  Two motion motors, as on the K1."""
    rows = {}
    for s in steppers:
        p0 = s.calc_position_from_coord(list(center))
        g = [s.calc_position_from_coord(
                [center[k] + (1.0 if k == i else 0.0) for k in range(3)]) - p0
             for i in range(2)]
        if max(abs(v) for v in g) > 1e-9:
            rows[s.get_name()] = g
    (n0, a, b), (n1, c, d) = [(n, r[0], r[1]) for n, r in rows.items()][:2]
    det = a * d - b * c
    e0, e1 = (1.0, 0.0) if name == n0 else (0.0, 1.0)
    return ((e0 * d - b * e1) / det, (a * e1 - e0 * c) / det)


class FakeClient:
    """Stands in for the real AccelQueryHelper: no capture is started on
    the MCU; the client remembers the print-time window of the
    measurement and answers get_samples() with synthesized data."""

    def __init__(self, chip):
        toolhead = chip.printer.lookup_object("toolhead")
        self.printer = chip.printer
        self.t0 = toolhead.get_last_move_time()
        self.samples = None

    def finish_measurements(self):
        toolhead = self.printer.lookup_object("toolhead")
        self.t1 = toolhead.get_last_move_time()

    def get_samples(self):
        if self.samples is None:
            self.samples = synth(self.t0, self.t1, self.printer)
        return self.samples

    def has_valid_samples(self):
        return len(self.get_samples()) > 0

    def write_to_file(self, filename):
        pass


def _start_internal_client(self):
    return FakeClient(self)


real.ADXL345.start_internal_client = _start_internal_client
load_config = real.load_config
load_config_prefix = real.load_config_prefix
