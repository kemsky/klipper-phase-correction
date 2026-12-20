// Step-timing phase correction for the Creality K1 series Klipper as a
// stepper_kinematics wrapper.  The wrapper becomes the stepper's own
// kinematics object (MCU_stepper.set_stepper_kinematics) and forwards to
// the inner one (kinematics or input shaper); phase_correction/stepper.py
// keeps it in step before every step generation.
//
// position(t) = inner(t) + gain(|v|) * sum_h mag_h,dir(|v|)
//                                     * sin(h*angle + pha_h,dir(|v|))
// angle = angle0 + k*(inner(t) - origin)     (electrical angle, rad)
//
// Attached means corrected: switching the correction off detaches the
// wrapper, so the stock step generation runs untouched.
//
// This file may be distributed under the terms of the GNU GPLv3 license.

#include <math.h>    // floor, sin, fabs
#include <stddef.h>  // offsetof
#include <stdlib.h>  // calloc, free
#include "compiler.h" // __visible
#include "itersolve.h" // struct stepper_kinematics
#include "stepcompress.h" // struct stepcompress
#include "trapq.h"   // struct move

#define PS_MAXH 8            // harmonic slots  (Python: stepper.MAXH)
// 32 since 9. 12. 2026 (16 before): room for speeds added to a calibration
// later
// (MERGE=1, the gap points).  A table is 776 bytes, 16 of them per motor.
#define PS_NSPD 32           // speed points per table (Python: profiles.NSPD)
#define PS_2PI 6.283185307179586
// Motor velocity window: a backward finite difference over this time on the
// inner (shaped) trajectory, across move boundaries.  Short against the
// correction's own period (>= 1 ms at the highest speeds), long against the
// solver's time resolution.  The wrapper's post-active window is the inner
// one plus this, so the queue keeps the history the difference reads.
#define PS_VELOCITY_DT .000020
// sine table, linear interpolation: error < (2pi/4096)^2/8 = 3e-7 of the
// amplitude, far below a microstep; cheaper than sin() several times per
// step, per harmonic and direction
#define PS_LUT_BITS 12
#define PS_LUT_SIZE (1 << PS_LUT_BITS)

struct ps_table {
    int n;
    double v[PS_NSPD], mag[PS_NSPD], pha[PS_NSPD];  // mm/s, mm, rad
};

struct phase_sk {
    struct stepper_kinematics sk;
    struct stepper_kinematics *inner;
    int nh, h[PS_MAXH];
    int mute;                    // homing/probing move: no shift
    double origin, angle0, k;
    double vmin, vfull, vfade0, vfade1, vband;
    struct ps_table t[2][PS_MAXH];  // [dir 0=neg,1=pos][harmonic slot]
};

static float ps_sin_lut[PS_LUT_SIZE + 1];
static int ps_lut_ready;

static void
ps_lut_init(void)
{
    if (ps_lut_ready)
        return;
    int i;
    for (i = 0; i <= PS_LUT_SIZE; i++)
        ps_sin_lut[i] = sin(PS_2PI * i / PS_LUT_SIZE);
    ps_lut_ready = 1;
}

static inline double
ps_sin(double x)
{
    if (!isfinite(x))
        return 0.;
    double u = x * (PS_LUT_SIZE / PS_2PI);
    int i;
    double f;
    if (fabs(u) < 4.e18) {
        // floor() without libm (a call per use on x86-64 and 32-bit ARM
        // with the default flags); the same values as the branch below
        long long iu = (long long)u;
        if ((double)iu > u)
            iu--;
        f = (double)iu;
        i = (int)(iu & (PS_LUT_SIZE - 1));
    } else {
        f = floor(u);
        i = (int)(f - PS_LUT_SIZE * floor(f / PS_LUT_SIZE));
    }
    double fr = u - f;
    return ps_sin_lut[i] + fr * (ps_sin_lut[i + 1] - ps_sin_lut[i]);
}

static inline double
ps_smoothstep(double u)
{
    if (u <= 0.)
        return 0.;
    if (u >= 1.)
        return 1.;
    return u * u * (3. - 2. * u);
}

// Polar interpolation of a speed table (hold end values)
static inline void
ps_lookup(const struct ps_table *t, double av, double *mag, double *pha)
{
    int n = t->n;
    if (n <= 0) {
        *mag = 0.;
        *pha = 0.;
        return;
    }
    if (n == 1 || av <= t->v[0]) {
        *mag = t->mag[0];
        *pha = t->pha[0];
        return;
    }
    if (av >= t->v[n - 1]) {
        *mag = t->mag[n - 1];
        *pha = t->pha[n - 1];
        return;
    }
    // the first point at or above av (v[0] < av < v[n-1] here): a binary
    // search, at most 5 steps for 32 points - this runs per harmonic and
    // direction for every position the step solver asks for
    int j = 1, hi = n - 1;
    while (j < hi) {
        int mid = (j + hi) / 2;
        if (av > t->v[mid])
            j = mid + 1;
        else
            hi = mid;
    }
    double u = (av - t->v[j - 1]) / (t->v[j] - t->v[j - 1]);
    *mag = t->mag[j - 1] + u * (t->mag[j] - t->mag[j - 1]);
    *pha = t->pha[j - 1] + u * (t->pha[j] - t->pha[j - 1]);
}

// Shift for a given motor position and signed velocity
static double
ps_shift(struct phase_sk *ps, double pos, double v)
{
    double av = fabs(v);
    // zero at standstill and below vmin, whatever the configuration
    if (!(av > ps->vmin) || !isfinite(av))
        return 0.;
    // faded out (travel): no table lookups, the same zero as below
    if (ps->vfade1 > ps->vfade0 && av >= ps->vfade1)
        return 0.;
    double gain = 1.;
    if (ps->vfull > ps->vmin)
        gain = ps_smoothstep((av - ps->vmin) / (ps->vfull - ps->vmin));
    if (ps->vfade1 > ps->vfade0)
        gain *= 1. - ps_smoothstep((av - ps->vfade0)
                                   / (ps->vfade1 - ps->vfade0));
    if (gain <= 0.)
        return 0.;
    double w = v > 0. ? 1. : 0.;
    if (ps->vband > 0.)
        w = ps_smoothstep((v + ps->vband) / (2. * ps->vband));
    double angle = ps->angle0 + ps->k * (pos - ps->origin);
    double shift = 0.;
    int i, d;
    for (i = 0; i < ps->nh; i++) {
        double ha = ps->h[i] * angle;
        for (d = 0; d < 2; d++) {
            double wd = d ? w : 1. - w;
            if (wd <= 0.)
                continue;
            double mag, pha;
            ps_lookup(&ps->t[d][i], av, &mag, &pha);
            if (mag != 0.)
                shift += wd * mag * ps_sin(ha + pha);
        }
    }
    return gain * shift;
}

// Inner position 't' seconds from the start of 'm' with t < 0: walk back
// over the queued moves (the inner kinematics, an input shaper included,
// evaluates each one itself).  Stops at the list head and its sentinel.
static double
ps_position_before(struct stepper_kinematics *in, struct move *m, double t)
{
    const struct list_node *head = &in->tq->moves.root;
    while (t < 0. && m->node.prev != head) {
        struct move *prev = list_prev_entry(m, node);
        if (prev->node.prev == head && prev->move_t <= 0.)
            break;                   // head sentinel
        m = prev;
        t += fmax(0., m->move_t);
    }
    return in->calc_position_cb(in, m, fmax(0., t));
}

static double
ps_calc_position(struct stepper_kinematics *sk, struct move *m
                 , double move_time)
{
    struct phase_sk *ps = container_of(sk, struct phase_sk, sk);
    struct stepper_kinematics *in = ps->inner;
    double pos = in->calc_position_cb(in, m, move_time);
    if (ps->mute)
        return pos;
    // Motor velocity: always the same backward window on the queued motion,
    // so both sides of a move junction see the same two instants (issue #9:
    // switching between a forward and a backward sample at a junction, or
    // dropping the shift on a cruise piece of a few femtoseconds, made the
    // position jump by microsteps and two steps land on one clock tick).
    double back = move_time - PS_VELOCITY_DT;
    if (back >= 0.) {
        double prev = in->calc_position_cb(in, m, back);
        return pos + ps_shift(ps, pos, (pos - prev) / PS_VELOCITY_DT);
    }
    if (in->tq && m->node.prev && m->node.next) {
        double prev = ps_position_before(in, m, back);
        return pos + ps_shift(ps, pos, (pos - prev) / PS_VELOCITY_DT);
    }
    // A stand-alone move (no queue links: coordinate queries): its own
    // forward window, the whole move when it is short
    double t0 = move_time, t1 = move_time + PS_VELOCITY_DT;
    if (m->move_t < 2. * PS_VELOCITY_DT) {
        t0 = 0.;
        t1 = m->move_t;
    }
    if (t1 - t0 < 1.e-12)
        return pos;                  // a move of no duration: no speed
    double p0 = t0 == move_time ? pos : in->calc_position_cb(in, m, t0);
    double p1 = t1 == move_time ? pos : in->calc_position_cb(in, m, t1);
    return pos + ps_shift(ps, pos, (p1 - p0) / (t1 - t0));
}

// Forward commanded position to the inner kinematics (like kin_shaper.c)
static void
ps_post(struct stepper_kinematics *sk)
{
    struct phase_sk *ps = container_of(sk, struct phase_sk, sk);
    struct stepper_kinematics *in = ps->inner;
    if (!in)
        return;
    in->commanded_pos = sk->commanded_pos;
    if (in->post_cb) {
        in->post_cb(in);
        sk->commanded_pos = in->commanded_pos;
    }
}

struct stepper_kinematics * __visible
phase_sk_alloc(void)
{
    ps_lut_init();
    struct phase_sk *ps = calloc(1, sizeof(*ps));
    if (!ps)
        return NULL;
    ps->sk.calc_position_cb = ps_calc_position;
    ps->sk.post_cb = ps_post;
    return &ps->sk;
}

void __visible
phase_sk_free(struct stepper_kinematics *sk)
{
    if (sk)
        free(container_of(sk, struct phase_sk, sk));
}

// Table limits this helper was compiled with (checked against Python)
void __visible
phase_sk_limits(int *maxh, int *nspd)
{
    *maxh = PS_MAXH;
    *nspd = PS_NSPD;
}

// Extra post-active time the wrapper adds to the inner one (layout check)
double __visible
phase_sk_lookback(void)
{
    return PS_VELOCITY_DT;
}

// Mirror the state between the wrapper and the inner kinematics.
// Returns 1 if the step generation scan windows changed.
//
// In the K1 series Klipper the wrapper IS the stepper's kinematics object:
// klippy writes the step queue, the step distance, the trap queue and the
// commanded position onto it (set_stepper_kinematics, set_trapq,
// set_position, set_rotation_distance), and the step solver keeps the
// commanded position on it.  So those flow from the wrapper to the inner
// one, which would otherwise fall behind: a stale inner commanded position
// makes the next set_stepper_kinematics() offset the whole difference
// ("Invalid sequence").  The other way round, from the inner one: the
// active axes and the generation windows (an input shaper changes them at
// run time).
int __visible
phase_sk_presync(struct stepper_kinematics *sk)
{
    struct phase_sk *ps = container_of(sk, struct phase_sk, sk);
    struct stepper_kinematics *in = ps->inner;
    if (!in)
        return 0;
    // the velocity window reads PS_VELOCITY_DT further back: keep that much
    // more motion queued after the last active move
    double post_active = in->gen_steps_post_active + PS_VELOCITY_DT;
    int changed = (sk->gen_steps_pre_active != in->gen_steps_pre_active
                   || sk->gen_steps_post_active != post_active);
    sk->active_flags = in->active_flags;
    sk->gen_steps_pre_active = in->gen_steps_pre_active;
    sk->gen_steps_post_active = post_active;
    in->sc = sk->sc;
    in->step_dist = sk->step_dist;
    in->commanded_pos = sk->commanded_pos;
    in->tq = sk->tq;
    // The wrapper owns step generation progress; keep the inner in step so
    // that a later detach sees it.
    in->last_flush_time = sk->last_flush_time;
    in->last_move_time = sk->last_move_time;
    return changed;
}

// Read-only view of a firmware stepper_kinematics through this build's
// struct layout.  Python compares it with what it knows independently
// (the stepper's step queue and trap queue, its step distance, the
// commanded position from the firmware's own accessor) before attach /
// presync write anything (ABI drift guard).
void __visible
phase_sk_peek(struct stepper_kinematics *in, struct trapq **tq
              , struct stepcompress **sc, double *step_dist
              , double *commanded_pos, double *pre_active
              , double *post_active)
{
    *tq = in->tq;
    *sc = in->sc;
    *step_dist = in->step_dist;
    *commanded_pos = in->commanded_pos;
    *pre_active = in->gen_steps_pre_active;
    *post_active = in->gen_steps_post_active;
}

// Start wrapping 'inner': take over its full generation state.  The
// wrapper then is what klippy sees: the caller installs it as the
// stepper's kinematics right after (set_stepper_kinematics), which sets
// the step queue, step distance and trap queue again and derives the MCU
// position offset from the commanded position - so that one must be the
// inner's already.
void __visible
phase_sk_attach(struct stepper_kinematics *sk
                , struct stepper_kinematics *inner)
{
    struct phase_sk *ps = container_of(sk, struct phase_sk, sk);
    ps->inner = inner;
    sk->last_flush_time = inner->last_flush_time;
    sk->last_move_time = inner->last_move_time;
    sk->commanded_pos = inner->commanded_pos;
    sk->sc = inner->sc;
    sk->step_dist = inner->step_dist;
    sk->tq = inner->tq;
    phase_sk_presync(sk);
}

// Take another inner while the wrapper's own generation state is the
// current one.  klippy put a freshly allocated kinematics on the stepper
// (an input shaper update installs a new one over this stepper's): that
// still has the state of a new object, a commanded position of 0 and no
// generation time, from where the step solver would emit the whole travel
// at once ("Invalid sequence").  The wrapper was the stepper's kinematics
// until then and knows where it is; presync() hands that to the new inner.
void __visible
phase_sk_adopt(struct stepper_kinematics *sk
               , struct stepper_kinematics *inner)
{
    struct phase_sk *ps = container_of(sk, struct phase_sk, sk);
    ps->inner = inner;
    phase_sk_presync(sk);
}

// Stop wrapping: hand the generation state back to the inner kinematics
void __visible
phase_sk_detach(struct stepper_kinematics *sk)
{
    struct phase_sk *ps = container_of(sk, struct phase_sk, sk);
    struct stepper_kinematics *in = ps->inner;
    if (!in)
        return;
    in->last_flush_time = sk->last_flush_time;
    in->last_move_time = sk->last_move_time;
    in->commanded_pos = sk->commanded_pos;
    ps->inner = NULL;
}

// Size of the shift (mm) at the time step generation has reached: what the
// motor would jump by if the wrapper came off (or just went on) now.  0 at a
// standstill.  Evaluated as itersolve_generate_steps() will do next.
// Negative: not known, the queue does not reach back far enough.  An input
// shaper walks back over the moves with no check for the end of the list, so
// its whole window (and the velocity sample before it) must be queued.  It is
// not right after an attach: the firmware frees moves by the window it knew,
// PS_VELOCITY_DT shorter than the wrapper's.
double __visible
phase_sk_pending(struct stepper_kinematics *sk)
{
    struct phase_sk *ps = container_of(sk, struct phase_sk, sk);
    struct stepper_kinematics *in = ps->inner;
    if (!in || !in->tq || ps->mute)
        return 0.;
    struct list_head *moves = &in->tq->moves;
    struct move *head = list_first_entry(moves, struct move, node);
    struct move *tail = list_last_entry(moves, struct move, node);
    struct move *last = list_prev_entry(tail, node);
    if (head == tail || last == head)
        return 0.;                   // no moves queued
    // The firmware brings the tail sentinel up to date only when it
    // generates steps (trapq_check_sentinels): do it for this look, then
    // put it back
    struct move *first = head;       // without the head sentinel
    if (first->move_t <= 0.)
        first = list_next_entry(first, node);
    double t = sk->last_flush_time, shift = 0.;
    if (first == tail || t < first->print_time)
        return 0.;                   // an idle printer's first move is ahead
    if (t - in->gen_steps_post_active - PS_VELOCITY_DT < first->print_time)
        return -1.;
    double tail_time = tail->print_time;
    struct coord tail_pos = tail->start_pos;
    if (!tail_time) {
        double dist = (last->start_v + last->half_accel * last->move_t)
            * last->move_t;
        tail->print_time = last->print_time + last->move_t;
        tail->start_pos.x = last->start_pos.x + last->axes_r.x * dist;
        tail->start_pos.y = last->start_pos.y + last->axes_r.y * dist;
        tail->start_pos.z = last->start_pos.z + last->axes_r.z * dist;
    }
    struct move *m = first;
    while (m != tail && t >= m->print_time + m->move_t)
        m = list_next_entry(m, node);
    double mt = fmax(0., t - m->print_time);
    shift = ps_calc_position(sk, m, mt) - in->calc_position_cb(in, m, mt);
    tail->print_time = tail_time;
    tail->start_pos = tail_pos;
    return fabs(shift);
}

// Suppress the shift (homing and probing moves).  Call only while the
// step generation stands at a standstill (shift is 0 there anyway).
void __visible
phase_sk_set_mute(struct stepper_kinematics *sk, int mute)
{
    struct phase_sk *ps = container_of(sk, struct phase_sk, sk);
    ps->mute = mute;
}

void __visible
phase_sk_set_params(struct stepper_kinematics *sk, double origin
                    , double angle0, double k, double vmin, double vfull
                    , double vfade0, double vfade1, double vband)
{
    struct phase_sk *ps = container_of(sk, struct phase_sk, sk);
    ps->origin = origin;
    ps->angle0 = angle0;
    ps->k = k;
    ps->vmin = vmin;
    ps->vfull = vfull;
    ps->vfade0 = vfade0;
    ps->vfade1 = vfade1;
    ps->vband = vband;
}

// Returns 0, or -1 (nothing changed) if out of the compiled limits
int __visible
phase_sk_set_harmonics(struct stepper_kinematics *sk, int nh, int *h)
{
    struct phase_sk *ps = container_of(sk, struct phase_sk, sk);
    if (nh < 0 || nh > PS_MAXH)
        return -1;
    int i;
    for (i = 0; i < nh; i++)
        ps->h[i] = h[i];
    ps->nh = nh;
    return 0;
}

// Returns 0, or -1 (nothing changed) if out of the compiled limits
int __visible
phase_sk_set_table(struct stepper_kinematics *sk, int dir, int slot, int n
                   , double *v, double *mag_mm, double *pha)
{
    struct phase_sk *ps = container_of(sk, struct phase_sk, sk);
    if (dir < 0 || dir > 1 || slot < 0 || slot >= PS_MAXH
        || n < 0 || n > PS_NSPD)
        return -1;
    struct ps_table *t = &ps->t[dir][slot];
    t->n = 0;
    int i;
    for (i = 0; i < n; i++) {
        t->v[i] = v[i];
        t->mag[i] = mag_mm[i];
        t->pha[i] = pha[i];
    }
    t->n = n;
    return 0;
}
