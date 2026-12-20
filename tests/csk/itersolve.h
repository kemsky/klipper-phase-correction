// Stub: struct stepper_kinematics with the fields phase_sk.c uses, in the
// order of the K1 series Klipper (Klipper of 2023: the step queue pointer
// is part of the struct)
struct move;
struct stepcompress;
struct stepper_kinematics;
typedef double (*sk_calc_callback)(struct stepper_kinematics *sk
                                   , struct move *m, double move_time);
typedef void (*sk_post_callback)(struct stepper_kinematics *sk);
struct stepper_kinematics {
    double step_dist, commanded_pos;
    struct stepcompress *sc;
    double last_flush_time, last_move_time;
    struct trapq *tq;
    int active_flags;
    double gen_steps_pre_active, gen_steps_post_active;
    sk_calc_callback calc_position_cb;
    sk_post_callback post_cb;
};
