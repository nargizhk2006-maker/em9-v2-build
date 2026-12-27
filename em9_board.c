#include "em9_board.h"
#include <math.h>
#include <string.h>

static const double PI_ = 3.141592653589793;
static const double TAU_ = 6.283185307179586;
#define DEG_TO_RAD (PI_ / 180.0)
#define RAD_TO_DEG (180.0 / PI_)

static double pymod(double a, double b) {
    double m = fmod(a, b);
    if (m != 0.0 && ((m < 0.0) != (b < 0.0))) m += b;
    return m;
}
static double mind(double a, double b) { return a < b ? a : b; }
static double maxd(double a, double b) { return a > b ? a : b; }
static double radians(double d) { return d * DEG_TO_RAD; }

static double wrap(double x, double period) {
    double y = fmod(x + period / 2, period);
    if (y <= 0) y += period;
    return y - period / 2;
}

void em9b_default_config(em9b_config_t *c) {
    memset(c, 0, sizeof(*c));
    c->boot_home = 0; c->stored_phase_deg = 0.0;
    c->settle_s = 0.60; c->cpr_disc = 12 * 29.86 * 20.0; c->hall_half_width_deg = 5.0;
    c->has_hall_center = 0; c->hall_center_deg = 0.0;
    c->homing_speed_rpm = 10.0; c->homing_max_deg = 45.0; c->homing_timeout_s = 1.5;
    c->sync_slew_deg_s = 10.0; c->sync_max_deg = 3.0;
    c->has_fwd_assign = 0; c->has_rev_assign = 0;
    c->seek_fwd_deg = 0.0; c->has_entry_assign = 0; c->hall_entry_assign_deg = 0.0;
}

double em9b_park_phase_deg(const em9_config_t *core) {
    double pitch = 360.0 / core->pocket_count;
    double lo = core->release_lo_deg, hi = core->release_hi_deg;
    double after = hi + (pitch - (hi - lo)) / 2;
    return pymod(after - pitch, pitch);
}

int em9b_init(em9b_t *b, const em9_config_t *core, const em9b_config_t *c, int target) {
    memset(b, 0, sizeof(*b));
    if (em9_init(&b->core, core, target) != 0) return -1;
    b->c = *c;
    b->pitch = radians(360.0 / core->pocket_count);
    double w = radians(c->hall_half_width_deg);
    double centre_deg = c->has_hall_center ? c->hall_center_deg : em9b_park_phase_deg(core) + c->hall_half_width_deg - 2.0;
    double centre = radians(centre_deg);
    b->fwd_assign = c->has_fwd_assign ? radians(c->hall_fwd_assign_deg) : centre + w;
    b->rev_assign = c->has_rev_assign ? radians(c->hall_rev_assign_deg) : centre - w;
    b->entry_assign = c->has_entry_assign ? radians(c->hall_entry_assign_deg) : centre - w;
    b->k = TAU_ / c->cpr_disc;
    b->state = EM9B_BOOT; b->reason = EM9B_REASON_NONE;
    b->speed = 0.0; b->offset = 0.0; b->slew_left = 0.0; b->hold = 0.0;
    if (!c->boot_home) {
        b->state = EM9B_CORE;
        b->pending_stored = 1; b->stored = radians(c->stored_phase_deg);
    }
    return 0;
}

static double measure(em9b_t *b, double t, long q) {
    if (b->has_last_q) {
        double dt = t - b->last_t;
        if (dt > 0) {
            double raw = (double)(q - b->last_q) * b->k / dt;
            b->speed += mind(1.0, dt / 0.01) * (raw - b->speed);
        }
    }
    b->has_last_q = 1; b->last_q = q; b->last_t = t;
    return (double)q * b->k;
}

static double duty_of(em9b_t *b, double torque) {
    const em9_config_t *c = &b->core.c;
    double lim = c->torque_limit_nm;
    torque = maxd(-lim, mind(lim, torque));
    double duty = (torque + c->motor_back_emf_nms * b->speed) / c->motor_full_duty_torque_nm;
    return maxd(-1.0, mind(1.0, duty));
}

static double fault(em9b_t *b, em9b_reason_t r, double est) {
    const em9_config_t *c = &b->core.c;
    b->state = EM9B_FAULT; b->reason = r; b->hold = est;
    return duty_of(b, c->hold_kp_nm_per_rad * (b->hold - est) - c->hold_kd_nm_per_rad_s * b->speed);
}

int em9b_code12(double est) {
    double a = fmod(est, TAU_);
    if (a < 0) a += TAU_;
    long v = (long)floor(a / TAU_ * EM9_ENCODER_COUNTS);
    return (int)(((v % EM9_ENCODER_COUNTS) + EM9_ENCODER_COUNTS) % EM9_ENCODER_COUNTS);
}

double em9b_step(em9b_t *b, double t, long q, int hall_active, unsigned beam_mask) {
    const em9b_config_t *cfg = &b->c;
    const em9_config_t *c = &b->core.c;
    if (b->pending_stored) {
        b->offset = b->stored - (double)q * b->k;
        b->pending_stored = 0;
    }
    double ang = measure(b, t, q);
    int falling = b->has_hall_prev && b->hall_prev && !hall_active;
    int rising = b->has_hall_prev && !b->hall_prev && hall_active;
    b->has_hall_prev = 1; b->hall_prev = hall_active ? 1 : 0;
    if (b->slew_left != 0.0) {
        double lim = radians(cfg->sync_slew_deg_s) * EM9_TICK_S;
        double d = maxd(-lim, mind(lim, b->slew_left));
        b->offset += d;
        b->slew_left -= d;
    }
    double est = ang + b->offset;

    if (b->state == EM9B_FAULT)
        return duty_of(b, c->hold_kp_nm_per_rad * (b->hold - est) - c->hold_kd_nm_per_rad_s * b->speed);

    if ((b->state == EM9B_BOOT || b->state == EM9B_HOMING || b->state == EM9B_SEEK) && beam_mask)
        return fault(b, EM9B_PASSAGE_BEFORE_CORE, est);

    if (b->state == EM9B_BOOT) {
        if (t >= cfg->settle_s) {
            b->state = (cfg->seek_fwd_deg > 0 && !hall_active) ? EM9B_SEEK : EM9B_HOMING;
            b->home_start_t = t; b->home_start_q = q; b->seek_t0 = t;
        }
        return duty_of(b, 0.0);
    }

    if (b->state == EM9B_SEEK) {
        if (rising) {
            double corr = wrap(b->entry_assign - est, b->pitch);
            b->offset += corr;
            est += corr;
            b->state = EM9B_CORE;
            b->has_homing_s = 1; b->homing_s = t - b->seek_t0;
        } else if ((double)(q - b->home_start_q) * b->k > radians(cfg->seek_fwd_deg)) {
            b->state = EM9B_HOMING;
            b->home_start_t = t; b->home_start_q = q;
            return duty_of(b, 0.0);
        } else {
            double wref = cfg->homing_speed_rpm * TAU_ / 60;
            return duty_of(b, c->kp_nm_per_rad_s * (wref - b->speed) + c->torque_limit_nm * 0.5);
        }
    }

    if (b->state == EM9B_HOMING) {
        if (falling) {
            double corr = wrap(b->rev_assign - est, b->pitch);
            b->offset += corr;
            est += corr;
            b->state = EM9B_CORE;
            b->has_homing_s = 1; b->homing_s = t - b->seek_t0;
        } else {
            double moved = (double)(b->home_start_q - q) * b->k;
            if (moved > radians(cfg->homing_max_deg) || t - b->home_start_t > cfg->homing_timeout_s)
                return fault(b, EM9B_INDEX_NOT_FOUND, est);
            double wref = -cfg->homing_speed_rpm * TAU_ / 60;
            return duty_of(b, c->kp_nm_per_rad_s * (wref - b->speed) - c->torque_limit_nm * 0.5);
        }
    }

    if (falling) {
        double hi = wrap(b->fwd_assign - est, b->pitch);
        double lo = wrap(b->rev_assign - est, b->pitch);
        double lim = radians(cfg->sync_max_deg);
        if (fabs(hi) <= lim && fabs(hi) <= fabs(lo)) {
            b->slew_left = hi;
            b->resyncs++;
        } else if (fabs(lo) > lim) {
            return fault(b, EM9B_INDEX_SLIP, est);
        }
    }
    int code = em9b_code12(est);
    int blocked = beam_mask != 0;
    double duty = em9_step(&b->core, t, code, blocked, 0);
    return maxd(-1.0, mind(1.0, duty));
}
