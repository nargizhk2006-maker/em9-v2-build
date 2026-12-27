#include "em9_controller.h"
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
static double clampd(double x, double lo, double hi) { return x < lo ? lo : (x > hi ? hi : x); }
static double mind(double a, double b) { return a < b ? a : b; }
static double maxd(double a, double b) { return a > b ? a : b; }

void em9_default_config(em9_config_t *c) {
    c->settle_s = 0.10; c->speed_rpm = 20.0; c->torque_limit_nm = 0.025;
    c->kp_nm_per_rad_s = 0.02; c->ki_nm_per_rad = 0.2;
    c->beam_on_s = 0.0005; c->beam_rearm_s = 0.005; c->stall_window_s = 0.15; c->stall_speed_fraction = 0.3;
    c->reverse_deg = 20.0; c->reverse_timeout_s = 0.4; c->max_recoveries = 25; c->deadline_s = 20.0;
    c->dither_period_s = 0.0; c->dither_reverse_deg = 6.0; c->dither_timeout_s = 0.12;
    c->speed_fast_rpm = 0.0; c->slow_last = 3;
    c->breaker_empty_pockets = 0; c->breaker_reverse_deg = 15.0; c->breaker_timeout_s = 0.3; c->breaker_max = 20;
    c->recover_escalate_deg = 0.0; c->recover_max_deg = 60.0; c->recover_same_deg = 6.0;
    c->audit_on_s = 0.002; c->audit_enable_after_s = 0.5; c->resort_deg = 72.0; c->resort_timeout_s = 1.0; c->max_resorts = 40;
    c->pocket_count = 10; c->release_lo_deg = -8.0; c->release_hi_deg = 14.0; c->park_margin_deg = 3.0; c->park_forward = 0;
    c->hold_kp_nm_per_rad = 0.3; c->hold_kd_nm_per_rad_s = 0.01; c->park_speed_rpm = 15.0; c->park_tolerance_deg = 1.0;
    c->motor_full_duty_torque_nm = 0.19; c->motor_back_emf_nms = 0.0477465;
}

int em9_init(em9_ctrl_t *s, const em9_config_t *c, int target) {
    if (target < 1 || target > 20) return -1;
    memset(s, 0, sizeof(*s));
    s->c = *c; s->target = target; s->state = EM9_SETTLE; s->reason = EM9_REASON_NONE;
    s->armed = 1; s->has_clear_since = 1; s->clear_since = 0.0;
    return 0;
}

static void encoder(em9_ctrl_t *s, double t, int code) {
    if (!s->has_last_code) {
        s->has_last_code = 1; s->last_code = code; s->last_t = t;
        s->angle = code * TAU_ / EM9_ENCODER_COUNTS;
        return;
    }
    int delta = code - s->last_code;
    if (delta > EM9_ENCODER_COUNTS / 2) s->turns -= 1;
    else if (delta < -EM9_ENCODER_COUNTS / 2) s->turns += 1;
    s->last_code = code;
    double angle = (double)(s->turns * EM9_ENCODER_COUNTS + code) * TAU_ / EM9_ENCODER_COUNTS;
    double dt = t - s->last_t;
    if (dt > 0) {
        double raw = (angle - s->angle) / dt;
        s->speed += mind(1.0, dt / 0.01) * (raw - s->speed);
    }
    s->angle = angle; s->last_t = t;
}

static void beam(em9_ctrl_t *s, double t, int blocked) {
    if (blocked) {
        if (!s->has_blocked_since) { s->has_blocked_since = 1; s->blocked_since = t; }
        if (s->armed && t - s->blocked_since >= s->c.beam_on_s) { s->count += 1; s->armed = 0; }
        s->has_clear_since = 0;
    } else {
        s->has_blocked_since = 0;
        if (!s->has_clear_since) { s->has_clear_since = 1; s->clear_since = t; }
        if (!s->armed && t - s->clear_since >= s->c.beam_rearm_s) s->armed = 1;
    }
}

static double duty_for(em9_ctrl_t *s, double torque) {
    double lim = s->c.torque_limit_nm;
    torque = maxd(-lim, mind(lim, torque));
    s->torque_cmd = torque;
    double duty = (torque + s->c.motor_back_emf_nms * s->speed) / s->c.motor_full_duty_torque_nm;
    return maxd(-1.0, mind(1.0, duty));
}

static double hold(em9_ctrl_t *s) {
    if (!s->has_hold) return duty_for(s, 0.0);
    double err = s->hold_angle - s->angle;
    return duty_for(s, s->c.hold_kp_nm_per_rad * err - s->c.hold_kd_nm_per_rad_s * s->speed);
}

static double fault(em9_ctrl_t *s, em9_reason_t r) {
    s->state = EM9_FAULT; s->reason = r; s->has_hold = 1; s->hold_angle = s->angle;
    return hold(s);
}

static double compute_park_target(em9_ctrl_t *s) {
    double pitch = 360.0 / s->c.pocket_count;
    double lo = s->c.release_lo_deg, hi = s->c.release_hi_deg;
    double free_ = pitch - (hi - lo);
    double after = hi + free_ / 2;
    double before = after - pitch;
    double base = s->angle * RAD_TO_DEG;
    double x = 0.0;
    for (int i = 0; i < s->c.pocket_count; i++) {
        double xi = pymod(base + 360.0 * i / s->c.pocket_count + 180.0, 360.0) - 180.0;
        if (before < xi && xi <= after) { x = xi; break; }
    }
    if (s->c.park_forward && x >= lo + 3.0) return s->angle + (after - x) * DEG_TO_RAD;
    return s->angle + (before - x) * DEG_TO_RAD;
}

double em9_step(em9_ctrl_t *s, double t, int code, int blocked, int audit) {
    const em9_config_t *c = &s->c;
    encoder(s, t, code);
    beam(s, t, blocked);
    if (audit) { if (!s->has_audit_since) { s->has_audit_since = 1; s->audit_since = t; } }
    else s->has_audit_since = 0;
    if (s->state == EM9_DONE || s->state == EM9_FAULT) return hold(s);
    if (s->count > s->target) return fault(s, EM9_REASON_OVERCOUNT);
    if (s->count == s->target && s->state != EM9_PARK) {
        s->state = EM9_PARK;
        s->park_target = compute_park_target(s);
    }
    if (s->state == EM9_PARK) {
        double err = s->park_target - s->angle;
        if (fabs(err) <= c->park_tolerance_deg * DEG_TO_RAD && fabs(s->speed) < 0.2) {
            s->state = EM9_DONE; s->done_time = t; s->has_done_time = 1;
            s->has_hold = 1; s->hold_angle = s->park_target;
            return hold(s);
        }
        double vref = maxd(-1.0, mind(1.0, err / (6.0 * DEG_TO_RAD))) * c->park_speed_rpm * TAU_ / 60;
        return duty_for(s, c->kp_nm_per_rad_s * 2 * (vref - s->speed) + c->hold_kp_nm_per_rad * err * 0.2);
    }
    if (t > c->deadline_s) return fault(s, EM9_REASON_DEADLINE);
    if (s->state == EM9_SETTLE) {
        if (t >= c->settle_s) s->state = EM9_RUN;
        return duty_for(s, 0.0);
    }
    double rpm = c->speed_rpm;
    if (c->speed_fast_rpm > 0 && s->count < s->target - c->slow_last) rpm = c->speed_fast_rpm;
    double omega_ref = rpm * TAU_ / 60;
    if (s->state == EM9_RECOVER) {
        double moved = s->recover_angle - s->angle;
        if (moved >= s->recover_deg * DEG_TO_RAD || t - s->recover_start >= s->recover_timeout) {
            s->state = EM9_RUN; s->has_stall_since = 0; s->integral = 0.0;
        } else {
            return duty_for(s, c->kp_nm_per_rad_s * (-omega_ref - s->speed) - c->torque_limit_nm * 0.5);
        }
    }
    if (s->has_audit_since && t >= c->audit_enable_after_s && t - s->audit_since >= c->audit_on_s) {
        s->resorts += 1;
        if (s->resorts > c->max_resorts) return fault(s, EM9_REASON_SINGULATION);
        s->state = EM9_RECOVER; s->recover_start = t; s->recover_angle = s->angle;
        s->recover_deg = c->resort_deg; s->recover_timeout = c->resort_timeout_s;
        s->has_audit_since = 0;
        return duty_for(s, -c->torque_limit_nm);
    }
    if (c->breaker_empty_pockets > 0) {
        double pitch = TAU_ / c->pocket_count;
        long k = (long)floor((s->angle - c->release_hi_deg * DEG_TO_RAD) / pitch);
        if (!s->has_k_max) {
            s->has_k_max = 1; s->k_max = k; s->count_at_cross = s->count;
        } else if (k > s->k_max) {
            s->k_max = k;
            if (s->count >= 1) {
                if (s->count == s->count_at_cross) s->empty_streak += 1;
                else s->empty_streak = 0;
            }
            s->count_at_cross = s->count;
            if (s->empty_streak >= c->breaker_empty_pockets && s->breakers < c->breaker_max) {
                s->breakers += 1; s->empty_streak = 0;
                s->state = EM9_RECOVER; s->recover_start = t; s->recover_angle = s->angle;
                s->recover_deg = c->breaker_reverse_deg; s->recover_timeout = c->breaker_timeout_s;
                return duty_for(s, -c->torque_limit_nm);
            }
        }
    }
    if (c->dither_period_s > 0) {
        if (!s->has_next_dither) { s->has_next_dither = 1; s->next_dither = t + c->dither_period_s; }
        else if (t >= s->next_dither) {
            s->next_dither = t + c->dither_period_s;
            s->state = EM9_RECOVER; s->recover_start = t; s->recover_angle = s->angle;
            s->recover_deg = c->dither_reverse_deg; s->recover_timeout = c->dither_timeout_s;
            return duty_for(s, -c->torque_limit_nm);
        }
    }
    double err = omega_ref - s->speed;
    s->integral += err * 0.00025;
    s->integral = maxd(-1.0, mind(1.0, s->integral));
    double torque = c->kp_nm_per_rad_s * err + c->ki_nm_per_rad * s->integral;
    int saturated = torque >= c->torque_limit_nm;
    if (saturated) s->integral -= err * 0.00025;
    if (saturated && s->speed < c->stall_speed_fraction * omega_ref) {
        if (!s->has_stall_since) { s->has_stall_since = 1; s->stall_since = t; }
        else if (t - s->stall_since >= c->stall_window_s) {
            s->recoveries += 1;
            if (s->recoveries > c->max_recoveries) return fault(s, EM9_REASON_JAM);
            s->state = EM9_RECOVER; s->recover_start = t; s->recover_angle = s->angle;
            if (c->recover_escalate_deg > 0) {
                if (s->has_last_stall && fabs(s->angle - s->last_stall_angle) < c->recover_same_deg * DEG_TO_RAD) s->stall_repeat += 1;
                else s->stall_repeat = 0;
                s->has_last_stall = 1; s->last_stall_angle = s->angle;
                double deg = mind(c->reverse_deg + s->stall_repeat * c->recover_escalate_deg, c->recover_max_deg);
                s->recover_deg = deg; s->recover_timeout = c->reverse_timeout_s * (deg / c->reverse_deg);
            } else {
                s->recover_deg = c->reverse_deg; s->recover_timeout = c->reverse_timeout_s;
            }
            return duty_for(s, -c->torque_limit_nm);
        }
    } else {
        s->has_stall_since = 0;
    }
    (void)clampd;
    return duty_for(s, torque);
}
