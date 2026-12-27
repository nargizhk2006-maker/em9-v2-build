#ifndef EM9_CONTROLLER_H
#define EM9_CONTROLLER_H

#include <stdint.h>

#define EM9_ENCODER_COUNTS 4096

typedef enum { EM9_SETTLE = 0, EM9_RUN, EM9_RECOVER, EM9_PARK, EM9_DONE, EM9_FAULT } em9_state_t;
typedef enum { EM9_REASON_NONE = 0, EM9_REASON_OVERCOUNT, EM9_REASON_DEADLINE, EM9_REASON_JAM, EM9_REASON_SINGULATION } em9_reason_t;

typedef struct {
    double settle_s, speed_rpm, torque_limit_nm, kp_nm_per_rad_s, ki_nm_per_rad;
    double beam_on_s, beam_rearm_s, stall_window_s, stall_speed_fraction;
    double reverse_deg, reverse_timeout_s;
    int max_recoveries;
    double deadline_s;
    double dither_period_s, dither_reverse_deg, dither_timeout_s;
    double speed_fast_rpm; int slow_last;
    int breaker_empty_pockets; double breaker_reverse_deg, breaker_timeout_s; int breaker_max;
    double recover_escalate_deg, recover_max_deg, recover_same_deg;
    double audit_on_s, audit_enable_after_s, resort_deg, resort_timeout_s;
    int max_resorts;
    int pocket_count;
    double release_lo_deg, release_hi_deg, park_margin_deg;
    int park_forward;
    double hold_kp_nm_per_rad, hold_kd_nm_per_rad_s, park_speed_rpm, park_tolerance_deg;
    double motor_full_duty_torque_nm, motor_back_emf_nms;
} em9_config_t;

typedef struct {
    em9_config_t c;
    int target;
    em9_state_t state;
    em9_reason_t reason;
    int count, recoveries, resorts;
    int has_audit_since; double audit_since;
    double done_time; int has_done_time;
    int has_last_code; int last_code; long turns; double last_t;
    double angle, speed, integral;
    int has_blocked_since; double blocked_since;
    int has_clear_since; double clear_since;
    int armed;
    int has_stall_since; double stall_since;
    double recover_start, recover_angle, recover_deg, recover_timeout;
    int has_next_dither; double next_dither;
    int breakers; int has_k_max; long k_max; int count_at_cross; int empty_streak;
    int has_last_stall; double last_stall_angle; int stall_repeat;
    double park_target;
    int has_hold; double hold_angle;
    double torque_cmd;
} em9_ctrl_t;

void em9_default_config(em9_config_t *c);
int em9_init(em9_ctrl_t *s, const em9_config_t *c, int target);
double em9_step(em9_ctrl_t *s, double t, int encoder_code, int beam_blocked, int audit_blocked);

#endif
