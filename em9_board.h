#ifndef EM9_BOARD_H
#define EM9_BOARD_H

#include "em9_controller.h"

#define EM9_TICK_S 0.00025

typedef enum { EM9B_BOOT = 0, EM9B_HOMING, EM9B_CORE, EM9B_FAULT, EM9B_SEEK } em9b_state_t;
typedef enum { EM9B_REASON_NONE = 0, EM9B_PASSAGE_BEFORE_CORE, EM9B_INDEX_NOT_FOUND, EM9B_INDEX_SLIP } em9b_reason_t;

typedef struct {
    int boot_home;
    double stored_phase_deg;
    double settle_s, cpr_disc, hall_half_width_deg;
    int has_hall_center; double hall_center_deg;
    double homing_speed_rpm, homing_max_deg, homing_timeout_s, sync_slew_deg_s, sync_max_deg;
    int has_fwd_assign; double hall_fwd_assign_deg;
    int has_rev_assign; double hall_rev_assign_deg;
    double seek_fwd_deg;
    int has_entry_assign; double hall_entry_assign_deg;
} em9b_config_t;

typedef struct {
    em9_ctrl_t core;
    em9b_config_t c;
    em9b_state_t state;
    em9b_reason_t reason;
    double pitch, fwd_assign, rev_assign, entry_assign, k;
    double seek_t0;
    int has_last_q; long last_q; double last_t;
    double speed;
    int has_hall_prev; int hall_prev;
    double home_start_t; long home_start_q;
    double offset, slew_left, hold;
    int pending_stored; double stored;
    int has_homing_s; double homing_s;
    int resyncs;
} em9b_t;

void em9b_default_config(em9b_config_t *c);
double em9b_park_phase_deg(const em9_config_t *core);
int em9b_init(em9b_t *b, const em9_config_t *core, const em9b_config_t *c, int target);
double em9b_step(em9b_t *b, double t, long quad_count, int hall_active, unsigned beam_mask);
int em9b_code12(double est);

#endif
