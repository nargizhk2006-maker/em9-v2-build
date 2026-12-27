/* EM9 v2 helper maths outside validated control layers */
#ifndef EM9_CAL_H
#define EM9_CAL_H

#include <math.h>

static inline int em9_index_cal(double band_width_deg, double rev_minus_entry_deg, double centre_deg, double hyst_deg,
                                double *entry_assign_deg, double *fwd_assign_deg, double *rev_assign_deg, double *backlash_deg) {
    double half = band_width_deg / 2.0;
    double b = rev_minus_entry_deg + 2.0 * hyst_deg;
    *entry_assign_deg = centre_deg - half + hyst_deg;
    *fwd_assign_deg = centre_deg + half + hyst_deg;
    *rev_assign_deg = centre_deg - half - hyst_deg + b;
    *backlash_deg = b;
    return band_width_deg >= 4.0 && band_width_deg <= 20.0 && b >= -0.3 && b <= 2.5;
}

static inline int em9_weight_verdict(double delta_mg, int n, double unit_mg, double tol_units, double *pieces_by_weight) {
    double est = delta_mg / unit_mg;
    if (pieces_by_weight) *pieces_by_weight = est;
    if (fabs(est - (double)n) <= tol_units) return 0;
    int k = (int)lround(est) - n;
    if (k == 0) k = est > (double)n ? 1 : -1;
    return k;
}

#define EM9_PIECE_CAL_MIN 20
#define EM9_PIECE_CAL_MAX 100
#define EM9_PIECE_CAL_STEP 10
#define EM9_PIECE_CAL_DEFAULT 40
#define EM9_PIECE_MG_MIN 20.0
#define EM9_PIECE_MG_MAX 2000.0
#define EM9_PIECE_CAL_NET_MAX_MG 60000.0

static inline int em9_piece_mass(double net_mg, int pieces, double *unit_mg) {
    if (pieces < EM9_PIECE_CAL_MIN || pieces > EM9_PIECE_CAL_MAX) return 0;
    if (!(net_mg > 0.0) || net_mg > EM9_PIECE_CAL_NET_MAX_MG) return 0;
    double u = net_mg / (double)pieces;
    if (u < EM9_PIECE_MG_MIN || u > EM9_PIECE_MG_MAX) return 0;
    *unit_mg = u;
    return 1;
}

#endif
