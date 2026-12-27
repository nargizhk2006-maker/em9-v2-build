#include "em9_count_flag.h"

static void row_init(em9_row_t *r, double on_s, double rearm_s) {
    r->on_s = on_s; r->rearm_s = rearm_s;
    r->count = 0; r->armed = 1; r->has_blocked_since = 0; r->has_clear_since = 1;
    r->blocked_since = 0.0; r->clear_since = 0.0; r->last_count_t = -1.0;
}

static void row_step(em9_row_t *r, double t, int blocked) {
    if (blocked) {
        if (!r->has_blocked_since) { r->has_blocked_since = 1; r->blocked_since = t; }
        if (r->armed && t - r->blocked_since >= r->on_s) { r->count += 1; r->armed = 0; r->last_count_t = t; }
        r->has_clear_since = 0;
    } else {
        r->has_blocked_since = 0;
        if (!r->has_clear_since) { r->has_clear_since = 1; r->clear_since = t; }
        if (!r->armed && t - r->clear_since >= r->rearm_s) r->armed = 1;
    }
}

void em9_flag_init(em9_flag_t *f, unsigned a_bits, unsigned b_bits, double on_s, double rearm_s) {
    f->a_bits = a_bits; f->b_bits = b_bits;
    row_init(&f->a, on_s, rearm_s);
    row_init(&f->b, on_s, rearm_s);
}

void em9_flag_step(em9_flag_t *f, double t, unsigned mask, int counting) {
    unsigned m = counting ? mask : 0u;
    row_step(&f->a, t, (m & f->a_bits) != 0u);
    row_step(&f->b, t, (m & f->b_bits) != 0u);
}

int em9_flag_raised(const em9_flag_t *f, int controller_count) {
    return f->a.count != controller_count || f->b.count != controller_count;
}
