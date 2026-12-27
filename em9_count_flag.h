#ifndef EM9_COUNT_FLAG_H
#define EM9_COUNT_FLAG_H

#ifdef __cplusplus
extern "C" {
#endif

#define EM9_FLAG_ROW_A_BITS 0x55u
#define EM9_FLAG_ROW_B_BITS 0x2Au
#define EM9_FLAG_REARM_S    0.002

typedef struct {
    double on_s, rearm_s;
    int count, armed, has_blocked_since, has_clear_since;
    double blocked_since, clear_since;
    double last_count_t;
} em9_row_t;

typedef struct {
    em9_row_t a, b;
    unsigned a_bits, b_bits;
} em9_flag_t;

void em9_flag_init(em9_flag_t *f, unsigned a_bits, unsigned b_bits, double on_s, double rearm_s);
void em9_flag_step(em9_flag_t *f, double t, unsigned mask, int counting);
int em9_flag_raised(const em9_flag_t *f, int controller_count);

#ifdef __cplusplus
}
#endif
#endif
