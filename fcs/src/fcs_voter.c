/*
 * fcs_voter.c - triplex sensor voting and lane monitoring.
 *
 * One monitor object per sensor group (AHRS: p q r / phi theta psi,
 * air data: ias alt hdot).  A lane is the whole output of one sensor unit,
 * so a miscompare on any signal of a lane counts against that lane.
 */
#include <math.h>
#include "fcs_internal.h"

/* @implements LLR-001 */
uint8_t fcs_is_finite(float x)
{
    uint8_t ok = 0u;
    /* x == x is false only for NaN; the bound rejects +/-inf */
    if ((x == x) && (fabsf(x) < FCS_FINITE_MAX)) {
        ok = 1u;
    }
    return ok;
}

/* @implements LLR-009 */
float fcs_wrap_pi(float a)
{
    float r = fmodf(a + FCS_PI, 2.0f * FCS_PI);
    if (r < 0.0f) {
        r += 2.0f * FCS_PI;
    }
    return r - FCS_PI;
}

/* @implements LLR-002 */
float fcs_mid3(float a, float b, float c)
{
    float lo = a;
    float hi = b;
    float mid;
    if (a > b) {
        lo = b;
        hi = a;
    }
    if (c < lo) {
        mid = lo;
    } else if (c > hi) {
        mid = hi;
    } else {
        mid = c;
    }
    return mid;
}

void fcs_monitor_init(fcs_monitor_t *m)
{
    uint32_t k;
    for (k = 0u; k < FCS_NLANE; k++) {
        m->isolated[k] = 0u;
        m->miscount[k] = 0u;
        m->invcount[k] = 0u;
    }
    m->dualcount = 0u;
    m->failed = 0u;
    m->nused = 0u;
    m->mask = 0u;
    m->dual_miscompare = 0u;
}

static uint8_t sat_inc(uint8_t c)
{
    uint8_t r = c;
    if (r < 255u) {
        r++;
    }
    return r;
}

/*
 * Vote nsig signals (<= FCS_MAXSIG) from three lanes.
 * lanes is a row-major [FCS_NLANE][FCS_MAXSIG] array.
 * voted[] holds the previous voted values on entry; they are kept when no
 * lane is usable.
 */
/* @implements LLR-001, LLR-002, LLR-003, LLR-004, LLR-005, LLR-006, LLR-007, LLR-008, LLR-009 */
void fcs_vote_group(fcs_monitor_t *m, const float *lanes, uint32_t nsig,
                    const uint8_t valid[FCS_NLANE], const float thr[FCS_MAXSIG],
                    const uint8_t is_angle[FCS_MAXSIG], float voted[FCS_MAXSIG])
{
    uint8_t use[FCS_NLANE];
    uint8_t bad[FCS_NLANE];
    uint32_t k;
    uint32_t j;
    uint8_t n = 0u;
    uint8_t dual_bad = 0u;

    /* lane usability (LLR-001) and invalid-lane persistence (LLR-007) */
    for (k = 0u; k < FCS_NLANE; k++) {
        uint8_t fin = 1u;
        for (j = 0u; j < nsig; j++) {
            if (fcs_is_finite(lanes[(k * FCS_MAXSIG) + j]) == 0u) {
                fin = 0u;
            }
        }
        bad[k] = 0u;
        use[k] = 0u;
        if ((valid[k] != 0u) && (fin != 0u)) {
            m->invcount[k] = 0u;
        } else {
            m->invcount[k] = sat_inc(m->invcount[k]);
            if (m->invcount[k] >= FCS_PERSIST_FRAMES_U8) {
                m->isolated[k] = 1u;
            }
        }
        if ((m->invcount[k] == 0u) && (m->isolated[k] == 0u) && (m->failed == 0u)) {
            use[k] = 1u;
            n++;
        }
    }

    for (j = 0u; j < nsig; j++) {
        float x[FCS_NLANE];
        uint8_t idx[FCS_NLANE];
        uint8_t c = 0u;
        for (k = 0u; k < FCS_NLANE; k++) {
            if (use[k] != 0u) {
                idx[c] = (uint8_t)k;
                x[c] = lanes[(k * FCS_MAXSIG) + j];
                c++;
            }
        }
        /* angle signals: unwrap about the first used lane (LLR-009) */
        if ((is_angle[j] != 0u) && (c > 1u)) {
            uint8_t i;
            for (i = 1u; i < c; i++) {
                x[i] = x[0] + fcs_wrap_pi(x[i] - x[0]);
            }
        }
        if (c == 3u) {
            float v = fcs_mid3(x[0], x[1], x[2]);       /* LLR-002 */
            uint8_t i;
            for (i = 0u; i < 3u; i++) {
                if (fabsf(x[i] - v) > thr[j]) {        /* LLR-006 */
                    bad[idx[i]] = 1u;
                }
            }
            voted[j] = v;
        } else if (c == 2u) {
            voted[j] = 0.5f * (x[0] + x[1]);           /* LLR-003 */
            if (fabsf(x[0] - x[1]) > thr[j]) {         /* LLR-008 */
                dual_bad = 1u;
            }
        } else if (c == 1u) {
            voted[j] = x[0];                           /* LLR-004 */
        } else {
            /* LLR-005: no usable lane, hold last voted value */
        }
        if (is_angle[j] != 0u) {
            voted[j] = fcs_wrap_pi(voted[j]);
        }
    }

    /* miscompare persistence and isolation (LLR-006) */
    for (k = 0u; k < FCS_NLANE; k++) {
        if (bad[k] != 0u) {
            m->miscount[k] = sat_inc(m->miscount[k]);
            if (m->miscount[k] >= FCS_PERSIST_FRAMES_U8) {
                m->isolated[k] = 1u;
            }
        } else {
            m->miscount[k] = 0u;
        }
    }

    /* duplex miscompare cannot be isolated: fail the group (LLR-008) */
    if (dual_bad != 0u) {
        m->dualcount = sat_inc(m->dualcount);
        if (m->dualcount >= FCS_PERSIST_FRAMES_U8) {
            m->failed = 1u;
        }
    } else {
        m->dualcount = 0u;
    }
    m->dual_miscompare = dual_bad;

    /* LLR-005: zero usable lanes latches group failure */
    if (n == 0u) {
        m->failed = 1u;
    }
    m->nused = 0u;
    m->mask = 0u;
    if (m->failed == 0u) {
        for (k = 0u; k < FCS_NLANE; k++) {
            if ((use[k] != 0u) && (m->isolated[k] == 0u)) {
                m->nused++;
                m->mask = (uint8_t)(m->mask | (uint8_t)(1u << k));
            }
        }
    }
}
