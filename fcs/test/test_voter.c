/* test_voter.c - redundancy management tests (fcs_voter.c). */
#include <string.h>
#include "unit.h"

static const float THR[FCS_MAXSIG] = { 0.06f, 0.06f, 0.06f, 0.05f, 0.05f, 0.05f };
static const uint8_t NOANG[FCS_MAXSIG] = { 0u, 0u, 0u, 0u, 0u, 0u };
static const uint8_t HEAD[FCS_MAXSIG] = { 0u, 0u, 0u, 0u, 0u, 1u };

static void fill(float l[FCS_NLANE][FCS_MAXSIG], float v)
{
    uint32_t k;
    uint32_t j;
    for (k = 0u; k < FCS_NLANE; k++) {
        for (j = 0u; j < FCS_MAXSIG; j++) {
            l[k][j] = v;
        }
    }
}

static void vote(fcs_monitor_t *m, float l[FCS_NLANE][FCS_MAXSIG], const uint8_t *valid,
                 const uint8_t *ang, float *v, int frames)
{
    int i;
    for (i = 0; i < frames; i++) {
        fcs_vote_group(m, &l[0][0], 6u, valid, THR, ang, v);
    }
}

/* @verifies LLR-002 @kind normal */
static void t_mid3(void)
{
    CHECK_NEAR(fcs_mid3(1.0f, 2.0f, 3.0f), 2.0f, 0.0f);
    CHECK_NEAR(fcs_mid3(3.0f, 2.0f, 1.0f), 2.0f, 0.0f);
    CHECK_NEAR(fcs_mid3(2.0f, 3.0f, 1.0f), 2.0f, 0.0f);
    CHECK_NEAR(fcs_mid3(1.0f, 3.0f, 2.0f), 2.0f, 0.0f);
    CHECK_NEAR(fcs_mid3(2.0f, 1.0f, 3.0f), 2.0f, 0.0f);
    CHECK_NEAR(fcs_mid3(5.0f, 5.0f, 5.0f), 5.0f, 0.0f);
}

/* @verifies LLR-001 @kind robustness */
static void t_finite(void)
{
    const float zero = 0.0f;
    CHECK(fcs_is_finite(1.0f) == 1u);
    CHECK(fcs_is_finite(zero / zero) == 0u);         /* NaN */
    CHECK(fcs_is_finite(1.0f / zero) == 0u);         /* +inf */
    CHECK(fcs_is_finite(-1.0f / zero) == 0u);        /* -inf */
    CHECK(fcs_is_finite(2.0e6f) == 0u);              /* out of range */
}

/* @verifies LLR-009 @kind normal */
static void t_wrap(void)
{
    CHECK_NEAR(fcs_wrap_pi(0.5f), 0.5f, 1e-6);
    CHECK_NEAR(fcs_wrap_pi(3.5f), 3.5f - 6.2831853f, 1e-5);
    CHECK_NEAR(fcs_wrap_pi(-3.5f), -3.5f + 6.2831853f, 1e-5);
    CHECK_NEAR(fcs_wrap_pi(-7.0f), -7.0f + 6.2831853f, 1e-5);
}

/* @verifies LLR-002, LLR-001 @kind normal */
static void t_triplex_nominal(void)
{
    fcs_monitor_t m;
    float l[FCS_NLANE][FCS_MAXSIG];
    float v[FCS_MAXSIG] = { 0 };
    const uint8_t valid[3] = { 1u, 1u, 1u };
    fcs_monitor_init(&m);
    fill(l, 0.1f);
    l[0][0] = 0.11f;
    l[2][0] = 0.09f;
    vote(&m, l, valid, NOANG, v, 1);
    CHECK_NEAR(v[0], 0.1f, 1e-6);
    CHECK(m.nused == 3u);
    CHECK(m.mask == 7u);
}

/* @verifies LLR-006, LLR-002 @kind normal */
static void t_hardover_isolation(void)
{
    fcs_monitor_t m;
    float l[FCS_NLANE][FCS_MAXSIG];
    float v[FCS_MAXSIG] = { 0 };
    const uint8_t valid[3] = { 1u, 1u, 1u };
    fcs_monitor_init(&m);
    fill(l, 0.0f);
    l[1][0] = 0.5f;                     /* lane 1 roll-rate hardover */
    vote(&m, l, valid, NOANG, v, (int)FCS_PERSIST_FRAMES - 1);
    CHECK_NEAR(v[0], 0.0f, 1e-6);      /* median rejects the bad lane at once */
    CHECK(m.isolated[1] == 0u);
    CHECK(m.nused == 3u);
    vote(&m, l, valid, NOANG, v, 1);
    CHECK(m.isolated[1] == 1u);
    CHECK(m.nused == 2u);
    CHECK(m.mask == 5u);
    l[1][0] = 0.0f;                     /* isolation is latched */
    vote(&m, l, valid, NOANG, v, 5);
    CHECK(m.isolated[1] == 1u);
    CHECK(m.nused == 2u);
}

/* @verifies LLR-006 @kind robustness */
static void t_miscompare_not_persistent(void)
{
    fcs_monitor_t m;
    float l[FCS_NLANE][FCS_MAXSIG];
    float v[FCS_MAXSIG] = { 0 };
    const uint8_t valid[3] = { 1u, 1u, 1u };
    fcs_monitor_init(&m);
    fill(l, 0.0f);
    l[2][3] = 0.2f;
    vote(&m, l, valid, NOANG, v, (int)FCS_PERSIST_FRAMES - 1);
    l[2][3] = 0.0f;
    vote(&m, l, valid, NOANG, v, 1);
    CHECK(m.miscount[2] == 0u);
    l[2][3] = 0.2f;
    vote(&m, l, valid, NOANG, v, (int)FCS_PERSIST_FRAMES - 1);
    CHECK(m.isolated[2] == 0u);
    CHECK(m.nused == 3u);
}

/* @verifies LLR-003, LLR-004 @kind normal */
static void t_duplex_simplex(void)
{
    fcs_monitor_t m;
    float l[FCS_NLANE][FCS_MAXSIG];
    float v[FCS_MAXSIG] = { 0 };
    uint8_t valid[3] = { 1u, 0u, 1u };
    fcs_monitor_init(&m);
    fill(l, 0.0f);
    l[0][0] = 0.02f;
    l[2][0] = 0.04f;
    vote(&m, l, valid, NOANG, v, 1);
    CHECK_NEAR(v[0], 0.03f, 1e-6);
    CHECK(m.nused == 2u);
    valid[2] = 0u;
    vote(&m, l, valid, NOANG, v, 1);
    CHECK_NEAR(v[0], 0.02f, 1e-6);
    CHECK(m.nused == 1u);
}

/* @verifies LLR-005 @kind robustness */
static void t_no_lanes(void)
{
    fcs_monitor_t m;
    float l[FCS_NLANE][FCS_MAXSIG];
    float v[FCS_MAXSIG] = { 0 };
    uint8_t valid[3] = { 1u, 1u, 1u };
    fcs_monitor_init(&m);
    fill(l, 0.3f);
    vote(&m, l, valid, NOANG, v, 1);
    valid[0] = 0u;
    valid[1] = 0u;
    valid[2] = 0u;
    fill(l, 9.0f);
    vote(&m, l, valid, NOANG, v, 1);
    CHECK_NEAR(v[0], 0.3f, 1e-6);       /* last good value held */
    CHECK(m.failed == 1u);
    CHECK(m.nused == 0u);
    /* failure is latched: lanes valid again are not used */
    valid[0] = 1u;
    valid[1] = 1u;
    valid[2] = 1u;
    vote(&m, l, valid, NOANG, v, 3);
    CHECK(m.failed == 1u);
    CHECK(m.nused == 0u);
    CHECK_NEAR(v[0], 0.3f, 1e-6);
}

/* @verifies LLR-007, LLR-001 @kind robustness */
static void t_invalid_flag(void)
{
    fcs_monitor_t m;
    float l[FCS_NLANE][FCS_MAXSIG];
    float v[FCS_MAXSIG] = { 0 };
    uint8_t valid[3] = { 1u, 1u, 0u };
    fcs_monitor_init(&m);
    fill(l, 0.0f);
    vote(&m, l, valid, NOANG, v, 1);
    CHECK(m.nused == 2u);               /* excluded in the same frame */
    valid[2] = 1u;
    vote(&m, l, valid, NOANG, v, 1);
    CHECK(m.nused == 3u);               /* transient invalid: back in use */
    valid[2] = 0u;
    vote(&m, l, valid, NOANG, v, (int)FCS_PERSIST_FRAMES);
    CHECK(m.isolated[2] == 1u);
    valid[2] = 1u;
    vote(&m, l, valid, NOANG, v, 2);
    CHECK(m.nused == 2u);               /* latched after persistence */
    /* counters saturate instead of wrapping during a long outage */
    valid[2] = 0u;
    vote(&m, l, valid, NOANG, v, 300);
    CHECK(m.invcount[2] == 255u);
    CHECK(m.isolated[2] == 1u);
}

/* @verifies LLR-001, LLR-007 @kind robustness */
static void t_nan_lane(void)
{
    fcs_monitor_t m;
    float l[FCS_NLANE][FCS_MAXSIG];
    float v[FCS_MAXSIG] = { 0 };
    const uint8_t valid[3] = { 1u, 1u, 1u };
    const float zero = 0.0f;
    fcs_monitor_init(&m);
    fill(l, 0.1f);
    l[0][4] = zero / zero;
    vote(&m, l, valid, NOANG, v, 1);
    CHECK(m.nused == 2u);
    CHECK(fcs_is_finite(v[4]) == 1u);
    CHECK_NEAR(v[4], 0.1f, 1e-6);
    vote(&m, l, valid, NOANG, v, (int)FCS_PERSIST_FRAMES);
    CHECK(m.isolated[0] == 1u);
}

/* @verifies LLR-008 @kind normal */
static void t_duplex_miscompare(void)
{
    fcs_monitor_t m;
    float l[FCS_NLANE][FCS_MAXSIG];
    float v[FCS_MAXSIG] = { 0 };
    const uint8_t valid[3] = { 0u, 1u, 1u };
    fcs_monitor_init(&m);
    fill(l, 0.0f);
    l[2][3] = 0.08f;
    vote(&m, l, valid, NOANG, v, (int)FCS_PERSIST_FRAMES - 1);
    CHECK(m.failed == 0u);
    CHECK(m.dual_miscompare == 1u);
    l[2][3] = 0.0f;
    vote(&m, l, valid, NOANG, v, 1);    /* not persistent: counter cleared */
    CHECK(m.dualcount == 0u);
    l[2][3] = 0.08f;
    vote(&m, l, valid, NOANG, v, (int)FCS_PERSIST_FRAMES);
    CHECK(m.failed == 1u);
    CHECK(m.nused == 0u);
}

/* @verifies LLR-009 @kind normal */
static void t_heading_wrap_vote(void)
{
    fcs_monitor_t m;
    float l[FCS_NLANE][FCS_MAXSIG];
    float v[FCS_MAXSIG] = { 0 };
    uint8_t valid[3] = { 1u, 1u, 1u };
    fcs_monitor_init(&m);
    fill(l, 0.0f);
    l[0][5] = 3.13f;
    l[1][5] = -3.13f;                   /* 3.153 after unwrapping */
    l[2][5] = 3.12f;
    vote(&m, l, valid, HEAD, v, (int)FCS_PERSIST_FRAMES + 1);
    CHECK_NEAR(v[5], 3.13f, 1e-4);
    CHECK(m.nused == 3u);               /* no false miscompare across +/-pi */
    valid[1] = 0u;
    valid[2] = 0u;
    vote(&m, l, valid, HEAD, v, 1);     /* single lane angle signal */
    CHECK_NEAR(v[5], 3.13f, 1e-6);
    valid[0] = 1u;
    valid[1] = 1u;
    valid[2] = 0u;
    vote(&m, l, valid, HEAD, v, 1);     /* duplex average across the wrap */
    CHECK(fabsf(fabsf(v[5]) - 3.1416f) < 0.02f);
}

/* Threshold boundary: a difference equal to the threshold is not a
 * miscompare ("more than"); the next float above it is. */
/* @verifies LLR-006 @kind robustness */
static void t_triplex_threshold_boundary(void)
{
    fcs_monitor_t m;
    float l[FCS_NLANE][FCS_MAXSIG];
    float v[FCS_MAXSIG] = { 0 };
    const uint8_t valid[3] = { 1u, 1u, 1u };
    fcs_monitor_init(&m);
    fill(l, 0.0f);
    l[2][3] = THR[3];                   /* |lane - vote| == threshold */
    vote(&m, l, valid, NOANG, v, (int)FCS_PERSIST_FRAMES + 2);
    CHECK(m.miscount[2] == 0u);
    CHECK(m.isolated[2] == 0u);
    CHECK(m.nused == 3u);
    l[2][3] = nextafterf(THR[3], 1.0f); /* just above the threshold */
    vote(&m, l, valid, NOANG, v, (int)FCS_PERSIST_FRAMES);
    CHECK(m.isolated[2] == 1u);
    CHECK(m.nused == 2u);
}

/* @verifies LLR-008 @kind robustness */
static void t_duplex_threshold_boundary(void)
{
    fcs_monitor_t m;
    float l[FCS_NLANE][FCS_MAXSIG];
    float v[FCS_MAXSIG] = { 0 };
    const uint8_t valid[3] = { 0u, 1u, 1u };
    fcs_monitor_init(&m);
    fill(l, 0.0f);
    l[2][0] = THR[0];                   /* lane difference == threshold */
    vote(&m, l, valid, NOANG, v, (int)FCS_PERSIST_FRAMES + 2);
    CHECK(m.dualcount == 0u);
    CHECK(m.dual_miscompare == 0u);
    CHECK(m.failed == 0u);
    CHECK(m.nused == 2u);
    l[2][0] = nextafterf(THR[0], 1.0f); /* just above the threshold */
    vote(&m, l, valid, NOANG, v, (int)FCS_PERSIST_FRAMES);
    CHECK(m.failed == 1u);
}

const test_case_t VOTER_TESTS[] = {
    { "T-VOT-01 mid-value select", t_mid3 },
    { "T-VOT-02 finite check", t_finite },
    { "T-VOT-03 angle wrap", t_wrap },
    { "T-VOT-04 triplex nominal", t_triplex_nominal },
    { "T-VOT-05 hardover isolation", t_hardover_isolation },
    { "T-VOT-06 miscompare not persistent", t_miscompare_not_persistent },
    { "T-VOT-07 duplex and simplex voting", t_duplex_simplex },
    { "T-VOT-08 no usable lane", t_no_lanes },
    { "T-VOT-09 invalid flag", t_invalid_flag },
    { "T-VOT-10 NaN lane", t_nan_lane },
    { "T-VOT-11 duplex miscompare", t_duplex_miscompare },
    { "T-VOT-12 heading vote across +/-pi", t_heading_wrap_vote },
    { "T-VOT-13 triplex miscompare at the threshold", t_triplex_threshold_boundary },
    { "T-VOT-14 duplex miscompare at the threshold", t_duplex_threshold_boundary },
    { NULL, NULL }
};
