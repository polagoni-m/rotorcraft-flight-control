/* test_filters.c - sensor filter tests (fcs_filters.c). */
#include "unit.h"

/* steady-state gain of a filter for a sinusoid at hz (peak ratio) */
static float sine_gain(fcs_biquad_t *f, float hz)
{
    int i;
    float peak = 0.0f;
    const int n = 2000;
    for (i = 0; i < n; i++) {
        const float x = sinf(2.0f * FCS_PI * hz * (float)i * FCS_DT_S);
        const float y = fcs_biquad_step(f, x);
        if ((i > (n / 2)) && (fabsf(y) > peak)) {
            peak = fabsf(y);
        }
    }
    return peak;
}

/* @verifies LLR-010 @kind normal */
static void t_notch(void)
{
    fcs_biquad_t f;
    float g;
    fcs_notch_init(&f, FCS_NOTCH_HZ, FCS_NOTCH_ZETA_NUM, FCS_NOTCH_ZETA_DEN, FCS_DT_S);
    g = sine_gain(&f, FCS_NOTCH_HZ);
    CHECK(20.0f * log10f(g) < -18.0f);          /* deep attenuation at 2/rev */
    fcs_notch_init(&f, FCS_NOTCH_HZ, FCS_NOTCH_ZETA_NUM, FCS_NOTCH_ZETA_DEN, FCS_DT_S);
    g = sine_gain(&f, 0.5f);
    CHECK(fabsf(20.0f * log10f(g)) < 0.1f);     /* passes the control band */
    CHECK_NEAR(f.b0 + f.b1 + f.b2, 1.0f + f.a1 + f.a2, 1e-5);   /* unity DC gain */
}

/* @verifies LLR-011 @kind normal */
static void t_lpf(void)
{
    fcs_biquad_t f;
    float g;
    fcs_lpf1_init(&f, FCS_GYRO_LPF_HZ, FCS_DT_S);
    g = sine_gain(&f, FCS_GYRO_LPF_HZ);
    CHECK_NEAR(20.0f * log10f(g), -3.0f, 0.3f); /* prewarped corner */
    fcs_lpf1_init(&f, FCS_GYRO_LPF_HZ, FCS_DT_S);
    g = sine_gain(&f, 0.2f);
    CHECK(fabsf(20.0f * log10f(g)) < 0.05f);
}

/* @verifies LLR-012 @kind normal */
static void t_reset(void)
{
    fcs_biquad_t f;
    int i;
    float y = 0.0f;
    fcs_notch_init(&f, FCS_NOTCH_HZ, FCS_NOTCH_ZETA_NUM, FCS_NOTCH_ZETA_DEN, FCS_DT_S);
    fcs_biquad_reset(&f, 0.25f);
    for (i = 0; i < 10; i++) {
        y = fcs_biquad_step(&f, 0.25f);
        CHECK_NEAR(y, 0.25f, 1e-5);
    }
}

const test_case_t FILTER_TESTS[] = {
    { "T-FIL-01 notch attenuation and passband", t_notch },
    { "T-FIL-02 low-pass corner", t_lpf },
    { "T-FIL-03 steady-state reset", t_reset },
    { NULL, NULL }
};
