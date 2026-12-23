/*
 * fcs_filters.c - discrete sensor filters (Tustin with frequency prewarp).
 */
#include <math.h>
#include "fcs_internal.h"

/* analog notch (s^2 + 2 zn w s + w^2) / (s^2 + 2 zd w s + w^2) */
/* @implements LLR-010 */
void fcs_notch_init(fcs_biquad_t *f, float hz, float zn, float zd, float dt)
{
    const float k = 2.0f / dt;
    const float w = k * tanf(FCS_PI * hz * dt);   /* prewarped, rad/s */
    const float kk = k * k;
    const float ww = w * w;
    const float a0 = kk + (2.0f * zd * w * k) + ww;
    f->b0 = (kk + (2.0f * zn * w * k) + ww) / a0;
    f->b1 = (2.0f * (ww - kk)) / a0;
    f->b2 = (kk - (2.0f * zn * w * k) + ww) / a0;
    f->a1 = (2.0f * (ww - kk)) / a0;
    f->a2 = (kk - (2.0f * zd * w * k) + ww) / a0;
    fcs_biquad_reset(f, 0.0f);
}

/* analog first-order low-pass w / (s + w) */
/* @implements LLR-011 */
void fcs_lpf1_init(fcs_biquad_t *f, float hz, float dt)
{
    const float k = 2.0f / dt;
    const float w = k * tanf(FCS_PI * hz * dt);
    f->b0 = w / (k + w);
    f->b1 = f->b0;
    f->b2 = 0.0f;
    f->a1 = (w - k) / (k + w);
    f->a2 = 0.0f;
    fcs_biquad_reset(f, 0.0f);
}

/* Direct form I. */
/* @implements LLR-010, LLR-011 */
float fcs_biquad_step(fcs_biquad_t *f, float x)
{
    const float y = (f->b0 * x) + (f->b1 * f->x1) + (f->b2 * f->x2)
                  - (f->a1 * f->y1) - (f->a2 * f->y2);
    f->x2 = f->x1;
    f->x1 = x;
    f->y2 = f->y1;
    f->y1 = y;
    return y;
}

/* Set the filter to steady state for a constant input x (unity DC gain). */
/* @implements LLR-012 */
void fcs_biquad_reset(fcs_biquad_t *f, float x)
{
    f->x1 = x;
    f->x2 = x;
    f->y1 = x;
    f->y2 = x;
}
