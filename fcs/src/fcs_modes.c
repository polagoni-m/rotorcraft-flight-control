/*
 * fcs_modes.c - hierarchical mode logic.
 *
 *   layer 1  engage state   OFF -> BIT -> STANDBY <-> ENGAGED -> DISENGAGED
 *   layer 2  control mode   SAS / ACAH / HOVER / VEL (inside ENGAGED)
 *   layer 3  axis state     HOLD / OVERRIDE / CAPTURE per axis
 *
 * Pilot priority: a disengage request is acted on in the same frame and
 * stick inputs out of detent always override the hold functions.
 */
#include <math.h>
#include "fcs_internal.h"

/* @implements LLR-020 */
uint8_t fcs_mode_allowed(const fcs_t *s, const fcs_in_t *in, uint8_t mode, uint8_t entering)
{
    uint8_t ok = 0u;
    const uint8_t ahrs = s->ahrs_mon.nused;
    const uint8_t adc = s->adc_mon.nused;
    const uint8_t acah_ok = (ahrs >= 2u) ? 1u : 0u;
    const uint8_t outer_ok = ((acah_ok != 0u) && (adc >= 2u) && (in->nav_valid != 0u)) ? 1u : 0u;
    const float hover_lim = (entering != 0u) ? FCS_HOVER_ENTRY_IAS : FCS_HOVER_STAY_IAS;
    const float vel_lim = (entering != 0u) ? FCS_VEL_ENTRY_IAS : FCS_VEL_STAY_IAS;

    switch (mode) {
    case FCS_MODE_SAS:
        ok = (ahrs >= 1u) ? 1u : 0u;
        break;
    case FCS_MODE_ACAH:
        ok = acah_ok;
        break;
    case FCS_MODE_HOVER:
        if ((outer_ok != 0u) && (s->ias_v < hover_lim)) {
            ok = 1u;
        }
        break;
    case FCS_MODE_VEL:
        if ((outer_ok != 0u) && (s->ias_v > vel_lim)) {
            ok = 1u;
        }
        break;
    default:
        ok = 0u;
        break;
    }
    return ok;
}

/* best allowed mode not above `cap` in the order VEL/HOVER > ACAH > SAS */
static uint8_t fallback_mode(const fcs_t *s, const fcs_in_t *in, uint8_t cap)
{
    uint8_t m = FCS_MODE_DIRECT;
    if ((cap >= FCS_MODE_ACAH) && (fcs_mode_allowed(s, in, FCS_MODE_ACAH, 0u) != 0u)) {
        m = FCS_MODE_ACAH;
    } else if (fcs_mode_allowed(s, in, FCS_MODE_SAS, 0u) != 0u) {
        m = FCS_MODE_SAS;
    } else {
        m = FCS_MODE_DIRECT;
    }
    return m;
}

/* @implements LLR-013, LLR-014, LLR-015, LLR-016, LLR-017, LLR-018, LLR-021 */
void fcs_engage_logic(fcs_t *s, const fcs_in_t *in)
{
    switch (s->eng) {
    case FCS_ENG_OFF:
        s->eng = FCS_ENG_BIT;                                  /* LLR-013 */
        s->bit_frames = 0u;
        break;
    case FCS_ENG_BIT:
        if (s->bit_frames < 0xFFFFu) {
            s->bit_frames++;
        }
        if (s->bit_frames >= FCS_BIT_FRAMES) {                 /* LLR-014 */
            if ((in->bit_ok != 0u) && (s->ahrs_mon.nused >= 2u) && (s->adc_mon.nused >= 2u)) {
                s->eng = FCS_ENG_STANDBY;
                s->warn_latched = (uint16_t)(s->warn_latched & (uint16_t)(~FCS_W_BIT_FAIL));
            } else {
                s->warn_latched = (uint16_t)(s->warn_latched | FCS_W_BIT_FAIL);
            }
        }
        break;
    case FCS_ENG_STANDBY:
        if ((in->engage_req != 0u) && (in->disengage_req == 0u)) { /* LLR-015 */
            uint8_t m = in->mode_req;
            if (fcs_mode_allowed(s, in, m, 1u) == 0u) {         /* LLR-021 */
                m = fallback_mode(s, in, FCS_MODE_ACAH);
            }
            if (m != FCS_MODE_DIRECT) {
                s->eng = FCS_ENG_ENGAGED;
                s->mode = m;
                s->last_mode_req = in->mode_req;
            }
        }
        break;
    case FCS_ENG_ENGAGED:
        if (in->disengage_req != 0u) {                          /* LLR-016 */
            s->eng = FCS_ENG_DISENGAGED;
            s->mode = FCS_MODE_DIRECT;
        }
        break;
    case FCS_ENG_DISENGAGED:
        if ((in->reset_req != 0u) && (in->disengage_req == 0u)) { /* LLR-018 */
            s->eng = FCS_ENG_STANDBY;
        }
        break;
    default:
        s->eng = FCS_ENG_DISENGAGED;
        s->mode = FCS_MODE_DIRECT;
        break;
    }
}

/* @implements LLR-017, LLR-022, LLR-023 */
void fcs_mode_logic(fcs_t *s, const fcs_in_t *in)
{
    if (s->eng == FCS_ENG_ENGAGED) {
        /* pilot selection acts on a change of the request only (LLR-022) */
        if (in->mode_req != s->last_mode_req) {
            s->last_mode_req = in->mode_req;
            if ((in->mode_req != s->mode) && (fcs_mode_allowed(s, in, in->mode_req, 1u) != 0u)) {
                s->mode = in->mode_req;
            }
        }
        /* automatic downmode (LLR-023) */
        if (fcs_mode_allowed(s, in, s->mode, 0u) == 0u) {
            const uint8_t m = fallback_mode(s, in, (uint8_t)(s->mode - 1u));
            s->warn_latched = (uint16_t)(s->warn_latched | FCS_W_DOWNMODE);
            if (m == FCS_MODE_DIRECT) {                          /* LLR-017 */
                s->eng = FCS_ENG_DISENGAGED;
                s->warn_latched = (uint16_t)(s->warn_latched | FCS_W_AUTO_DISENGAGE);
            }
            s->mode = m;
        }
    } else {
        s->mode = FCS_MODE_DIRECT;
    }
}

static uint8_t out_of_detent(float x)
{
    return (fabsf(x) > FCS_DETENT_CM) ? 1u : 0u;
}

/* heave (0) / longitudinal (1) / lateral (2) axis with capture logic */
static void hold_axis(uint8_t *st, uint8_t ood, float speed)
{
    switch (*st) {
    case FCS_AX_HOLD:
        if (ood != 0u) {
            *st = FCS_AX_OVERRIDE;
        }
        break;
    case FCS_AX_OVERRIDE:
        if (ood == 0u) {
            *st = FCS_AX_CAPTURE;
        }
        break;
    case FCS_AX_CAPTURE:
        if (ood != 0u) {
            *st = FCS_AX_OVERRIDE;
        } else if (fabsf(speed) < FCS_CAPTURE_SPEED) {
            *st = FCS_AX_HOLD;
        } else {
            /* stay in capture */
        }
        break;
    default:
        *st = FCS_AX_HOLD;
        break;
    }
}

/* @implements LLR-025, LLR-026, LLR-027, LLR-028 */
void fcs_axis_logic(fcs_t *s, const fcs_in_t *in)
{
    const float cps = cosf(s->att_v[2]);
    const float sps = sinf(s->att_v[2]);
    const float vx = (cps * in->vel_n) + (sps * in->vel_e);
    const float vy = (-sps * in->vel_n) + (cps * in->vel_e);
    uint8_t k;

    if (s->mode >= FCS_MODE_ACAH) {
        /* yaw: rate command while pedal out of detent (LLR-025) */
        s->axis[3] = (out_of_detent(in->stick[FCS_CH_P]) != 0u) ? FCS_AX_OVERRIDE : FCS_AX_HOLD;
    } else {
        s->axis[3] = FCS_AX_HOLD;
    }

    if (s->mode == FCS_MODE_HOVER) {
        hold_axis(&s->axis[0], out_of_detent(in->stick[FCS_CH_C]), s->hdot_v);   /* LLR-026 */
        hold_axis(&s->axis[1], out_of_detent(in->stick[FCS_CH_B]), vx);          /* LLR-027 */
        hold_axis(&s->axis[2], out_of_detent(in->stick[FCS_CH_A]), vy);
    } else if (s->mode == FCS_MODE_VEL) {
        hold_axis(&s->axis[0], out_of_detent(in->stick[FCS_CH_C]), s->hdot_v);   /* LLR-026 */
        /* LLR-028: no capture phase, velocity reference follows in override */
        s->axis[1] = (out_of_detent(in->stick[FCS_CH_B]) != 0u) ? FCS_AX_OVERRIDE : FCS_AX_HOLD;
        s->axis[2] = (out_of_detent(in->stick[FCS_CH_A]) != 0u) ? FCS_AX_OVERRIDE : FCS_AX_HOLD;
    } else {
        for (k = 0u; k < 3u; k++) {
            s->axis[k] = FCS_AX_HOLD;
        }
    }
}
