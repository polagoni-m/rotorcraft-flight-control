/*
 * fcs.c - fixed-step executive: vote -> filter -> mode logic -> law ->
 * fader -> limits.  One call per FCS_DT_S frame.
 */
#include <math.h>
#include "fcs_internal.h"

static const float AHRS_THR[FCS_MAXSIG] = { FCS_RATE_MISCOMPARE, FCS_RATE_MISCOMPARE, FCS_RATE_MISCOMPARE,
                                            FCS_ATT_MISCOMPARE, FCS_ATT_MISCOMPARE, FCS_ATT_MISCOMPARE };
static const float ADC_THR[FCS_MAXSIG] = { FCS_IAS_MISCOMPARE, FCS_ALT_MISCOMPARE, FCS_HDOT_MISCOMPARE, 0.0f, 0.0f, 0.0f };
static const uint8_t AHRS_ANGLE[FCS_MAXSIG] = { 0u, 0u, 0u, 0u, 0u, 1u };
static const uint8_t ADC_ANGLE[FCS_MAXSIG] = { 0u, 0u, 0u, 0u, 0u, 0u };

uint32_t fcs_sizeof_state(void) { return (uint32_t)sizeof(fcs_t); }
uint32_t fcs_sizeof_in(void) { return (uint32_t)sizeof(fcs_in_t); }
uint32_t fcs_sizeof_out(void) { return (uint32_t)sizeof(fcs_out_t); }

/* @implements LLR-042 */
void fcs_init(fcs_t *s)
{
    uint32_t k;
    uint8_t *b = (uint8_t *)s;
    for (k = 0u; k < (uint32_t)sizeof(fcs_t); k++) {
        b[k] = 0u;
    }
    s->eng = FCS_ENG_OFF;
    s->mode = FCS_MODE_DIRECT;
    s->prev_eng = FCS_ENG_OFF;
    s->prev_mode = FCS_MODE_DIRECT;
    fcs_monitor_init(&s->ahrs_mon);
    fcs_monitor_init(&s->adc_mon);
    for (k = 0u; k < 3u; k++) {
        fcs_notch_init(&s->notch[k], FCS_NOTCH_HZ, FCS_NOTCH_ZETA_NUM, FCS_NOTCH_ZETA_DEN, FCS_DT_S);
        fcs_lpf1_init(&s->lpf[k], FCS_GYRO_LPF_HZ, FCS_DT_S);
    }
}

/* @implements LLR-043 */
static void sanitize_pilot(const fcs_in_t *in, float stick[FCS_NCH])
{
    uint32_t k;
    for (k = 0u; k < FCS_NCH; k++) {
        stick[k] = (fcs_is_finite(in->stick[k]) != 0u) ? in->stick[k] : 0.0f;
    }
}

static void vote_all(fcs_t *s, const fcs_in_t *in)
{
    float ahrs_l[FCS_NLANE][FCS_MAXSIG];
    float adc_l[FCS_NLANE][FCS_MAXSIG];
    float va[FCS_MAXSIG];
    float vd[FCS_MAXSIG];
    uint32_t k;
    uint32_t j;
    for (k = 0u; k < FCS_NLANE; k++) {
        for (j = 0u; j < 3u; j++) {
            ahrs_l[k][j] = in->gyro[k][j];
            ahrs_l[k][j + 3u] = in->att[k][j];
            adc_l[k][j + 3u] = 0.0f;
        }
        adc_l[k][0] = in->ias[k];
        adc_l[k][1] = in->alt[k];
        adc_l[k][2] = in->hdot[k];
    }
    for (j = 0u; j < 3u; j++) {
        va[j] = s->rate_v[j];
        va[j + 3u] = s->att_v[j];
        vd[j + 3u] = 0.0f;
    }
    vd[0] = s->ias_v;
    vd[1] = s->alt_v;
    vd[2] = s->hdot_v;
    /* rates and attitudes come from the same AHRS unit: one lane monitor */
    fcs_vote_group(&s->ahrs_mon, &ahrs_l[0][0], 6u, in->ahrs_valid, AHRS_THR, AHRS_ANGLE, va);
    fcs_vote_group(&s->adc_mon, &adc_l[0][0], 3u, in->adc_valid, ADC_THR, ADC_ANGLE, vd);
    for (j = 0u; j < 3u; j++) {
        s->rate_v[j] = va[j];
        s->att_v[j] = va[j + 3u];
    }
    s->ias_v = vd[0];
    s->alt_v = vd[1];
    s->hdot_v = vd[2];
}

static void capture_nav_refs(fcs_t *s, const fcs_in_t *in)
{
    const float cps = cosf(s->att_v[2]);
    const float sps = sinf(s->att_v[2]);
    s->vx_ref = (cps * in->vel_n) + (sps * in->vel_e);
    s->vy_ref = (-sps * in->vel_n) + (cps * in->vel_e);
    s->posx_ref = (cps * in->pos_n) + (sps * in->pos_e);
    s->posy_ref = (-sps * in->pos_n) + (cps * in->pos_e);
}

/* @implements LLR-019, LLR-024, LLR-029, LLR-032, LLR-041, LLR-042 */
void fcs_step(fcs_t *s, const fcs_in_t *in_raw, fcs_out_t *out)
{
    fcs_in_t in = *in_raw;
    float u[FCS_NCH];
    uint32_t k;
    uint8_t changed;
    uint8_t sat;
    uint16_t warn;

    sanitize_pilot(in_raw, in.stick);

    /* 1. redundancy management */
    vote_all(s, &in);

    /* 2. gyro filtering: notch then low-pass, always running (LLR-032) */
    for (k = 0u; k < 3u; k++) {
        s->rate_f[k] = fcs_biquad_step(&s->lpf[k], fcs_biquad_step(&s->notch[k], s->rate_v[k]));
    }

    /* 3. gain schedule */
    s->sched = fcs_sched_fraction(s->ias_v, s->sched, (s->adc_mon.nused > 0u) ? 1u : 0u);

    /* 4. mode logic: engage layer, mode layer, axis layer */
    fcs_engage_logic(s, &in);
    fcs_mode_logic(s, &in);
    changed = ((s->mode != s->prev_mode) || (s->eng != s->prev_eng)) ? 1u : 0u;
    if ((changed != 0u) && (s->mode >= FCS_MODE_SAS)) {
        fcs_law_capture(s);                                   /* LLR-024 */
        capture_nav_refs(s, &in);
        for (k = 0u; k < 4u; k++) {
            s->axis[k] = FCS_AX_HOLD;                         /* LLR-029 */
        }
    }
    fcs_axis_logic(s, &in);

    /* 5. control law */
    fcs_law_step(s, &in, u);

    /* 6. transient fader on transitions into, within or out of ENGAGED
     *    (LLR-041); a pilot disengage gives direct control in the same
     *    frame and the direct-mode states never fade */
    if (changed != 0u) {
        const uint8_t pilot_disc = ((s->eng == FCS_ENG_DISENGAGED) && (in.disengage_req != 0u)) ? 1u : 0u;
        const uint8_t engaged_edge = ((s->eng == FCS_ENG_ENGAGED) || (s->prev_eng == FCS_ENG_ENGAGED)) ? 1u : 0u;
        if ((engaged_edge != 0u) && (pilot_disc == 0u)) {
            fcs_fader_start(s, u);
        } else {
            s->fade_left = 0u;
        }
    }
    fcs_fader_apply(s, u);

    /* 7. output limits */
    sat = fcs_limit_outputs(u);

    /* status */
    warn = s->warn_latched;
    if ((s->ahrs_mon.isolated[0] | s->ahrs_mon.isolated[1] | s->ahrs_mon.isolated[2]) != 0u) {
        warn |= FCS_W_AHRS_LANE_ISO;
    }
    if ((s->adc_mon.isolated[0] | s->adc_mon.isolated[1] | s->adc_mon.isolated[2]) != 0u) {
        warn |= FCS_W_ADC_LANE_ISO;
    }
    if (s->ahrs_mon.failed != 0u) {
        warn |= FCS_W_AHRS_FAIL;
    }
    if (s->adc_mon.failed != 0u) {
        warn |= FCS_W_ADC_FAIL;
    }
    if ((s->ahrs_mon.dual_miscompare != 0u) || (s->adc_mon.dual_miscompare != 0u)) {
        warn |= FCS_W_DUPLEX_MISCMP;
    }
    if (in.nav_valid == 0u) {
        warn |= FCS_W_NAV_INVALID;
    }
    if (sat != 0u) {
        warn |= FCS_W_SATURATION;
    }

    for (k = 0u; k < FCS_NCH; k++) {
        out->act_cmd[k] = u[k];
        s->u_prev[k] = u[k];
    }
    for (k = 0u; k < 3u; k++) {
        out->voted_rate[k] = s->rate_v[k];
        out->voted_att[k] = s->att_v[k];
    }
    out->voted_ias = s->ias_v;
    out->voted_alt = s->alt_v;
    out->voted_hdot = s->hdot_v;
    out->att_cmd[0] = s->ax_roll.a_c;
    out->att_cmd[1] = s->ax_pitch.a_c;
    out->att_cmd[2] = s->ax_yaw.a_c;
    out->sched = s->sched;
    out->warn = warn;
    out->eng_state = s->eng;
    out->mode = s->mode;
    out->ahrs_lanes = s->ahrs_mon.nused;
    out->adc_lanes = s->adc_mon.nused;
    out->ahrs_mask = s->ahrs_mon.mask;
    out->adc_mask = s->adc_mon.mask;
    for (k = 0u; k < 4u; k++) {
        out->axis_state[k] = s->axis[k];
    }
    s->prev_mode = s->mode;
    s->prev_eng = s->eng;
}
