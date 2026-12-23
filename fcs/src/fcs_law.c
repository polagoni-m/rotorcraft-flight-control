/*
 * fcs_law.c - control laws (discrete, FCS_DT_S).
 *
 * Attitude axes use explicit model following:
 *   command model   a_m'' = wm^2 (a_c - a_m) - 2 zm wm a_m'
 *   control         u = ( a_m'' - Lr a_m' + Ka e_a + I + Kr e_r ) / Ld
 *                   e_a = a_m - a_meas,  e_r = a_m' - rate_f,  I += KI e_a dt
 * Lr and Ld are the rate-damping and control-power derivatives of the
 * current flight condition, interpolated with the other gains.
 */
#include <math.h>
#include "fcs_internal.h"

static const float G_ROLL_WM[2] = FCS_G_ROLL_WM;
static const float G_ROLL_ZM[2] = FCS_G_ROLL_ZM;
static const float G_ROLL_KR[2] = FCS_G_ROLL_KR;
static const float G_ROLL_KA[2] = FCS_G_ROLL_KA;
static const float G_ROLL_KI[2] = FCS_G_ROLL_KI;
static const float G_ROLL_LR[2] = FCS_G_ROLL_LR;
static const float G_ROLL_LD[2] = FCS_G_ROLL_LD;
static const float G_PITCH_WM[2] = FCS_G_PITCH_WM;
static const float G_PITCH_ZM[2] = FCS_G_PITCH_ZM;
static const float G_PITCH_KR[2] = FCS_G_PITCH_KR;
static const float G_PITCH_KA[2] = FCS_G_PITCH_KA;
static const float G_PITCH_KI[2] = FCS_G_PITCH_KI;
static const float G_PITCH_LR[2] = FCS_G_PITCH_LR;
static const float G_PITCH_LD[2] = FCS_G_PITCH_LD;
static const float G_YAW_WM[2] = FCS_G_YAW_WM;
static const float G_YAW_ZM[2] = FCS_G_YAW_ZM;
static const float G_YAW_KR[2] = FCS_G_YAW_KR;
static const float G_YAW_KA[2] = FCS_G_YAW_KA;
static const float G_YAW_KI[2] = FCS_G_YAW_KI;
static const float G_YAW_LR[2] = FCS_G_YAW_LR;
static const float G_YAW_LD[2] = FCS_G_YAW_LD;
static const float G_HEAVE_KHD[2] = FCS_G_HEAVE_KHD;
static const float G_HEAVE_KI[2] = FCS_G_HEAVE_KI;
static const float G_HEAVE_KH[2] = FCS_G_HEAVE_KH;
static const float G_HEAVE_ZW[2] = FCS_G_HEAVE_ZW;
static const float G_HEAVE_ZD[2] = FCS_G_HEAVE_ZD;
static const float G_VEL_KV[2] = FCS_G_VEL_KV;
static const float G_VEL_KI[2] = FCS_G_VEL_KI;
static const float G_VEL_KX[2] = FCS_G_VEL_KX;
static const float G_SAS_KP[2] = FCS_G_SAS_KP;
static const float G_SAS_KQ[2] = FCS_G_SAS_KQ;
static const float G_SAS_KR[2] = FCS_G_SAS_KR;

/* half of full cockpit travel (NASA CR-3144 Fig. V-2b), cm */
static const float U_LIM[FCS_NCH] = { 13.6f, 16.5f, 16.5f, 8.25f };

float fcs_clamp(float x, float lo, float hi)
{
    float r = x;
    if (r < lo) {
        r = lo;
    } else if (r > hi) {
        r = hi;
    } else {
        /* in range */
    }
    return r;
}

/* @implements LLR-030 */
float fcs_sched_fraction(float ias, float prev, uint8_t ias_ok)
{
    float s = prev;
    if (ias_ok != 0u) {
        s = fcs_clamp((ias - FCS_SCHED_IAS_LO_MPS) / (FCS_SCHED_IAS_HI_MPS - FCS_SCHED_IAS_LO_MPS), 0.0f, 1.0f);
    }
    return s;
}

/* @implements LLR-031 */
float fcs_lerp(const float g[2], float s)
{
    return g[0] + (s * (g[1] - g[0]));
}

typedef struct {
    float wm, zm, kr, ka, ki, lr, ld;
} axis_gains_t;

static void get_axis_gains(axis_gains_t *g, const float *wm, const float *zm, const float *kr,
                           const float *ka, const float *ki, const float *lr, const float *ld, float s)
{
    g->wm = fcs_lerp(wm, s);
    g->zm = fcs_lerp(zm, s);
    g->kr = fcs_lerp(kr, s);
    g->ka = fcs_lerp(ka, s);
    g->ki = fcs_lerp(ki, s);
    g->lr = fcs_lerp(lr, s);
    g->ld = fcs_lerp(ld, s);
}

/* integrator with anti-windup (LLR-035): no integration that drives a
 * saturated channel further into its limit; magnitude clamped. */
/* @implements LLR-035 */
static float integrate(float integ, float rate_in, float u_prev, float lim, float dir)
{
    float r = integ;
    const float push = rate_in * dir;      /* >0: increases the output */
    const uint8_t sat_hi = (u_prev >= lim) ? 1u : 0u;
    const uint8_t sat_lo = (u_prev <= -lim) ? 1u : 0u;
    if (!(((sat_hi != 0u) && (push > 0.0f)) || ((sat_lo != 0u) && (push < 0.0f)))) {
        r = integ + (rate_in * FCS_DT_S);
    }
    return fcs_clamp(r, -20.0f, 20.0f);
}

/* One model-following attitude axis.  Returns the channel command. */
/* @implements LLR-034, LLR-039 */
static float attitude_axis(fcs_axis_t *ax, const axis_gains_t *g, float meas, float rate_f,
                           uint8_t is_heading, float u_prev, float lim)
{
    float da = ax->a_c - ax->a_m;
    float ea;
    float er;
    float acc;
    float u;
    if (is_heading != 0u) {
        da = fcs_wrap_pi(da);                                   /* LLR-039 */
    }
    acc = (g->wm * g->wm * da) - (2.0f * g->zm * g->wm * ax->r_m);
    ax->r_m += acc * FCS_DT_S;
    ax->a_m += ax->r_m * FCS_DT_S;
    if (is_heading != 0u) {
        ax->a_m = fcs_wrap_pi(ax->a_m);
    }
    ea = ax->a_m - meas;
    if (is_heading != 0u) {
        ea = fcs_wrap_pi(ea);
    }
    er = ax->r_m - rate_f;
    ax->integ = integrate(ax->integ, g->ki * ea, u_prev, lim, (g->ld > 0.0f) ? 1.0f : -1.0f);
    u = (acc - (g->lr * ax->r_m) + (g->ka * ea) + ax->integ + (g->kr * er)) / g->ld;
    return u;
}

static void axis_capture(fcs_axis_t *ax, float att)
{
    ax->a_m = att;
    ax->r_m = 0.0f;
    ax->integ = 0.0f;
    ax->a_c = att;
    ax->ref = att;
}

/* Capture references on engagement or mode change. */
/* @implements LLR-024 */
void fcs_law_capture(fcs_t *s)
{
    axis_capture(&s->ax_roll, s->att_v[0]);
    axis_capture(&s->ax_pitch, s->att_v[1]);
    axis_capture(&s->ax_yaw, s->att_v[2]);
    s->h_ref = s->alt_v;
    s->hdot_int = 0.0f;
    s->vx_int = 0.0f;
    s->vy_int = 0.0f;
    s->theta_ol = 0.0f;
    s->phi_ol = 0.0f;
    s->vx_ref = 0.0f;
    s->vy_ref = 0.0f;
    s->posx_ref = 0.0f;
    s->posy_ref = 0.0f;
}

/* @implements LLR-036 */
static float heave_law(fcs_t *s, const fcs_in_t *in, float sch)
{
    const float khd = fcs_lerp(G_HEAVE_KHD, sch);
    const float ki = fcs_lerp(G_HEAVE_KI, sch);
    const float kh = fcs_lerp(G_HEAVE_KH, sch);
    const float zw = fcs_lerp(G_HEAVE_ZW, sch);
    const float zd = fcs_lerp(G_HEAVE_ZD, sch);
    float hdc;
    float e;
    if (s->axis[0] == FCS_AX_OVERRIDE) {
        hdc = FCS_COLL_HDOT_GAIN * in->stick[FCS_CH_C];
        s->h_ref = s->alt_v;
    } else if (s->axis[0] == FCS_AX_CAPTURE) {
        hdc = 0.0f;
        s->h_ref = s->alt_v;
    } else {
        hdc = kh * (s->h_ref - s->alt_v);
    }
    hdc = fcs_clamp(hdc, -FCS_HDOT_CMD_MAX, FCS_HDOT_CMD_MAX);
    e = hdc - s->hdot_v;
    /* output direction of the integrator: sign(-Zd), Zd < 0 for a helicopter */
    s->hdot_int = integrate(s->hdot_int, ki * e, s->u_prev[FCS_CH_C], U_LIM[FCS_CH_C], -zd / fabsf(zd));
    return ((zw * hdc) - (khd * e) - s->hdot_int) / zd;
}

/* Outer loops: hover position/velocity hold (LLR-037), velocity hold (LLR-038). */
/* @implements LLR-037, LLR-038 */
static void outer_loops(fcs_t *s, const fcs_in_t *in, float sch)
{
    const float kv = fcs_lerp(G_VEL_KV, sch);
    const float ki = fcs_lerp(G_VEL_KI, sch);
    const float kx = fcs_lerp(G_VEL_KX, sch);
    const float cps = cosf(s->att_v[2]);
    const float sps = sinf(s->att_v[2]);
    const float vx = (cps * in->vel_n) + (sps * in->vel_e);
    const float vy = (-sps * in->vel_n) + (cps * in->vel_e);
    const float px = (cps * in->pos_n) + (sps * in->pos_e);
    const float py = (-sps * in->pos_n) + (cps * in->pos_e);
    float vxc;
    float vyc;
    float ex;
    float ey;

    if (s->mode == FCS_MODE_HOVER) {
        /* longitudinal */
        if (s->axis[1] == FCS_AX_OVERRIDE) {
            vxc = FCS_STICK_TRC_GAIN * in->stick[FCS_CH_B];
            s->posx_ref = px;
        } else if (s->axis[1] == FCS_AX_CAPTURE) {
            vxc = 0.0f;
            s->posx_ref = px;
        } else {
            vxc = kx * (s->posx_ref - px);
        }
        /* lateral */
        if (s->axis[2] == FCS_AX_OVERRIDE) {
            vyc = FCS_STICK_TRC_GAIN * in->stick[FCS_CH_A];
            s->posy_ref = py;
        } else if (s->axis[2] == FCS_AX_CAPTURE) {
            vyc = 0.0f;
            s->posy_ref = py;
        } else {
            vyc = kx * (s->posy_ref - py);
        }
        vxc = fcs_clamp(vxc, -FCS_VEL_CMD_MAX, FCS_VEL_CMD_MAX);
        vyc = fcs_clamp(vyc, -FCS_VEL_CMD_MAX, FCS_VEL_CMD_MAX);
        ex = vxc - vx;
        ey = vyc - vy;
        s->vx_int = fcs_clamp(s->vx_int + (ki * ex * FCS_DT_S), -2.0f, 2.0f);
        s->vy_int = fcs_clamp(s->vy_int + (ki * ey * FCS_DT_S), -2.0f, 2.0f);
        s->theta_ol = fcs_clamp(-((kv * ex) + s->vx_int) / FCS_G, -FCS_ATT_OL_MAX, FCS_ATT_OL_MAX);
        s->phi_ol = fcs_clamp(((kv * ey) + s->vy_int) / FCS_G, -FCS_ATT_OL_MAX, FCS_ATT_OL_MAX);
        s->ax_pitch.a_c = s->ax_pitch.ref + s->theta_ol;
        s->ax_roll.a_c = s->ax_roll.ref + s->phi_ol;
    } else {
        /* velocity hold: override freezes the loop, reference follows */
        if (s->axis[1] == FCS_AX_OVERRIDE) {
            s->vx_ref = vx;
        } else {
            ex = s->vx_ref - vx;
            s->vx_int = fcs_clamp(s->vx_int + (ki * ex * FCS_DT_S), -2.0f, 2.0f);
            s->theta_ol = fcs_clamp(-((kv * ex) + s->vx_int) / FCS_G, -FCS_ATT_OL_MAX, FCS_ATT_OL_MAX);
        }
        if (s->axis[2] == FCS_AX_OVERRIDE) {
            s->vy_ref = vy;
        } else {
            ey = s->vy_ref - vy;
            s->vy_int = fcs_clamp(s->vy_int + (ki * ey * FCS_DT_S), -2.0f, 2.0f);
            s->phi_ol = fcs_clamp(((kv * ey) + s->vy_int) / FCS_G, -FCS_ATT_OL_MAX, FCS_ATT_OL_MAX);
        }
        s->ax_pitch.a_c = s->ax_pitch.ref + s->theta_ol - (FCS_STICK_ATT_GAIN * in->stick[FCS_CH_B]);
        s->ax_roll.a_c = s->ax_roll.ref + s->phi_ol + (FCS_STICK_ATT_GAIN * in->stick[FCS_CH_A]);
    }
}

/* @implements LLR-032, LLR-033, LLR-034 */
void fcs_law_step(fcs_t *s, const fcs_in_t *in, float u[FCS_NCH])
{
    const float sch = s->sched;
    axis_gains_t gr;
    axis_gains_t gp;
    axis_gains_t gy;
    get_axis_gains(&gr, G_ROLL_WM, G_ROLL_ZM, G_ROLL_KR, G_ROLL_KA, G_ROLL_KI, G_ROLL_LR, G_ROLL_LD, sch);
    get_axis_gains(&gp, G_PITCH_WM, G_PITCH_ZM, G_PITCH_KR, G_PITCH_KA, G_PITCH_KI, G_PITCH_LR, G_PITCH_LD, sch);
    get_axis_gains(&gy, G_YAW_WM, G_YAW_ZM, G_YAW_KR, G_YAW_KA, G_YAW_KI, G_YAW_LR, G_YAW_LD, sch);

    if (s->mode == FCS_MODE_SAS) {
        /* LLR-033: rate damping added to the pilot's direct input */
        u[FCS_CH_C] = in->stick[FCS_CH_C];
        u[FCS_CH_B] = in->stick[FCS_CH_B] - ((fcs_lerp(G_SAS_KQ, sch) * s->rate_f[1]) / gp.ld);
        u[FCS_CH_A] = in->stick[FCS_CH_A] - ((fcs_lerp(G_SAS_KP, sch) * s->rate_f[0]) / gr.ld);
        u[FCS_CH_P] = in->stick[FCS_CH_P] - ((fcs_lerp(G_SAS_KR, sch) * s->rate_f[2]) / gy.ld);
    } else if (s->mode >= FCS_MODE_ACAH) {
        /* LLR-034: attitude commands */
        if (s->mode == FCS_MODE_ACAH) {
            s->ax_roll.a_c = s->ax_roll.ref + (FCS_STICK_ATT_GAIN * in->stick[FCS_CH_A]);
            s->ax_pitch.a_c = s->ax_pitch.ref - (FCS_STICK_ATT_GAIN * in->stick[FCS_CH_B]);
            u[FCS_CH_C] = in->stick[FCS_CH_C];
        } else {
            outer_loops(s, in, sch);
            u[FCS_CH_C] = heave_law(s, in, sch);
        }
        /* heading command integrates the pedal rate command (LLR-025) */
        if (s->axis[3] == FCS_AX_OVERRIDE) {
            s->ax_yaw.a_c = fcs_wrap_pi(s->ax_yaw.a_c + (FCS_PEDAL_RATE_GAIN * in->stick[FCS_CH_P] * FCS_DT_S));
        }
        u[FCS_CH_A] = attitude_axis(&s->ax_roll, &gr, s->att_v[0], s->rate_f[0], 0u,
                                    s->u_prev[FCS_CH_A], U_LIM[FCS_CH_A]);
        u[FCS_CH_B] = attitude_axis(&s->ax_pitch, &gp, s->att_v[1], s->rate_f[1], 0u,
                                    s->u_prev[FCS_CH_B], U_LIM[FCS_CH_B]);
        u[FCS_CH_P] = attitude_axis(&s->ax_yaw, &gy, s->att_v[2], s->rate_f[2], 1u,
                                    s->u_prev[FCS_CH_P], U_LIM[FCS_CH_P]);
    } else {
        /* direct (LLR-019) */
        uint32_t k;
        for (k = 0u; k < FCS_NCH; k++) {
            u[k] = in->stick[k];
        }
    }
}

/* @implements LLR-041 */
void fcs_fader_start(fcs_t *s, const float u_new[FCS_NCH])
{
    uint32_t k;
    for (k = 0u; k < FCS_NCH; k++) {
        s->fade_off[k] = s->u_prev[k] - u_new[k];
    }
    s->fade_left = FCS_FADE_FRAMES;
}

/* @implements LLR-041 */
void fcs_fader_apply(fcs_t *s, float u[FCS_NCH])
{
    uint32_t k;
    if (s->fade_left > 0u) {
        const float f = (float)s->fade_left / (float)FCS_FADE_FRAMES;
        for (k = 0u; k < FCS_NCH; k++) {
            u[k] += s->fade_off[k] * f;
        }
        s->fade_left--;
    }
}

/* @implements LLR-040 */
uint8_t fcs_limit_outputs(float u[FCS_NCH])
{
    uint8_t sat = 0u;
    uint32_t k;
    for (k = 0u; k < FCS_NCH; k++) {
        if (fabsf(u[k]) >= U_LIM[k]) {
            sat = 1u;
        }
        u[k] = fcs_clamp(u[k], -U_LIM[k], U_LIM[k]);
    }
    return sat;
}
