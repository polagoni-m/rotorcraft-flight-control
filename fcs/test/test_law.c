/* test_law.c - control-law, fader, limiter and executive tests. */
#include <string.h>
#include "unit.h"

static fcs_t s;
static fcs_in_t in;
static fcs_out_t out;

static void set_att(fcs_in_t *i, uint32_t axis, float v)
{
    uint32_t k;
    for (k = 0u; k < FCS_NLANE; k++) {
        i->att[k][axis] = v;
    }
}

static void set_rate(fcs_in_t *i, uint32_t axis, float v)
{
    uint32_t k;
    for (k = 0u; k < FCS_NLANE; k++) {
        i->gyro[k][axis] = v;
    }
}

static void set_adc(fcs_in_t *i, float ias, float alt, float hdot)
{
    uint32_t k;
    for (k = 0u; k < FCS_NLANE; k++) {
        i->ias[k] = ias;
        i->alt[k] = alt;
        i->hdot[k] = hdot;
    }
}

/* @verifies LLR-030 @kind normal */
static void t_sched(void)
{
    CHECK_NEAR(fcs_sched_fraction(0.0f, 0.3f, 1u), 0.0f, 1e-6);
    CHECK_NEAR(fcs_sched_fraction(40.0f, 0.3f, 1u), 1.0f, 1e-6);
    CHECK_NEAR(fcs_sched_fraction(15.4f, 0.3f, 1u), 0.5f, 1e-5);
    CHECK_NEAR(fcs_sched_fraction(40.0f, 0.3f, 0u), 0.3f, 1e-6);   /* air data lost: hold */
}

/* @verifies LLR-031 @kind normal */
static void t_lerp(void)
{
    const float g[2] = { 2.0f, 4.0f };
    CHECK_NEAR(fcs_lerp(g, 0.0f), 2.0f, 1e-6);
    CHECK_NEAR(fcs_lerp(g, 1.0f), 4.0f, 1e-6);
    CHECK_NEAR(fcs_lerp(g, 0.25f), 2.5f, 1e-6);
}

/* @verifies LLR-033, LLR-032 @kind normal */
static void t_sas(void)
{
    const float lp[2] = FCS_G_ROLL_LD;
    const float kp[2] = FCS_G_SAS_KP;
    nominal_inputs(&in);
    engage_to(&s, &in, &out, FCS_MODE_SAS);
    CHECK(out.mode == FCS_MODE_SAS);
    set_rate(&in, 0u, 0.1f);
    in.stick[FCS_CH_A] = 1.0f;
    in.stick[FCS_CH_C] = 0.5f;
    run_frames(&s, &in, &out, 200);    /* filters and fader settled */
    CHECK_NEAR(out.act_cmd[FCS_CH_A], 1.0f - (kp[0] * 0.1f / lp[0]), 1e-3);
    CHECK_NEAR(out.act_cmd[FCS_CH_C], 0.5f, 1e-6);
    CHECK_NEAR(s.rate_f[0], 0.1f, 1e-4);           /* unity DC gain */
}

/* @verifies LLR-034 @kind normal */
static void t_acah_hold(void)
{
    float u1;
    float u2;
    nominal_inputs(&in);
    engage_to(&s, &in, &out, FCS_MODE_ACAH);
    run_frames(&s, &in, &out, 150);
    CHECK(fabsf(out.act_cmd[FCS_CH_A]) < 1e-3f);    /* on reference: no command */
    CHECK(fabsf(out.act_cmd[FCS_CH_B]) < 1e-3f);
    /* stick step: attitude command = ref + gain * stick */
    in.stick[FCS_CH_A] = 2.0f;
    run_frames(&s, &in, &out, 1);
    CHECK_NEAR(out.att_cmd[0], 2.0f * FCS_STICK_ATT_GAIN, 1e-6);
    in.stick[FCS_CH_A] = 0.0f;
    run_frames(&s, &in, &out, 300);
    /* persistent attitude error: integrator drives a growing correction
     * in the direction that reduces the error (roll right command, L_dA > 0) */
    set_att(&in, 0u, -0.02f);
    run_frames(&s, &in, &out, 10);
    u1 = out.act_cmd[FCS_CH_A];
    run_frames(&s, &in, &out, 50);
    u2 = out.act_cmd[FCS_CH_A];
    CHECK(u1 > 0.0f);
    CHECK(u2 > u1);
    /* pitch: nose-down error relative to trim gives aft (negative) cyclic, M_dB < 0 */
    set_att(&in, 1u, 0.07f - 0.02f);
    run_frames(&s, &in, &out, 30);
    CHECK(out.act_cmd[FCS_CH_B] < 0.0f);
}

/* @verifies LLR-039, LLR-034 @kind normal */
static void t_heading_wrap(void)
{
    nominal_inputs(&in);
    set_att(&in, 2u, 3.10f);
    engage_to(&s, &in, &out, FCS_MODE_ACAH);
    run_frames(&s, &in, &out, 120);
    set_att(&in, 2u, -3.12f);         /* +0.063 rad past +pi */
    run_frames(&s, &in, &out, 3);
    /* small error (heading moved right of command): small left-pedal correction */
    CHECK(fabsf(out.act_cmd[FCS_CH_P]) < 2.0f);
    CHECK(out.act_cmd[FCS_CH_P] > 0.0f);           /* N_dP < 0: +pedal yaws left */
}

/* drive the static integrate() through fcs_law_step with a saturated channel */
static float integ_step(float u_prev, float err_sign)
{
    float u[FCS_NCH];
    nominal_inputs(&in);
    engage_to(&s, &in, &out, FCS_MODE_ACAH);
    s.ax_roll.integ = 0.0f;
    s.ax_roll.a_m = s.ax_roll.ref;
    s.ax_roll.a_c = s.ax_roll.ref;
    s.att_v[0] = s.ax_roll.ref - (err_sign * 0.1f);   /* error sign = err_sign */
    s.u_prev[FCS_CH_A] = u_prev;
    fcs_law_step(&s, &in, u);
    return s.ax_roll.integ;
}

/* @verifies LLR-035 @kind robustness */
static void t_antiwindup(void)
{
    CHECK_NEAR(integ_step(16.5f, 1.0f), 0.0f, 0.0f);     /* sat high, pushes up: frozen */
    CHECK(integ_step(16.5f, -1.0f) < 0.0f);              /* sat high, pushes down: integrates */
    CHECK_NEAR(integ_step(-16.5f, -1.0f), 0.0f, 0.0f);   /* sat low, pushes down: frozen */
    CHECK(integ_step(-16.5f, 1.0f) > 0.0f);              /* sat low, pushes up: integrates */
    CHECK(integ_step(0.0f, 1.0f) > 0.0f);                /* not saturated */
    /* magnitude clamp */
    nominal_inputs(&in);
    engage_to(&s, &in, &out, FCS_MODE_ACAH);
    set_att(&in, 0u, 1.0f);
    run_frames(&s, &in, &out, 3000);
    CHECK(fabsf(s.ax_roll.integ) <= 20.0f);
}

/* @verifies LLR-036 @kind normal */
static void t_alt_hold(void)
{
    nominal_inputs(&in);
    engage_to(&s, &in, &out, FCS_MODE_HOVER);
    run_frames(&s, &in, &out, 120);
    s.h_ref = 40.0f;                    /* 10 m below reference */
    run_frames(&s, &in, &out, 1);
    CHECK(out.act_cmd[FCS_CH_C] > 0.0f);           /* up collective */
    s.h_ref = 20.0f;
    s.hdot_int = 0.0f;
    run_frames(&s, &in, &out, 1);
    CHECK(out.act_cmd[FCS_CH_C] < 0.0f);
    /* commanded vertical rate limited to 3 m/s: 10 m and 100 m errors equal */
    {
        float u10;
        float u100;
        s.h_ref = 40.0f; s.hdot_int = 0.0f; s.fade_left = 0u;
        run_frames(&s, &in, &out, 1);
        u10 = out.act_cmd[FCS_CH_C];
        s.h_ref = 130.0f; s.hdot_int = 0.0f;
        run_frames(&s, &in, &out, 1);
        u100 = out.act_cmd[FCS_CH_C];
        CHECK_NEAR(u10, u100, 1e-3);
    }
}

/* @verifies LLR-037 @kind normal */
static void t_hover_outer(void)
{
    nominal_inputs(&in);
    engage_to(&s, &in, &out, FCS_MODE_HOVER);
    s.posx_ref = 5.0f;                  /* reference 5 m ahead: pitch nose down */
    run_frames(&s, &in, &out, 2);
    CHECK(s.theta_ol < 0.0f);
    s.posy_ref = 5.0f;                  /* reference 5 m right: roll right */
    run_frames(&s, &in, &out, 2);
    CHECK(s.phi_ol > 0.0f);
    s.posx_ref = 500.0f;                /* authority limit */
    run_frames(&s, &in, &out, 2000);
    CHECK(s.theta_ol >= -0.26f);
    CHECK_NEAR(s.theta_ol, -0.26f, 1e-4);
}

/* @verifies LLR-038 @kind normal */
static void t_vel_hold(void)
{
    nominal_inputs(&in);
    set_adc(&in, 30.0f, 30.0f, 0.0f);
    in.vel_n = 30.0f;
    engage_to(&s, &in, &out, FCS_MODE_VEL);
    in.vel_n = 28.0f;                   /* slower than reference: nose down */
    run_frames(&s, &in, &out, 5);
    CHECK(s.theta_ol < 0.0f);
    in.vel_e = 1.0f;                    /* drifting right: roll left */
    run_frames(&s, &in, &out, 5);
    CHECK(s.phi_ol < 0.0f);
}

/* @verifies LLR-040 @kind robustness */
static void t_limits(void)
{
    float u[FCS_NCH] = { 50.0f, -50.0f, 1.0f, 20.0f };
    CHECK(fcs_limit_outputs(u) == 1u);
    CHECK_NEAR(u[0], 13.6f, 1e-6);
    CHECK_NEAR(u[1], -16.5f, 1e-6);
    CHECK_NEAR(u[2], 1.0f, 1e-6);
    CHECK_NEAR(u[3], 8.25f, 1e-6);
    u[0] = 0.0f; u[1] = 0.0f; u[2] = 0.0f; u[3] = 0.0f;
    CHECK(fcs_limit_outputs(u) == 0u);
    nominal_inputs(&in);
    fcs_init(&s);
    in.stick[FCS_CH_A] = 40.0f;         /* direct mode output also limited */
    run_frames(&s, &in, &out, 1);
    CHECK_NEAR(out.act_cmd[FCS_CH_A], 16.5f, 1e-6);
    CHECK((out.warn & FCS_W_SATURATION) != 0u);
}

/* @verifies LLR-041 @kind normal */
static void t_fader(void)
{
    float before;
    nominal_inputs(&in);
    in.stick[FCS_CH_A] = 4.0f;          /* direct mode output 4 cm */
    fcs_init(&s);
    run_frames(&s, &in, &out, 52);
    before = out.act_cmd[FCS_CH_A];
    CHECK_NEAR(before, 4.0f, 1e-6);
    in.engage_req = 1u;                 /* engage: ACAH output differs */
    run_frames(&s, &in, &out, 1);
    CHECK(fabsf(out.act_cmd[FCS_CH_A] - before) < 0.5f);   /* no step at engagement */
    run_frames(&s, &in, &out, (int)FCS_FADE_FRAMES);
    CHECK(s.fade_left == 0u);
    /* pilot disengage: no fade, direct output at once */
    in.stick[FCS_CH_A] = 0.0f;
    run_frames(&s, &in, &out, 200);
    in.stick[FCS_CH_A] = 1.0f;
    in.disengage_req = 1u;
    run_frames(&s, &in, &out, 1);
    CHECK_NEAR(out.act_cmd[FCS_CH_A], 1.0f, 0.0f);
    CHECK(s.fade_left == 0u);
}

/* @verifies LLR-043 @kind robustness */
static void t_pilot_nan(void)
{
    const float zero = 0.0f;
    nominal_inputs(&in);
    fcs_init(&s);
    in.stick[FCS_CH_B] = zero / zero;
    in.stick[FCS_CH_P] = 1.0f / zero;
    run_frames(&s, &in, &out, 3);
    CHECK_NEAR(out.act_cmd[FCS_CH_B], 0.0f, 0.0f);
    CHECK_NEAR(out.act_cmd[FCS_CH_P], 0.0f, 0.0f);
}

/* @verifies LLR-042 @kind normal */
static void t_determinism(void)
{
    static fcs_t a;
    static fcs_t b;
    fcs_out_t oa;
    fcs_out_t ob;
    int i;
    int same = 1;
    nominal_inputs(&in);
    in.engage_req = 1u;
    in.mode_req = FCS_MODE_HOVER;
    fcs_init(&a);
    fcs_init(&b);
    for (i = 0; i < 600; i++) {
        in.stick[FCS_CH_A] = (i > 200 && i < 260) ? 3.0f : 0.0f;
        set_att(&in, 0u, 0.01f * sinf(0.05f * (float)i));
        fcs_step(&a, &in, &oa);
        fcs_step(&b, &in, &ob);
        if (memcmp(&oa, &ob, sizeof(oa)) != 0) {
            same = 0;
        }
    }
    CHECK(same == 1);
    CHECK(fcs_sizeof_state() == (uint32_t)sizeof(fcs_t));
    CHECK(fcs_sizeof_in() == (uint32_t)sizeof(fcs_in_t));
    CHECK(fcs_sizeof_out() == (uint32_t)sizeof(fcs_out_t));
    CHECK(fcs_clamp(5.0f, -1.0f, 1.0f) == 1.0f);
    CHECK(fcs_clamp(-5.0f, -1.0f, 1.0f) == -1.0f);
}

/* @verifies LLR-042, LLR-019 @kind normal */
static void t_status_outputs(void)
{
    nominal_inputs(&in);
    engage_to(&s, &in, &out, FCS_MODE_ACAH);
    in.adc_valid[0] = 0u;
    run_frames(&s, &in, &out, (int)FCS_PERSIST_FRAMES + 1);
    CHECK((out.warn & FCS_W_ADC_LANE_ISO) != 0u);
    CHECK(out.adc_lanes == 2u);
    in.adc_valid[1] = 0u;
    in.adc_valid[2] = 0u;
    run_frames(&s, &in, &out, 1);
    CHECK((out.warn & FCS_W_ADC_FAIL) != 0u);
    /* AHRS lane isolation flag and duplex miscompare flag */
    nominal_inputs(&in);
    engage_to(&s, &in, &out, FCS_MODE_ACAH);
    in.ahrs_valid[0] = 0u;
    run_frames(&s, &in, &out, (int)FCS_PERSIST_FRAMES + 1);
    CHECK((out.warn & FCS_W_AHRS_LANE_ISO) != 0u);
    in.gyro[1][0] = 0.3f;
    run_frames(&s, &in, &out, 1);
    CHECK((out.warn & FCS_W_DUPLEX_MISCMP) != 0u);
    /* ADC duplex miscompare alone also flags */
    nominal_inputs(&in);
    engage_to(&s, &in, &out, FCS_MODE_ACAH);
    in.adc_valid[0] = 0u;
    in.alt[1] = 50.0f;
    run_frames(&s, &in, &out, 1);
    CHECK((out.warn & FCS_W_DUPLEX_MISCMP) != 0u);
}

const test_case_t LAW_TESTS[] = {
    { "T-LAW-01 gain-schedule fraction", t_sched },
    { "T-LAW-02 gain interpolation", t_lerp },
    { "T-LAW-03 SAS rate damping", t_sas },
    { "T-LAW-04 ACAH command and hold", t_acah_hold },
    { "T-LAW-05 heading error wrap", t_heading_wrap },
    { "T-LAW-06 integrator anti-windup", t_antiwindup },
    { "T-LAW-07 altitude hold", t_alt_hold },
    { "T-LAW-08 hover position hold", t_hover_outer },
    { "T-LAW-09 velocity hold", t_vel_hold },
    { "T-LAW-10 output limits", t_limits },
    { "T-LAW-11 transient fader", t_fader },
    { "T-LAW-12 non-finite pilot input", t_pilot_nan },
    { "T-LAW-13 determinism and interface sizes", t_determinism },
    { "T-LAW-14 status outputs", t_status_outputs },
    { NULL, NULL }
};
