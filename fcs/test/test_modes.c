/* test_modes.c - engage, mode and axis logic tests (fcs_modes.c, fcs.c). */
#include <string.h>
#include "unit.h"

static fcs_t s;
static fcs_in_t in;
static fcs_out_t out;

/* @verifies LLR-013, LLR-014 @kind normal */
static void t_powerup_bit(void)
{
    nominal_inputs(&in);
    fcs_init(&s);
    run_frames(&s, &in, &out, 1);
    CHECK(out.eng_state == FCS_ENG_BIT);
    run_frames(&s, &in, &out, (int)FCS_BIT_FRAMES - 1);
    CHECK(out.eng_state == FCS_ENG_BIT);
    run_frames(&s, &in, &out, 1);
    CHECK(out.eng_state == FCS_ENG_STANDBY);
    CHECK((out.warn & FCS_W_BIT_FAIL) == 0u);
}

/* @verifies LLR-014 @kind robustness */
static void t_bit_fail(void)
{
    /* each BIT condition alone holds the FCS in BIT */
    int c;
    for (c = 0; c < 3; c++) {
        nominal_inputs(&in);
        if (c == 0) {
            in.bit_ok = 0u;
        } else if (c == 1) {
            in.ahrs_valid[0] = 0u;
            in.ahrs_valid[1] = 0u;
        } else {
            in.adc_valid[1] = 0u;
            in.adc_valid[2] = 0u;
        }
        fcs_init(&s);
        run_frames(&s, &in, &out, 80);
        CHECK(out.eng_state == FCS_ENG_BIT);
        CHECK((out.warn & FCS_W_BIT_FAIL) != 0u);
    }
    /* frame counter saturates during a very long BIT hold (no wrap) */
    run_frames(&s, &in, &out, 65600);
    CHECK(s.bit_frames == 0xFFFFu);
    CHECK(out.eng_state == FCS_ENG_BIT);
    /* recovery clears the warning */
    in.bit_ok = 1u;
    in.adc_valid[1] = 1u;
    in.adc_valid[2] = 1u;
    fcs_init(&s);
    nominal_inputs(&in);
    in.bit_ok = 0u;
    run_frames(&s, &in, &out, 60);
    in.bit_ok = 1u;
    run_frames(&s, &in, &out, 1);
    CHECK(out.eng_state == FCS_ENG_STANDBY);
    CHECK((out.warn & FCS_W_BIT_FAIL) == 0u);
}

/* @verifies LLR-015, LLR-021 @kind normal */
static void t_engage(void)
{
    nominal_inputs(&in);
    engage_to(&s, &in, &out, FCS_MODE_ACAH);
    CHECK(out.eng_state == FCS_ENG_ENGAGED);
    CHECK(out.mode == FCS_MODE_ACAH);
    /* engage and disengage together: no engagement */
    nominal_inputs(&in);
    fcs_init(&s);
    run_frames(&s, &in, &out, 52);
    in.engage_req = 1u;
    in.disengage_req = 1u;
    run_frames(&s, &in, &out, 3);
    CHECK(out.eng_state == FCS_ENG_STANDBY);
    /* no engage request: stays in standby */
    in.engage_req = 0u;
    in.disengage_req = 0u;
    run_frames(&s, &in, &out, 3);
    CHECK(out.eng_state == FCS_ENG_STANDBY);
    /* engage request with no AHRS lane left: no mode allowed, stays in standby */
    in.ahrs_valid[0] = 0u;
    in.ahrs_valid[1] = 0u;
    in.ahrs_valid[2] = 0u;
    in.engage_req = 1u;
    run_frames(&s, &in, &out, 2);
    CHECK(out.eng_state == FCS_ENG_STANDBY);
    CHECK(out.mode == FCS_MODE_DIRECT);
}

/* @verifies LLR-021 @kind normal */
static void t_engage_fallback(void)
{
    /* HOVER requested above the hover entry speed -> ACAH */
    nominal_inputs(&in);
    in.ias[0] = 30.0f;
    in.ias[1] = 30.0f;
    in.ias[2] = 30.0f;
    engage_to(&s, &in, &out, FCS_MODE_HOVER);
    CHECK(out.mode == FCS_MODE_ACAH);
    /* VEL requested in forward flight -> VEL */
    engage_to(&s, &in, &out, FCS_MODE_VEL);
    CHECK(out.mode == FCS_MODE_VEL);
    /* ACAH requested with one AHRS lane -> SAS */
    nominal_inputs(&in);
    fcs_init(&s);
    run_frames(&s, &in, &out, 52);
    in.ahrs_valid[0] = 0u;
    in.ahrs_valid[1] = 0u;
    run_frames(&s, &in, &out, 1);
    in.engage_req = 1u;
    in.mode_req = FCS_MODE_ACAH;
    run_frames(&s, &in, &out, 1);
    CHECK(out.eng_state == FCS_ENG_ENGAGED);
    CHECK(out.mode == FCS_MODE_SAS);
}

/* @verifies LLR-016, LLR-019 @kind normal */
static void t_pilot_disengage(void)
{
    nominal_inputs(&in);
    engage_to(&s, &in, &out, FCS_MODE_ACAH);
    in.att[0][0] = 0.1f;               /* attitude error -> FCS command */
    in.att[1][0] = 0.1f;
    in.att[2][0] = 0.1f;
    run_frames(&s, &in, &out, 20);
    CHECK(fabsf(out.act_cmd[FCS_CH_A]) > 0.1f);
    in.stick[FCS_CH_A] = 2.0f;
    in.stick[FCS_CH_B] = -1.0f;
    in.disengage_req = 1u;
    run_frames(&s, &in, &out, 1);
    CHECK(out.eng_state == FCS_ENG_DISENGAGED);
    CHECK(out.mode == FCS_MODE_DIRECT);
    CHECK_NEAR(out.act_cmd[FCS_CH_A], 2.0f, 0.0f);  /* same frame */
    CHECK_NEAR(out.act_cmd[FCS_CH_B], -1.0f, 0.0f);
}

/* @verifies LLR-018 @kind normal */
static void t_reset(void)
{
    nominal_inputs(&in);
    engage_to(&s, &in, &out, FCS_MODE_ACAH);
    in.engage_req = 0u;
    in.disengage_req = 1u;
    run_frames(&s, &in, &out, 2);
    in.reset_req = 1u;                  /* reset while disengage held */
    run_frames(&s, &in, &out, 2);
    CHECK(out.eng_state == FCS_ENG_DISENGAGED);
    in.disengage_req = 0u;
    run_frames(&s, &in, &out, 1);
    CHECK(out.eng_state == FCS_ENG_STANDBY);
    in.reset_req = 0u;
    run_frames(&s, &in, &out, 1);
    CHECK(out.eng_state == FCS_ENG_STANDBY);
}

/* @verifies LLR-017, LLR-023 @kind robustness */
static void t_auto_disengage(void)
{
    nominal_inputs(&in);
    engage_to(&s, &in, &out, FCS_MODE_ACAH);
    in.ahrs_valid[0] = 0u;
    in.ahrs_valid[1] = 0u;
    in.ahrs_valid[2] = 0u;
    run_frames(&s, &in, &out, 1);
    CHECK(out.eng_state == FCS_ENG_DISENGAGED);
    CHECK((out.warn & FCS_W_AUTO_DISENGAGE) != 0u);
    CHECK((out.warn & FCS_W_AHRS_FAIL) != 0u);
}

/* @verifies LLR-020 @kind normal */
static void t_mode_allowed(void)
{
    fcs_t t;
    fcs_in_t i;
    nominal_inputs(&i);
    fcs_init(&t);
    t.ahrs_mon.nused = 3u;
    t.adc_mon.nused = 3u;
    t.ias_v = 5.0f;
    CHECK(fcs_mode_allowed(&t, &i, FCS_MODE_SAS, 1u) == 1u);
    CHECK(fcs_mode_allowed(&t, &i, FCS_MODE_ACAH, 1u) == 1u);
    CHECK(fcs_mode_allowed(&t, &i, FCS_MODE_HOVER, 1u) == 1u);
    CHECK(fcs_mode_allowed(&t, &i, FCS_MODE_VEL, 1u) == 0u);
    /* hover: entry 10.3 m/s, stay 12.9 m/s */
    t.ias_v = 11.5f;
    CHECK(fcs_mode_allowed(&t, &i, FCS_MODE_HOVER, 1u) == 0u);
    CHECK(fcs_mode_allowed(&t, &i, FCS_MODE_HOVER, 0u) == 1u);
    /* velocity hold: entry 20.6 m/s, stay 18 m/s */
    t.ias_v = 19.0f;
    CHECK(fcs_mode_allowed(&t, &i, FCS_MODE_VEL, 1u) == 0u);
    CHECK(fcs_mode_allowed(&t, &i, FCS_MODE_VEL, 0u) == 1u);
    t.ias_v = 25.0f;
    CHECK(fcs_mode_allowed(&t, &i, FCS_MODE_VEL, 1u) == 1u);
    /* outer-loop conditions one at a time */
    t.adc_mon.nused = 1u;
    CHECK(fcs_mode_allowed(&t, &i, FCS_MODE_VEL, 1u) == 0u);
    t.adc_mon.nused = 3u;
    i.nav_valid = 0u;
    CHECK(fcs_mode_allowed(&t, &i, FCS_MODE_VEL, 1u) == 0u);
    i.nav_valid = 1u;
    t.ahrs_mon.nused = 1u;
    CHECK(fcs_mode_allowed(&t, &i, FCS_MODE_VEL, 1u) == 0u);
    CHECK(fcs_mode_allowed(&t, &i, FCS_MODE_ACAH, 1u) == 0u);
    CHECK(fcs_mode_allowed(&t, &i, FCS_MODE_SAS, 1u) == 1u);
    t.ahrs_mon.nused = 0u;
    CHECK(fcs_mode_allowed(&t, &i, FCS_MODE_SAS, 1u) == 0u);
    CHECK(fcs_mode_allowed(&t, &i, 9u, 1u) == 0u);          /* invalid mode id */
    CHECK(fcs_mode_allowed(&t, &i, FCS_MODE_DIRECT, 1u) == 0u);
}

/* @verifies LLR-022 @kind normal */
static void t_mode_select_edge(void)
{
    nominal_inputs(&in);
    engage_to(&s, &in, &out, FCS_MODE_SAS);
    CHECK(out.mode == FCS_MODE_SAS);
    in.mode_req = FCS_MODE_ACAH;
    run_frames(&s, &in, &out, 1);
    CHECK(out.mode == FCS_MODE_ACAH);
    in.mode_req = FCS_MODE_VEL;         /* not allowed at hover speed */
    run_frames(&s, &in, &out, 1);
    CHECK(out.mode == FCS_MODE_ACAH);
    in.ias[0] = 30.0f;                  /* allowed later, but no new request edge */
    in.ias[1] = 30.0f;
    in.ias[2] = 30.0f;
    run_frames(&s, &in, &out, 5);
    CHECK(out.mode == FCS_MODE_ACAH);
    in.mode_req = FCS_MODE_ACAH;        /* request equal to current mode */
    run_frames(&s, &in, &out, 1);
    CHECK(out.mode == FCS_MODE_ACAH);
    in.mode_req = FCS_MODE_VEL;
    run_frames(&s, &in, &out, 1);
    CHECK(out.mode == FCS_MODE_VEL);
}

/* @verifies LLR-023 @kind normal */
static void t_downmode(void)
{
    nominal_inputs(&in);
    engage_to(&s, &in, &out, FCS_MODE_HOVER);
    CHECK(out.mode == FCS_MODE_HOVER);
    in.nav_valid = 0u;
    run_frames(&s, &in, &out, 1);
    CHECK(out.mode == FCS_MODE_ACAH);
    CHECK((out.warn & FCS_W_DOWNMODE) != 0u);
    CHECK((out.warn & FCS_W_NAV_INVALID) != 0u);
    in.nav_valid = 1u;                  /* no automatic re-entry */
    run_frames(&s, &in, &out, 3);
    CHECK(out.mode == FCS_MODE_ACAH);
    in.ahrs_valid[2] = 0u;              /* first AHRS lane lost: ACAH kept */
    run_frames(&s, &in, &out, 2);
    CHECK(out.mode == FCS_MODE_ACAH);
    in.ahrs_valid[1] = 0u;              /* second lane: down to SAS */
    run_frames(&s, &in, &out, 1);
    CHECK(out.mode == FCS_MODE_SAS);
    CHECK(out.eng_state == FCS_ENG_ENGAGED);
}

/* @verifies LLR-024, LLR-029 @kind normal */
static void t_capture_on_change(void)
{
    nominal_inputs(&in);
    in.att[0][0] = 0.05f;
    in.att[1][0] = 0.05f;
    in.att[2][0] = 0.05f;
    in.att[0][2] = 1.0f;
    in.att[1][2] = 1.0f;
    in.att[2][2] = 1.0f;
    engage_to(&s, &in, &out, FCS_MODE_ACAH);
    CHECK_NEAR(s.ax_roll.ref, 0.05f, 1e-6);
    CHECK_NEAR(s.ax_yaw.ref, 1.0f, 1e-6);
    CHECK_NEAR(s.ax_roll.integ, 0.0f, 1e-4);
    CHECK_NEAR(out.att_cmd[0], 0.05f, 1e-6);
    CHECK_NEAR(s.h_ref, 30.0f, 1e-4);
    /* axis states return to HOLD on a mode change */
    in.mode_req = FCS_MODE_HOVER;
    s.axis[1] = FCS_AX_OVERRIDE;
    run_frames(&s, &in, &out, 1);
    CHECK(out.mode == FCS_MODE_HOVER);
    CHECK(out.axis_state[1] == FCS_AX_HOLD);
}

/* @verifies LLR-025 @kind normal */
static void t_yaw_override(void)
{
    float psi0;
    nominal_inputs(&in);
    engage_to(&s, &in, &out, FCS_MODE_ACAH);
    psi0 = out.att_cmd[2];
    in.stick[FCS_CH_P] = 2.0f;
    run_frames(&s, &in, &out, 100);
    CHECK(out.axis_state[3] == FCS_AX_OVERRIDE);
    CHECK_NEAR(out.att_cmd[2] - psi0, 2.0f * FCS_PEDAL_RATE_GAIN * 1.0f, 2e-3);
    in.stick[FCS_CH_P] = 0.5f;          /* inside detent: heading held */
    run_frames(&s, &in, &out, 50);
    CHECK(out.axis_state[3] == FCS_AX_HOLD);
    CHECK_NEAR(out.att_cmd[2] - psi0, 2.0f * FCS_PEDAL_RATE_GAIN * 1.0f, 2e-3);
}

/* @verifies LLR-026 @kind normal */
static void t_heave_axis(void)
{
    nominal_inputs(&in);
    engage_to(&s, &in, &out, FCS_MODE_HOVER);
    in.stick[FCS_CH_C] = 2.0f;
    run_frames(&s, &in, &out, 1);
    CHECK(out.axis_state[0] == FCS_AX_OVERRIDE);
    in.alt[0] = 35.0f;
    in.alt[1] = 35.0f;
    in.alt[2] = 35.0f;
    run_frames(&s, &in, &out, 1);
    CHECK_NEAR(s.h_ref, 35.0f, 1e-4);   /* reference follows in override */
    in.stick[FCS_CH_C] = 0.0f;
    in.hdot[0] = 1.0f;
    in.hdot[1] = 1.0f;
    in.hdot[2] = 1.0f;
    run_frames(&s, &in, &out, 1);
    CHECK(out.axis_state[0] == FCS_AX_CAPTURE);
    run_frames(&s, &in, &out, 1);       /* still climbing: stays in capture */
    CHECK(out.axis_state[0] == FCS_AX_CAPTURE);
    in.stick[FCS_CH_C] = 2.0f;          /* re-override from capture */
    run_frames(&s, &in, &out, 1);
    CHECK(out.axis_state[0] == FCS_AX_OVERRIDE);
    in.stick[FCS_CH_C] = 0.0f;
    in.alt[0] = 36.0f;                  /* still climbing: reference follows */
    in.alt[1] = 36.0f;
    in.alt[2] = 36.0f;
    run_frames(&s, &in, &out, 1);
    CHECK(out.axis_state[0] == FCS_AX_CAPTURE);
    in.hdot[0] = 0.1f;
    in.hdot[1] = 0.1f;
    in.hdot[2] = 0.1f;
    run_frames(&s, &in, &out, 1);
    CHECK(out.axis_state[0] == FCS_AX_HOLD);
    CHECK_NEAR(s.h_ref, 36.0f, 1e-4);
}

/* @verifies LLR-027 @kind normal */
static void t_trc_axis(void)
{
    nominal_inputs(&in);
    engage_to(&s, &in, &out, FCS_MODE_HOVER);
    in.stick[FCS_CH_A] = 3.0f;
    in.stick[FCS_CH_B] = -3.0f;
    run_frames(&s, &in, &out, 1);
    CHECK(out.axis_state[2] == FCS_AX_OVERRIDE);
    CHECK(out.axis_state[1] == FCS_AX_OVERRIDE);
    in.vel_e = 1.0f;
    in.pos_e = 4.0f;
    run_frames(&s, &in, &out, 1);
    CHECK_NEAR(s.posy_ref, 4.0f, 1e-5);
    in.stick[FCS_CH_A] = 0.0f;
    in.stick[FCS_CH_B] = 0.0f;
    in.pos_e = 5.0f;                    /* still moving: capture, reference follows */
    run_frames(&s, &in, &out, 1);
    CHECK(out.axis_state[2] == FCS_AX_CAPTURE);
    CHECK(out.axis_state[1] == FCS_AX_CAPTURE);
    CHECK_NEAR(s.posy_ref, 5.0f, 1e-5);
    in.vel_e = 0.1f;                    /* slowed below 0.3 m/s: hold */
    run_frames(&s, &in, &out, 1);
    CHECK(out.axis_state[2] == FCS_AX_HOLD);
    CHECK(out.axis_state[1] == FCS_AX_HOLD);
    CHECK_NEAR(s.posy_ref, 5.0f, 1e-5);
}

/* @verifies LLR-028 @kind normal */
static void t_vel_axis(void)
{
    nominal_inputs(&in);
    in.ias[0] = 30.0f;
    in.ias[1] = 30.0f;
    in.ias[2] = 30.0f;
    in.vel_n = 30.0f;
    engage_to(&s, &in, &out, FCS_MODE_VEL);
    CHECK(out.mode == FCS_MODE_VEL);
    CHECK_NEAR(s.vx_ref, 30.0f, 1e-4);
    in.stick[FCS_CH_B] = -2.0f;
    in.stick[FCS_CH_A] = 2.0f;
    in.vel_n = 27.0f;
    run_frames(&s, &in, &out, 1);
    CHECK(out.axis_state[1] == FCS_AX_OVERRIDE);
    CHECK(out.axis_state[2] == FCS_AX_OVERRIDE);
    CHECK_NEAR(s.vx_ref, 27.0f, 1e-4);   /* reference follows */
    in.stick[FCS_CH_B] = 0.0f;
    in.stick[FCS_CH_A] = 0.0f;
    run_frames(&s, &in, &out, 1);
    CHECK(out.axis_state[1] == FCS_AX_HOLD);
    CHECK(out.axis_state[2] == FCS_AX_HOLD);
}

/* @verifies LLR-027, LLR-029 @kind robustness */
static void t_corrupt_states(void)
{
    nominal_inputs(&in);
    engage_to(&s, &in, &out, FCS_MODE_HOVER);
    s.axis[1] = 7u;                     /* corrupted axis state */
    run_frames(&s, &in, &out, 1);
    CHECK(out.axis_state[1] == FCS_AX_HOLD);
    s.eng = 9u;                         /* corrupted engage state */
    run_frames(&s, &in, &out, 1);
    CHECK(out.eng_state == FCS_ENG_DISENGAGED);
    CHECK(out.mode == FCS_MODE_DIRECT);
}

const test_case_t MODE_TESTS[] = {
    { "T-ENG-01 power-up BIT", t_powerup_bit },
    { "T-ENG-02 BIT failure conditions", t_bit_fail },
    { "T-ENG-03 engage", t_engage },
    { "T-ENG-04 engage fallback mode", t_engage_fallback },
    { "T-ENG-05 pilot disengage priority", t_pilot_disengage },
    { "T-ENG-06 reset", t_reset },
    { "T-ENG-07 automatic disengage", t_auto_disengage },
    { "T-MOD-01 mode allowance", t_mode_allowed },
    { "T-MOD-02 mode selection on request edge", t_mode_select_edge },
    { "T-MOD-03 automatic downmode", t_downmode },
    { "T-MOD-04 capture on engagement / mode change", t_capture_on_change },
    { "T-AX-01 yaw rate command / heading hold", t_yaw_override },
    { "T-AX-02 heave override / capture / hold", t_heave_axis },
    { "T-AX-03 TRC override / capture / hold", t_trc_axis },
    { "T-AX-04 velocity-hold override", t_vel_axis },
    { "T-AX-05 corrupted state recovery", t_corrupt_states },
    { NULL, NULL }
};
