/*
 * fcs.h - public interface of the rotorcraft flight control software (FCS).
 *
 * Fixed-step design: call fcs_init() once, then fcs_step() every
 * FCS_DT_S seconds.  All state lives in the caller-owned fcs_t object;
 * there is no dynamic memory and no global mutable data.
 *
 * Units: angles rad, rates rad/s, speeds m/s, lengths m, control commands
 * cm of cockpit-equivalent travel measured from the trim position.
 * Channel order for controls: [0]=collective C, [1]=longitudinal B,
 * [2]=lateral A, [3]=pedal P.
 */
#ifndef FCS_H
#define FCS_H

#include <stdint.h>

#define FCS_DT_S        (0.01f)
#define FCS_NLANE       (3u)
#define FCS_NCH         (4u)
#define FCS_CH_C        (0u)
#define FCS_CH_B        (1u)
#define FCS_CH_A        (2u)
#define FCS_CH_P        (3u)

/* engage layer (layer 1) */
#define FCS_ENG_OFF         (0u)
#define FCS_ENG_BIT         (1u)
#define FCS_ENG_STANDBY     (2u)
#define FCS_ENG_ENGAGED     (3u)
#define FCS_ENG_DISENGAGED  (4u)

/* control mode layer (layer 2) */
#define FCS_MODE_DIRECT     (0u)
#define FCS_MODE_SAS        (1u)
#define FCS_MODE_ACAH       (2u)
#define FCS_MODE_HOVER      (3u)
#define FCS_MODE_VEL        (4u)

/* axis layer (layer 3): index 0=heave 1=longitudinal 2=lateral 3=yaw */
#define FCS_AX_HOLD         (0u)
#define FCS_AX_OVERRIDE     (1u)
#define FCS_AX_CAPTURE      (2u)

/* warning bits */
#define FCS_W_AHRS_LANE_ISO   (0x0001u)
#define FCS_W_ADC_LANE_ISO    (0x0002u)
#define FCS_W_AHRS_FAIL       (0x0004u)
#define FCS_W_ADC_FAIL        (0x0008u)
#define FCS_W_NAV_INVALID     (0x0010u)
#define FCS_W_DOWNMODE        (0x0020u)
#define FCS_W_BIT_FAIL        (0x0040u)
#define FCS_W_AUTO_DISENGAGE  (0x0080u)
#define FCS_W_SATURATION      (0x0100u)
#define FCS_W_DUPLEX_MISCMP   (0x0200u)

typedef struct {
    float   gyro[FCS_NLANE][3];   /* [lane][p,q,r] rad/s */
    float   att[FCS_NLANE][3];    /* [lane][phi,theta,psi] rad */
    uint8_t ahrs_valid[FCS_NLANE];
    float   ias[FCS_NLANE];       /* indicated airspeed m/s */
    float   alt[FCS_NLANE];       /* baro altitude m */
    float   hdot[FCS_NLANE];      /* vertical speed m/s (up positive) */
    uint8_t adc_valid[FCS_NLANE];
    float   vel_n;                /* navigation ground velocity north m/s */
    float   vel_e;
    float   pos_n;                /* navigation position north m */
    float   pos_e;
    uint8_t nav_valid;
    float   stick[FCS_NCH];       /* pilot controls, cm from trim */
    uint8_t engage_req;
    uint8_t disengage_req;
    uint8_t reset_req;
    uint8_t bit_ok;
    uint8_t mode_req;
} fcs_in_t;

typedef struct {
    float    act_cmd[FCS_NCH];    /* actuator command, cm from trim */
    float    voted_rate[3];
    float    voted_att[3];
    float    voted_ias;
    float    voted_alt;
    float    voted_hdot;
    float    att_cmd[3];          /* attitude command phi, theta, psi (rad) */
    float    sched;               /* gain-schedule fraction 0=hover 1=60 kt */
    uint16_t warn;
    uint8_t  eng_state;
    uint8_t  mode;
    uint8_t  ahrs_lanes;          /* number of lanes in use */
    uint8_t  adc_lanes;
    uint8_t  ahrs_mask;           /* bit k set: lane k in use */
    uint8_t  adc_mask;
    uint8_t  axis_state[4];
} fcs_out_t;

/* ---- internal state types (exposed only so the caller can own storage) */
typedef struct {
    float b0, b1, b2, a1, a2;
    float x1, x2, y1, y2;
} fcs_biquad_t;

typedef struct {
    uint8_t isolated[FCS_NLANE];
    uint8_t miscount[FCS_NLANE];
    uint8_t invcount[FCS_NLANE];
    uint8_t dualcount;
    uint8_t failed;
    uint8_t nused;
    uint8_t mask;
    uint8_t dual_miscompare;
} fcs_monitor_t;

typedef struct {
    float a_m;      /* command-model attitude */
    float r_m;      /* command-model rate */
    float integ;    /* attitude-error integrator */
    float a_c;      /* attitude command */
    float ref;      /* captured attitude reference */
} fcs_axis_t;

typedef struct {
    uint8_t       eng;
    uint8_t       mode;
    uint8_t       last_mode_req;
    uint8_t       axis[4];
    uint16_t      bit_frames;
    uint16_t      warn_latched;
    fcs_monitor_t ahrs_mon;
    fcs_monitor_t adc_mon;
    float         rate_v[3];
    float         att_v[3];
    float         ias_v, alt_v, hdot_v;
    fcs_biquad_t  notch[3];
    fcs_biquad_t  lpf[3];
    float         rate_f[3];
    float         sched;
    fcs_axis_t    ax_roll, ax_pitch, ax_yaw;
    float         h_ref, hdot_int;
    float         vx_ref, vy_ref, posx_ref, posy_ref;
    float         vx_int, vy_int;
    float         theta_ol, phi_ol;
    float         u_prev[FCS_NCH];
    float         fade_off[FCS_NCH];
    uint16_t      fade_left;
    uint8_t       prev_mode;
    uint8_t       prev_eng;
} fcs_t;

void     fcs_init(fcs_t *s);
void     fcs_step(fcs_t *s, const fcs_in_t *in, fcs_out_t *out);
uint32_t fcs_sizeof_state(void);
uint32_t fcs_sizeof_in(void);
uint32_t fcs_sizeof_out(void);

#endif /* FCS_H */
