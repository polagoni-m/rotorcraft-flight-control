/* fcs_internal.h - functions shared between FCS translation units. */
#ifndef FCS_INTERNAL_H
#define FCS_INTERNAL_H

#include "fcs.h"
#include "fcs_gains.h"

#define FCS_PERSIST_FRAMES_U8 ((uint8_t)FCS_PERSIST_FRAMES)

#define FCS_PI          (3.14159265f)
#define FCS_G           (9.80665f)
#define FCS_BIT_FRAMES  (50u)       /* 0.5 s power-up BIT */
#define FCS_FADE_FRAMES (100u)      /* 1.0 s transient fader */
#define FCS_FINITE_MAX  (1.0e6f)

/* mode entry / stay airspeed limits (m/s) */
#define FCS_HOVER_ENTRY_IAS (10.3f) /* 20 kt */
#define FCS_HOVER_STAY_IAS  (12.9f) /* 25 kt */
#define FCS_VEL_ENTRY_IAS   (20.6f) /* 40 kt */
#define FCS_VEL_STAY_IAS    (18.0f) /* 35 kt */

#define FCS_CAPTURE_SPEED   (0.3f)  /* m/s, capture threshold */
#define FCS_HDOT_CMD_MAX    (3.0f)  /* m/s */
#define FCS_VEL_CMD_MAX     (3.0f)  /* m/s */
#define FCS_ATT_OL_MAX      (0.26f) /* rad, outer-loop attitude authority */

/* fcs_voter.c */
uint8_t fcs_is_finite(float x);
float   fcs_wrap_pi(float a);
float   fcs_mid3(float a, float b, float c);
void    fcs_monitor_init(fcs_monitor_t *m);
#define FCS_MAXSIG (6u)
void    fcs_vote_group(fcs_monitor_t *m, const float *lanes, uint32_t nsig,
                       const uint8_t valid[FCS_NLANE], const float thr[FCS_MAXSIG],
                       const uint8_t is_angle[FCS_MAXSIG], float voted[FCS_MAXSIG]);

/* fcs_filters.c */
void  fcs_notch_init(fcs_biquad_t *f, float hz, float zn, float zd, float dt);
void  fcs_lpf1_init(fcs_biquad_t *f, float hz, float dt);
float fcs_biquad_step(fcs_biquad_t *f, float x);
void  fcs_biquad_reset(fcs_biquad_t *f, float x);

/* fcs_modes.c */
uint8_t fcs_mode_allowed(const fcs_t *s, const fcs_in_t *in, uint8_t mode, uint8_t entering);
void    fcs_engage_logic(fcs_t *s, const fcs_in_t *in);
void    fcs_mode_logic(fcs_t *s, const fcs_in_t *in);
void    fcs_axis_logic(fcs_t *s, const fcs_in_t *in);

/* fcs_law.c */
float fcs_clamp(float x, float lo, float hi);
float fcs_sched_fraction(float ias, float prev, uint8_t ias_ok);
float fcs_lerp(const float g[2], float s);
void  fcs_law_capture(fcs_t *s);
void  fcs_law_step(fcs_t *s, const fcs_in_t *in, float u[FCS_NCH]);
void  fcs_fader_start(fcs_t *s, const float u_new[FCS_NCH]);
void  fcs_fader_apply(fcs_t *s, float u[FCS_NCH]);
uint8_t fcs_limit_outputs(float u[FCS_NCH]);

#endif /* FCS_INTERNAL_H */
