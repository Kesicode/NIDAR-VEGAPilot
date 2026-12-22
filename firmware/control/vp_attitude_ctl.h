#ifndef VP_ATTITUDE_CTL_H
#define VP_ATTITUDE_CTL_H

#include <stdbool.h>
#include <stdint.h>
#include "vp_mahony.h"
#include "vp_types.h"

/*
 * Standalone cascaded attitude controller (B4.4a):
 *   RC Input -> Attitude Setpoint -> Outer Angle P -> Inner Rate PID -> Axis Effort
 *
 * Units & Frames:
 *   - Body FRD (+X Forward/Roll, +Y Right/Pitch, +Z Down/Yaw).
 *   - Angles in radians, angular rates in rad/s, dt in seconds.
 *   - Outputs are dimensionless normalized axis effort in [-1.0f, +1.0f]
 *     (NOT physical torque in N*m).
 *
 * Isolation:
 *   - Caller-owned static state; zero heap allocation.
 *   - Not connected to vp_core, mixer, arming, or live PWM output in B4.4a.
 */

#define VP_ATTITUDE_CTL_PROVISIONAL_MAX_RC_AGE_US  100000U
#define VP_ATTITUDE_CTL_PROVISIONAL_MAX_EST_AGE_US 20000U

typedef struct {
    float max_tilt_sp_rad;                   /* (0, VP_MAX_SAFE_TILT_RAD); rad */
    float max_rate_sp_rad_s[3];              /* [roll, pitch, yaw] rad/s (> 0) */
    float att_p_gain[2];                     /* [roll, pitch] outer angle P: 1/s */
    float rate_kp[3];                        /* norm effort / (rad/s) */
    float rate_ki[3];                        /* norm effort / rad */
    float rate_kd[3];                        /* norm effort / (rad/s^2) */
    float rate_i_max[3];                     /* norm effort clamp (<= out_max) */
    float rate_d_lpf_cutoff_hz;              /* Hz: (0, 0.5 / max_dt_s) */
    float out_max[3];                        /* norm effort limit in (0, 1] */
    float integrator_enable_thrust_min_norm; /* [0, 1]; low-thrust inhibition heuristic */
    float min_dt_s;                          /* > 0 */
    float max_dt_s;                          /* >= min_dt_s */
    uint32_t max_est_age_us;                 /* (0, 0x80000000U) */
    uint32_t max_rc_age_us;                  /* (0, 0x80000000U) */
    uint32_t max_setpoint_age_us;            /* (0, 0x80000000U) */
} vp_attitude_ctl_config_t;

typedef struct {
    uint32_t timestamp_us;
    float roll_rad;
    float pitch_rad;
    float yaw_rate_rad_s;
    float thrust_norm; /* [0.0f, 1.0f] */
    bool valid;
} vp_attitude_setpoint_t;

typedef struct {
    float roll_norm;   /* [-1.0f, +1.0f] dimensionless */
    float pitch_norm;  /* [-1.0f, +1.0f] dimensionless */
    float yaw_norm;    /* [-1.0f, +1.0f] dimensionless */
    float thrust_norm; /* [0.0f, +1.0f] dimensionless */
    bool valid;
} vp_axis_effort_t;

typedef struct {
    vp_attitude_ctl_config_t cfg;
    float rate_i[3];
    float prev_rate_meas[3];
    float d_filt[3];
    uint32_t last_update_us;
    bool has_last_update;
    bool has_prev_rate;
    bool initialized;
} vp_attitude_ctl_state_t;

/* Populate provisional SIL defaults (not hardware- or flight-tuned). */
vp_status_t vp_attitude_ctl_default_config(vp_attitude_ctl_config_t *cfg);

/* Validate config and initialize controller atomically; preserves *st on failure. */
vp_status_t vp_attitude_ctl_init(
    vp_attitude_ctl_state_t *st,
    const vp_attitude_ctl_config_t *cfg
);

/*
 * Reset integrators, derivative/LPF history, and update timestamp while preserving cfg.
 * NOTE: State reset only; NOT true bumpless transfer.
 */
vp_status_t vp_attitude_ctl_reset(vp_attitude_ctl_state_t *st);

/*
 * Validate RC input (link_ok, freshness at now_us, finiteness, strict stick bounds)
 * and map to bounded attitude setpoint. Preserves numerical fields and sets
 * sp_out->valid = false on failure.
 */
vp_status_t vp_attitude_ctl_map_rc(
    const vp_attitude_ctl_config_t *cfg,
    uint32_t now_us,
    const vp_rc_input_t *rc,
    vp_attitude_setpoint_t *sp_out
);

/*
 * Execute one cascaded attitude -> rate PID step at monotonic time now_us.
 * Independently validates setpoint, estimator freshness, and measured dt_s.
 * On failure: preserves numerical output fields, sets effort_out->valid = false,
 * and preserves controller state (except documented max_dt_s timestamp re-anchor).
 */
vp_status_t vp_attitude_ctl_step(
    vp_attitude_ctl_state_t *st,
    uint32_t now_us,
    const vp_attitude_setpoint_t *sp,
    const vp_attitude_estimate_t *est,
    bool prev_mixer_saturated,
    vp_axis_effort_t *effort_out
);

#endif /* VP_ATTITUDE_CTL_H */
