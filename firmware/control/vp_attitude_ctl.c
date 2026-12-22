#include "vp_attitude_ctl.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

#define VP_CTL_PI_F            3.14159265358979323846f
#define VP_CTL_TWO_PI_F        (2.0f * VP_CTL_PI_F)
#define VP_CTL_HALF_U32_RANGE  0x80000000U

static float clamp_f32(float x, float lo, float hi) {
    if (x < lo) {
        return lo;
    }
    if (x > hi) {
        return hi;
    }
    return x;
}

static float wrap_pi_f32(float a) {
    while (a > VP_CTL_PI_F) {
        a -= VP_CTL_TWO_PI_F;
    }
    while (a <= -VP_CTL_PI_F) {
        a += VP_CTL_TWO_PI_F;
    }
    return a;
}

static vp_status_t check_timestamp_fresh(
    uint32_t now_us,
    uint32_t sample_us,
    uint32_t max_age_us
) {
    uint32_t age_us = now_us - sample_us;
    if (age_us >= VP_CTL_HALF_U32_RANGE) {
        return VP_ERR_INVALID_ARG;
    }
    if (age_us > max_age_us) {
        return VP_ERR_TIMEOUT;
    }
    return VP_OK;
}

static vp_status_t validate_config(const vp_attitude_ctl_config_t *cfg) {
    if (cfg == NULL) {
        return VP_ERR_INVALID_ARG;
    }
    if (!isfinite(cfg->max_tilt_sp_rad) ||
        !isfinite(cfg->att_p_gain[0]) || !isfinite(cfg->att_p_gain[1]) ||
        !isfinite(cfg->rate_d_lpf_cutoff_hz) ||
        !isfinite(cfg->integrator_enable_thrust_min_norm) ||
        !isfinite(cfg->min_dt_s) || !isfinite(cfg->max_dt_s)) {
        return VP_ERR_NAN;
    }
    for (size_t i = 0U; i < 3U; ++i) {
        if (!isfinite(cfg->max_rate_sp_rad_s[i]) ||
            !isfinite(cfg->rate_kp[i]) ||
            !isfinite(cfg->rate_ki[i]) ||
            !isfinite(cfg->rate_kd[i]) ||
            !isfinite(cfg->rate_i_max[i]) ||
            !isfinite(cfg->out_max[i])) {
            return VP_ERR_NAN;
        }
    }

    if (cfg->max_tilt_sp_rad <= 0.0f || cfg->max_tilt_sp_rad >= VP_MAX_SAFE_TILT_RAD) {
        return VP_ERR_INVALID_ARG;
    }
    if (cfg->att_p_gain[0] < 0.0f || cfg->att_p_gain[1] < 0.0f) {
        return VP_ERR_INVALID_ARG;
    }
    for (size_t i = 0U; i < 3U; ++i) {
        if (cfg->max_rate_sp_rad_s[i] <= 0.0f ||
            cfg->rate_kp[i] < 0.0f ||
            cfg->rate_ki[i] < 0.0f ||
            cfg->rate_kd[i] < 0.0f ||
            cfg->rate_i_max[i] < 0.0f ||
            cfg->out_max[i] <= 0.0f ||
            cfg->out_max[i] > 1.0f ||
            cfg->rate_i_max[i] > cfg->out_max[i]) {
            return VP_ERR_INVALID_ARG;
        }
    }

    if (cfg->integrator_enable_thrust_min_norm < 0.0f ||
        cfg->integrator_enable_thrust_min_norm > 1.0f) {
        return VP_ERR_INVALID_ARG;
    }
    if (cfg->min_dt_s <= 0.0f || cfg->max_dt_s < cfg->min_dt_s) {
        return VP_ERR_INVALID_ARG;
    }
    if (cfg->rate_d_lpf_cutoff_hz <= 0.0f ||
        cfg->rate_d_lpf_cutoff_hz >= (0.5f / cfg->max_dt_s)) {
        return VP_ERR_INVALID_ARG;
    }
    if (cfg->max_est_age_us == 0U || cfg->max_est_age_us >= VP_CTL_HALF_U32_RANGE ||
        cfg->max_rc_age_us == 0U || cfg->max_rc_age_us >= VP_CTL_HALF_U32_RANGE ||
        cfg->max_setpoint_age_us == 0U || cfg->max_setpoint_age_us >= VP_CTL_HALF_U32_RANGE) {
        return VP_ERR_INVALID_ARG;
    }

    return VP_OK;
}

vp_status_t vp_attitude_ctl_default_config(vp_attitude_ctl_config_t *cfg) {
    if (cfg == NULL) {
        return VP_ERR_INVALID_ARG;
    }

    vp_attitude_ctl_config_t cand;
    memset(&cand, 0, sizeof(cand));
    cand.max_tilt_sp_rad = 0.5235988f; /* 30 deg provisional */
    cand.max_rate_sp_rad_s[0] = 3.4906585f; /* 200 deg/s */
    cand.max_rate_sp_rad_s[1] = 3.4906585f;
    cand.max_rate_sp_rad_s[2] = 2.6179939f; /* 150 deg/s */
    cand.att_p_gain[0] = 4.5f;
    cand.att_p_gain[1] = 4.5f;

    cand.rate_kp[0] = 0.15f;
    cand.rate_kp[1] = 0.15f;
    cand.rate_kp[2] = 0.25f;
    cand.rate_ki[0] = 0.10f;
    cand.rate_ki[1] = 0.10f;
    cand.rate_ki[2] = 0.05f;
    cand.rate_kd[0] = 0.003f;
    cand.rate_kd[1] = 0.003f;
    cand.rate_kd[2] = 0.0f;
    cand.rate_i_max[0] = 0.30f;
    cand.rate_i_max[1] = 0.30f;
    cand.rate_i_max[2] = 0.25f;
    cand.out_max[0] = 1.0f;
    cand.out_max[1] = 1.0f;
    cand.out_max[2] = 1.0f;

    cand.rate_d_lpf_cutoff_hz = 15.0f;
    cand.integrator_enable_thrust_min_norm = 0.10f;
    cand.min_dt_s = 0.0005f;
    cand.max_dt_s = 0.020f;
    cand.max_est_age_us = VP_ATTITUDE_CTL_PROVISIONAL_MAX_EST_AGE_US;
    cand.max_rc_age_us = VP_ATTITUDE_CTL_PROVISIONAL_MAX_RC_AGE_US;
    cand.max_setpoint_age_us = VP_ATTITUDE_CTL_PROVISIONAL_MAX_RC_AGE_US;

    *cfg = cand;
    return VP_OK;
}

vp_status_t vp_attitude_ctl_init(
    vp_attitude_ctl_state_t *st,
    const vp_attitude_ctl_config_t *cfg
) {
    if (st == NULL || cfg == NULL) {
        return VP_ERR_INVALID_ARG;
    }
    vp_status_t res = validate_config(cfg);
    if (res != VP_OK) {
        return res;
    }

    vp_attitude_ctl_state_t cand;
    memset(&cand, 0, sizeof(cand));
    cand.cfg = *cfg;
    cand.initialized = true;
    *st = cand;
    return VP_OK;
}

vp_status_t vp_attitude_ctl_reset(vp_attitude_ctl_state_t *st) {
    if (st == NULL || !st->initialized) {
        return VP_ERR_INVALID_ARG;
    }
    memset(st->rate_i, 0, sizeof(st->rate_i));
    memset(st->prev_rate_meas, 0, sizeof(st->prev_rate_meas));
    memset(st->d_filt, 0, sizeof(st->d_filt));
    st->last_update_us = 0U;
    st->has_last_update = false;
    st->has_prev_rate = false;
    return VP_OK;
}

vp_status_t vp_attitude_ctl_map_rc(
    const vp_attitude_ctl_config_t *cfg,
    uint32_t now_us,
    const vp_rc_input_t *rc,
    vp_attitude_setpoint_t *sp_out
) {
    if (sp_out != NULL) {
        sp_out->valid = false;
    }
    if (cfg == NULL || rc == NULL || sp_out == NULL) {
        return VP_ERR_INVALID_ARG;
    }
    vp_status_t res = validate_config(cfg);
    if (res != VP_OK) {
        return res;
    }
    if (!rc->link_ok) {
        return VP_ERR_STATE;
    }
    res = check_timestamp_fresh(now_us, rc->timestamp_us, cfg->max_rc_age_us);
    if (res != VP_OK) {
        return res;
    }
    if (!isfinite(rc->roll) || !isfinite(rc->pitch) ||
        !isfinite(rc->yaw) || !isfinite(rc->throttle)) {
        return VP_ERR_NAN;
    }
    if (rc->roll < -1.0f || rc->roll > 1.0f ||
        rc->pitch < -1.0f || rc->pitch > 1.0f ||
        rc->yaw < -1.0f || rc->yaw > 1.0f ||
        rc->throttle < 0.0f || rc->throttle > 1.0f) {
        return VP_ERR_INVALID_ARG;
    }

    sp_out->timestamp_us = rc->timestamp_us;
    sp_out->roll_rad = rc->roll * cfg->max_tilt_sp_rad;
    sp_out->pitch_rad = rc->pitch * cfg->max_tilt_sp_rad;
    sp_out->yaw_rate_rad_s = rc->yaw * cfg->max_rate_sp_rad_s[2];
    sp_out->thrust_norm = rc->throttle;
    sp_out->valid = true;
    return VP_OK;
}

vp_status_t vp_attitude_ctl_step(
    vp_attitude_ctl_state_t *st,
    uint32_t now_us,
    const vp_attitude_setpoint_t *sp,
    const vp_attitude_estimate_t *est,
    bool prev_mixer_saturated,
    vp_axis_effort_t *effort_out
) {
    if (effort_out == NULL) {
        return VP_ERR_INVALID_ARG;
    }
    if (st == NULL || !st->initialized) {
        effort_out->valid = false;
        return VP_ERR_INVALID_ARG;
    }

    /* Validate setpoint independently */
    if (sp == NULL || !sp->valid) {
        effort_out->valid = false;
        return VP_ERR_INVALID_ARG;
    }
    vp_status_t sp_fresh = check_timestamp_fresh(now_us, sp->timestamp_us, st->cfg.max_setpoint_age_us);
    if (sp_fresh != VP_OK) {
        effort_out->valid = false;
        return sp_fresh;
    }
    if (!isfinite(sp->roll_rad) || !isfinite(sp->pitch_rad) ||
        !isfinite(sp->yaw_rate_rad_s) || !isfinite(sp->thrust_norm)) {
        effort_out->valid = false;
        return VP_ERR_NAN;
    }
    if (fabsf(sp->roll_rad) > st->cfg.max_tilt_sp_rad ||
        fabsf(sp->pitch_rad) > st->cfg.max_tilt_sp_rad ||
        fabsf(sp->yaw_rate_rad_s) > st->cfg.max_rate_sp_rad_s[2] ||
        sp->thrust_norm < 0.0f || sp->thrust_norm > 1.0f) {
        effort_out->valid = false;
        return VP_ERR_INVALID_ARG;
    }

    /* Validate estimator independently */
    if (est == NULL || !est->valid) {
        effort_out->valid = false;
        return VP_ERR_INVALID_ARG;
    }
    vp_status_t est_fresh = check_timestamp_fresh(now_us, est->timestamp_us, st->cfg.max_est_age_us);
    if (est_fresh != VP_OK) {
        effort_out->valid = false;
        return est_fresh;
    }
    if (!isfinite(est->roll_rad) || !isfinite(est->pitch_rad) ||
        !isfinite(est->rate_rad_s[0]) || !isfinite(est->rate_rad_s[1]) || !isfinite(est->rate_rad_s[2])) {
        effort_out->valid = false;
        return VP_ERR_NAN;
    }

    /* Determine elapsed dt_s */
    bool first_tick = !st->has_last_update;
    float dt_s = 0.0f;
    if (!first_tick) {
        uint32_t delta_us = now_us - st->last_update_us;
        if (delta_us == 0U || delta_us >= VP_CTL_HALF_U32_RANGE) {
            effort_out->valid = false;
            return VP_ERR_INVALID_ARG;
        }
        dt_s = (float)delta_us * 1e-6f;
        if (dt_s < st->cfg.min_dt_s) {
            effort_out->valid = false;
            return VP_ERR_INVALID_ARG;
        }
        if (dt_s > st->cfg.max_dt_s) {
            /* Long scheduling gap: preserve integrators, re-anchor, reset D history */
            st->last_update_us = now_us;
            memset(st->d_filt, 0, sizeof(st->d_filt));
            st->has_prev_rate = false;
            effort_out->valid = false;
            return VP_ERR_TIMEOUT;
        }
    }

    /* Outer attitude P loop -> desired body rates (rad/s) */
    float roll_err = wrap_pi_f32(sp->roll_rad - est->roll_rad);
    float pitch_err = wrap_pi_f32(sp->pitch_rad - est->pitch_rad);
    float rate_sp[3];
    rate_sp[0] = clamp_f32(st->cfg.att_p_gain[0] * roll_err,
                           -st->cfg.max_rate_sp_rad_s[0], st->cfg.max_rate_sp_rad_s[0]);
    rate_sp[1] = clamp_f32(st->cfg.att_p_gain[1] * pitch_err,
                           -st->cfg.max_rate_sp_rad_s[1], st->cfg.max_rate_sp_rad_s[1]);
    rate_sp[2] = clamp_f32(sp->yaw_rate_rad_s,
                           -st->cfg.max_rate_sp_rad_s[2], st->cfg.max_rate_sp_rad_s[2]);

    /* Inner rate PID with candidate state */
    float rate_i_cand[3];
    float d_filt_cand[3];
    float u_out[3];
    float alpha = 0.0f;
    if (!first_tick && st->has_prev_rate) {
        float tau = 1.0f / (VP_CTL_TWO_PI_F * st->cfg.rate_d_lpf_cutoff_hz);
        alpha = dt_s / (tau + dt_s);
    }

    bool allow_i_global = !first_tick &&
                          !prev_mixer_saturated &&
                          (sp->thrust_norm > st->cfg.integrator_enable_thrust_min_norm);

    for (size_t k = 0U; k < 3U; ++k) {
        float meas = est->rate_rad_s[k];
        float err = rate_sp[k] - meas;
        float p_term = st->cfg.rate_kp[k] * err;
        float i_base = first_tick ? 0.0f : st->rate_i[k];

        float d_term = 0.0f;
        if (!first_tick && st->has_prev_rate) {
            float d_raw = -(meas - st->prev_rate_meas[k]) / dt_s;
            d_filt_cand[k] = st->d_filt[k] + alpha * (d_raw - st->d_filt[k]);
            d_term = st->cfg.rate_kd[k] * d_filt_cand[k];
        } else {
            d_filt_cand[k] = 0.0f;
        }

        float u_pre = p_term + i_base + d_term;
        bool sat_pos = (u_pre >= st->cfg.out_max[k]) && (err > 0.0f);
        bool sat_neg = (u_pre <= -st->cfg.out_max[k]) && (err < 0.0f);

        if (allow_i_global && !sat_pos && !sat_neg) {
            rate_i_cand[k] = clamp_f32(
                st->rate_i[k] + st->cfg.rate_ki[k] * err * dt_s,
                -st->cfg.rate_i_max[k],
                st->cfg.rate_i_max[k]
            );
        } else {
            rate_i_cand[k] = st->rate_i[k];
        }

        float i_used = first_tick ? 0.0f : rate_i_cand[k];
        u_out[k] = clamp_f32(p_term + i_used + d_term,
                             -st->cfg.out_max[k], st->cfg.out_max[k]);

        if (!isfinite(d_filt_cand[k]) || !isfinite(rate_i_cand[k]) || !isfinite(u_out[k])) {
            effort_out->valid = false;
            return VP_ERR_NAN;
        }
    }

    /* Atomic state & output commit */
    for (size_t k = 0U; k < 3U; ++k) {
        st->rate_i[k] = rate_i_cand[k];
        st->d_filt[k] = d_filt_cand[k];
        st->prev_rate_meas[k] = est->rate_rad_s[k];
    }
    st->last_update_us = now_us;
    st->has_last_update = true;
    st->has_prev_rate = true;

    effort_out->roll_norm = u_out[0];
    effort_out->pitch_norm = u_out[1];
    effort_out->yaw_norm = u_out[2];
    effort_out->thrust_norm = sp->thrust_norm;
    effort_out->valid = true;
    return VP_OK;
}
