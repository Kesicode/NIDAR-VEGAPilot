#include "vp_mahony.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

#define VP_MAHONY_HALF_U32_RANGE 0x80000000U

static bool vec3f_is_finite(const float v[3]) {
    return isfinite(v[0]) && isfinite(v[1]) && isfinite(v[2]);
}

static float clamp_f32(float x, float lo, float hi) {
    if (x < lo) {
        return lo;
    }
    if (x > hi) {
        return hi;
    }
    return x;
}

static void mark_estimate_invalid(vp_attitude_estimate_t *out) {
    if (out != NULL) {
        out->valid = false;
        out->heading_valid = false;
    }
}

static vp_status_t validate_config(const vp_mahony_config_t *cfg) {
    if (cfg == NULL) {
        return VP_ERR_INVALID_ARG;
    }
    if (!isfinite(cfg->kp) || !isfinite(cfg->ki) ||
        !isfinite(cfg->max_gyro_bias_rad_s) ||
        !isfinite(cfg->min_dt_s) || !isfinite(cfg->max_dt_s) ||
        !isfinite(cfg->accel_min_norm_mps2) || !isfinite(cfg->accel_max_norm_mps2)) {
        return VP_ERR_NAN;
    }
    if (cfg->kp < 0.0f || cfg->ki < 0.0f || cfg->max_gyro_bias_rad_s < 0.0f) {
        return VP_ERR_INVALID_ARG;
    }
    if (cfg->min_dt_s <= 0.0f || cfg->max_dt_s < cfg->min_dt_s) {
        return VP_ERR_INVALID_ARG;
    }
    if (cfg->accel_min_norm_mps2 <= 0.0f ||
        cfg->accel_max_norm_mps2 <= cfg->accel_min_norm_mps2) {
        return VP_ERR_INVALID_ARG;
    }
    return VP_OK;
}

static vp_status_t prepare_initial_quat(const vp_quat_t *q_init, vp_quat_t *out) {
    if (q_init == NULL) {
        return vp_quat_identity(out);
    }
    vp_quat_t cand = *q_init;
    vp_status_t res = vp_quat_normalize(&cand);
    if (res != VP_OK) {
        return res;
    }
    *out = cand;
    return VP_OK;
}

vp_status_t vp_mahony_default_config(vp_mahony_config_t *cfg) {
    if (cfg == NULL) {
        return VP_ERR_INVALID_ARG;
    }
    cfg->kp = 2.0f;
    cfg->ki = 0.05f;
    cfg->max_gyro_bias_rad_s = 0.5f;
    cfg->min_dt_s = 0.0005f;
    cfg->max_dt_s = 0.020f;
    cfg->accel_min_norm_mps2 = 0.7f * VP_MAHONY_GRAVITY_MPS2;
    cfg->accel_max_norm_mps2 = 1.3f * VP_MAHONY_GRAVITY_MPS2;
    return VP_OK;
}

vp_status_t vp_mahony_init(
    vp_mahony_state_t *st,
    const vp_mahony_config_t *cfg,
    const vp_quat_t *q_init
) {
    if (st == NULL || cfg == NULL) {
        return VP_ERR_INVALID_ARG;
    }
    vp_status_t res = validate_config(cfg);
    if (res != VP_OK) {
        return res;
    }

    vp_mahony_state_t cand;
    memset(&cand, 0, sizeof(cand));
    cand.cfg = *cfg;
    res = prepare_initial_quat(q_init, &cand.q_ned_from_body);
    if (res != VP_OK) {
        return res;
    }
    cand.initialized = true;
    *st = cand;
    return VP_OK;
}

vp_status_t vp_mahony_reset(vp_mahony_state_t *st, const vp_quat_t *q_init) {
    if (st == NULL || !st->initialized) {
        return VP_ERR_INVALID_ARG;
    }
    vp_quat_t q_new;
    vp_status_t res = prepare_initial_quat(q_init, &q_new);
    if (res != VP_OK) {
        return res;
    }

    st->q_ned_from_body = q_new;
    memset(&st->gyro_bias_rad_s, 0, sizeof(st->gyro_bias_rad_s));
    memset(&st->health, 0, sizeof(st->health));
    st->last_timestamp_us = 0U;
    st->has_last_timestamp = false;
    st->faulted = false;
    return VP_OK;
}

vp_status_t vp_mahony_update(
    vp_mahony_state_t *st,
    const vp_imu_sample_t *imu,
    vp_attitude_estimate_t *out
) {
    if (st == NULL || !st->initialized) {
        mark_estimate_invalid(out);
        return VP_ERR_INVALID_ARG;
    }
    if (imu == NULL || out == NULL) {
        mark_estimate_invalid(out);
        st->health.invalid_input_count++;
        st->faulted = true;
        return VP_ERR_INVALID_ARG;
    }
    if (!imu->valid) {
        mark_estimate_invalid(out);
        st->health.invalid_input_count++;
        st->faulted = true;
        return VP_ERR_INVALID_ARG;
    }
    if (!vec3f_is_finite(imu->accel_mps2) || !vec3f_is_finite(imu->gyro_rps)) {
        mark_estimate_invalid(out);
        st->health.invalid_input_count++;
        st->faulted = true;
        return VP_ERR_NAN;
    }

    /* First sample: record timestamp and publish initialized attitude without dt=0 step */
    if (!st->has_last_timestamp) {
        float r0 = 0.0f, p0 = 0.0f, y0 = 0.0f;
        vp_status_t er = vp_quat_to_euler_rad(&st->q_ned_from_body, &r0, &p0, &y0);
        if (er != VP_OK) {
            mark_estimate_invalid(out);
            st->faulted = true;
            return er;
        }
        out->timestamp_us = imu->timestamp_us;
        out->q_ned_from_body = st->q_ned_from_body;
        out->roll_rad = r0;
        out->pitch_rad = p0;
        out->yaw_rad = y0;
        out->rate_rad_s[0] = imu->gyro_rps[0] - st->gyro_bias_rad_s.x;
        out->rate_rad_s[1] = imu->gyro_rps[1] - st->gyro_bias_rad_s.y;
        out->rate_rad_s[2] = imu->gyro_rps[2] - st->gyro_bias_rad_s.z;
        out->valid = true;
        out->heading_valid = false;

        st->last_timestamp_us = imu->timestamp_us;
        st->has_last_timestamp = true;
        st->health.update_count++;
        if (st->faulted) {
            st->health.recovery_count++;
            st->faulted = false;
        }
        return VP_OK;
    }

    /* Wraparound-safe dt calculation */
    uint32_t delta_us = imu->timestamp_us - st->last_timestamp_us;
    if (delta_us == 0U || delta_us >= VP_MAHONY_HALF_U32_RANGE) {
        mark_estimate_invalid(out);
        st->health.dt_error_count++;
        st->faulted = true;
        return VP_ERR_INVALID_ARG;
    }

    float dt_s = (float)delta_us * 1e-6f;
    if (dt_s < st->cfg.min_dt_s) {
        mark_estimate_invalid(out);
        st->health.dt_error_count++;
        st->faulted = true;
        return VP_ERR_INVALID_ARG;
    }
    if (dt_s > st->cfg.max_dt_s) {
        /* Re-anchor timestamp across excessive gap so next valid sample recovers cleanly */
        mark_estimate_invalid(out);
        st->health.dt_error_count++;
        st->faulted = true;
        st->last_timestamp_us = imu->timestamp_us;
        return VP_ERR_TIMEOUT;
    }

    /* Accelerometer norm check & gating */
    float ax = imu->accel_mps2[0];
    float ay = imu->accel_mps2[1];
    float az = imu->accel_mps2[2];
    float a_norm = sqrtf(ax * ax + ay * ay + az * az);
    bool use_accel = isfinite(a_norm) &&
                     (a_norm >= st->cfg.accel_min_norm_mps2) &&
                     (a_norm <= st->cfg.accel_max_norm_mps2);

    vp_vec3_t e_acc = { 0.0f, 0.0f, 0.0f };
    vp_vec3_t bias_cand = st->gyro_bias_rad_s;

    if (use_accel) {
        float inv_norm = 1.0f / a_norm;
        vp_vec3_t g_meas_body = {
            -ax * inv_norm,
            -ay * inv_norm,
            -az * inv_norm
        };
        const vp_vec3_t g_ned_unit = { 0.0f, 0.0f, 1.0f };
        vp_vec3_t g_pred_body;
        vp_status_t rot_res = vp_quat_rotate_ned_to_body(
            &st->q_ned_from_body,
            &g_ned_unit,
            &g_pred_body
        );
        if (rot_res != VP_OK) {
            mark_estimate_invalid(out);
            st->faulted = true;
            return rot_res;
        }

        e_acc.x = g_meas_body.y * g_pred_body.z - g_meas_body.z * g_pred_body.y;
        e_acc.y = g_meas_body.z * g_pred_body.x - g_meas_body.x * g_pred_body.z;
        e_acc.z = g_meas_body.x * g_pred_body.y - g_meas_body.y * g_pred_body.x;

        float b_lim = st->cfg.max_gyro_bias_rad_s;
        bias_cand.x = clamp_f32(st->gyro_bias_rad_s.x - st->cfg.ki * e_acc.x * dt_s, -b_lim, b_lim);
        bias_cand.y = clamp_f32(st->gyro_bias_rad_s.y - st->cfg.ki * e_acc.y * dt_s, -b_lim, b_lim);
        bias_cand.z = clamp_f32(st->gyro_bias_rad_s.z - st->cfg.ki * e_acc.z * dt_s, -b_lim, b_lim);
    }

    vp_vec3_t rate_unbiased = {
        imu->gyro_rps[0] - bias_cand.x,
        imu->gyro_rps[1] - bias_cand.y,
        imu->gyro_rps[2] - bias_cand.z
    };
    vp_vec3_t omega_corr = {
        rate_unbiased.x + st->cfg.kp * e_acc.x,
        rate_unbiased.y + st->cfg.kp * e_acc.y,
        rate_unbiased.z + st->cfg.kp * e_acc.z
    };

    vp_quat_t q_cand = st->q_ned_from_body;
    vp_status_t prop_res = vp_quat_propagate(&q_cand, &omega_corr, dt_s, st->cfg.max_dt_s);
    if (prop_res != VP_OK) {
        mark_estimate_invalid(out);
        st->faulted = true;
        return prop_res;
    }

    float roll_rad = 0.0f, pitch_rad = 0.0f, yaw_rad = 0.0f;
    vp_status_t euler_res = vp_quat_to_euler_rad(&q_cand, &roll_rad, &pitch_rad, &yaw_rad);
    if (euler_res != VP_OK) {
        mark_estimate_invalid(out);
        st->faulted = true;
        return euler_res;
    }

    /* Atomic state and output commit */
    st->q_ned_from_body = q_cand;
    st->gyro_bias_rad_s = bias_cand;
    st->last_timestamp_us = imu->timestamp_us;
    st->health.update_count++;
    if (use_accel) {
        st->health.accel_used_count++;
    } else {
        st->health.accel_gated_count++;
    }
    if (st->faulted) {
        st->health.recovery_count++;
        st->faulted = false;
    }

    out->timestamp_us = imu->timestamp_us;
    out->q_ned_from_body = q_cand;
    out->roll_rad = roll_rad;
    out->pitch_rad = pitch_rad;
    out->yaw_rad = yaw_rad;
    out->rate_rad_s[0] = rate_unbiased.x;
    out->rate_rad_s[1] = rate_unbiased.y;
    out->rate_rad_s[2] = rate_unbiased.z;
    out->valid = true;
    out->heading_valid = false;
    return VP_OK;
}

vp_status_t vp_mahony_to_attitude_t(
    const vp_attitude_estimate_t *est,
    vp_attitude_t *out
) {
    if (est == NULL || out == NULL) {
        return VP_ERR_INVALID_ARG;
    }
    if (!est->valid ||
        !isfinite(est->roll_rad) || !isfinite(est->pitch_rad) || !isfinite(est->yaw_rad)) {
        out->valid = false;
        return VP_ERR_INVALID_ARG;
    }
    out->timestamp_us = est->timestamp_us;
    out->roll_rad = est->roll_rad;
    out->pitch_rad = est->pitch_rad;
    out->yaw_rad = est->yaw_rad;
    out->valid = true;
    return VP_OK;
}
