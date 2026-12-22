#include "vp_imu.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

#define VP_IMU_HALF_U32_RANGE 0x80000000U

static bool vec3_is_finite(const float v[3]) {
    return isfinite(v[0]) && isfinite(v[1]) && isfinite(v[2]);
}

static void mark_output_invalid(vp_imu_conditioned_t *out) {
    if (out != NULL) {
        out->sample.valid = false;
        out->temp_valid = false;
        out->dt_valid = false;
    }
}

static vp_status_t validate_config(const vp_imu_config_t *cfg) {
    if (cfg == NULL) {
        return VP_ERR_INVALID_ARG;
    }
    if (cfg->max_sample_age_us == 0U || cfg->max_sample_age_us >= VP_IMU_HALF_U32_RANGE) {
        return VP_ERR_INVALID_ARG;
    }
    if (!isfinite(cfg->max_abs_accel_mps2) || !isfinite(cfg->max_abs_gyro_rad_s)) {
        return VP_ERR_NAN;
    }
    if (cfg->max_abs_accel_mps2 <= 0.0f || cfg->max_abs_gyro_rad_s <= 0.0f) {
        return VP_ERR_INVALID_ARG;
    }
    return VP_OK;
}

static void mat3_mul_vec3(const float m[3][3], const float v[3], float out[3]) {
    out[0] = m[0][0] * v[0] + m[0][1] * v[1] + m[0][2] * v[2];
    out[1] = m[1][0] * v[0] + m[1][1] * v[1] + m[1][2] * v[2];
    out[2] = m[2][0] * v[0] + m[2][1] * v[1] + m[2][2] * v[2];
}

vp_status_t vp_imu_calib_identity(vp_imu_calib_t *calib) {
    if (calib == NULL) {
        return VP_ERR_INVALID_ARG;
    }
    memset(calib, 0, sizeof(*calib));
    calib->accel_scale[0] = 1.0f;
    calib->accel_scale[1] = 1.0f;
    calib->accel_scale[2] = 1.0f;
    calib->sensor_to_body_dcm[0][0] = 1.0f;
    calib->sensor_to_body_dcm[1][1] = 1.0f;
    calib->sensor_to_body_dcm[2][2] = 1.0f;
    return VP_OK;
}

vp_status_t vp_imu_validate_calib(const vp_imu_calib_t *calib) {
    if (calib == NULL) {
        return VP_ERR_INVALID_ARG;
    }
    if (!vec3_is_finite(calib->accel_bias_sensor_mps2) ||
        !vec3_is_finite(calib->accel_scale) ||
        !vec3_is_finite(calib->gyro_bias_sensor_rad_s)) {
        return VP_ERR_NAN;
    }
    for (size_t i = 0U; i < 3U; ++i) {
        if (calib->accel_scale[i] <= 0.0f) {
            return VP_ERR_INVALID_ARG;
        }
        for (size_t j = 0U; j < 3U; ++j) {
            if (!isfinite(calib->sensor_to_body_dcm[i][j])) {
                return VP_ERR_NAN;
            }
        }
    }

    const float (*m)[3] = calib->sensor_to_body_dcm;

    /* Row and column orthonormality: M * M^T == I and M^T * M == I */
    for (size_t i = 0U; i < 3U; ++i) {
        for (size_t j = 0U; j < 3U; ++j) {
            float row_dot = m[i][0] * m[j][0] + m[i][1] * m[j][1] + m[i][2] * m[j][2];
            float col_dot = m[0][i] * m[0][j] + m[1][i] * m[1][j] + m[2][i] * m[2][j];
            float target = (i == j) ? 1.0f : 0.0f;
            if (!isfinite(row_dot) || !isfinite(col_dot)) {
                return VP_ERR_NAN;
            }
            if (fabsf(row_dot - target) > VP_IMU_DCM_ORTHO_TOL ||
                fabsf(col_dot - target) > VP_IMU_DCM_ORTHO_TOL) {
                return VP_ERR_INVALID_ARG;
            }
        }
    }

    /* Proper rotation check: det(M) == +1 (rejects reflections) */
    float det =
        m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1]) -
        m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0]) +
        m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
    if (!isfinite(det)) {
        return VP_ERR_NAN;
    }
    if (fabsf(det - 1.0f) > VP_IMU_DCM_DET_TOL) {
        return VP_ERR_INVALID_ARG;
    }

    return VP_OK;
}

vp_status_t vp_imu_init(
    vp_imu_state_t *st,
    const vp_imu_calib_t *calib,
    const vp_imu_config_t *cfg
) {
    if (st == NULL || calib == NULL || cfg == NULL) {
        return VP_ERR_INVALID_ARG;
    }

    vp_status_t res = vp_imu_validate_calib(calib);
    if (res != VP_OK) {
        return res;
    }
    res = validate_config(cfg);
    if (res != VP_OK) {
        return res;
    }

    vp_imu_state_t cand;
    memset(&cand, 0, sizeof(cand));
    cand.calib = *calib;
    cand.cfg = *cfg;
    cand.initialized = true;
    *st = cand;
    return VP_OK;
}

vp_status_t vp_imu_reset(vp_imu_state_t *st) {
    if (st == NULL || !st->initialized) {
        return VP_ERR_INVALID_ARG;
    }
    memset(&st->health, 0, sizeof(st->health));
    st->last_timestamp_us = 0U;
    st->seq = 0U;
    st->has_last_timestamp = false;
    return VP_OK;
}

static vp_status_t apply_calib_and_mount_validated(
    const vp_imu_calib_t *calib,
    const float accel_sensor_mps2[3],
    const float gyro_sensor_rad_s[3],
    float accel_body_out[3],
    float gyro_body_out[3]
) {
    if (!vec3_is_finite(accel_sensor_mps2) || !vec3_is_finite(gyro_sensor_rad_s)) {
        return VP_ERR_NAN;
    }

    float accel_cal[3];
    float gyro_cal[3];
    for (size_t i = 0U; i < 3U; ++i) {
        accel_cal[i] = (accel_sensor_mps2[i] - calib->accel_bias_sensor_mps2[i]) *
                       calib->accel_scale[i];
        gyro_cal[i] = gyro_sensor_rad_s[i] - calib->gyro_bias_sensor_rad_s[i];
    }
    if (!vec3_is_finite(accel_cal) || !vec3_is_finite(gyro_cal)) {
        return VP_ERR_NAN;
    }

    float accel_body[3];
    float gyro_body[3];
    mat3_mul_vec3(calib->sensor_to_body_dcm, accel_cal, accel_body);
    mat3_mul_vec3(calib->sensor_to_body_dcm, gyro_cal, gyro_body);
    if (!vec3_is_finite(accel_body) || !vec3_is_finite(gyro_body)) {
        return VP_ERR_NAN;
    }

    accel_body_out[0] = accel_body[0];
    accel_body_out[1] = accel_body[1];
    accel_body_out[2] = accel_body[2];
    gyro_body_out[0] = gyro_body[0];
    gyro_body_out[1] = gyro_body[1];
    gyro_body_out[2] = gyro_body[2];
    return VP_OK;
}

vp_status_t vp_imu_apply_calib_and_mount(
    const vp_imu_calib_t *calib,
    const float accel_sensor_mps2[3],
    const float gyro_sensor_rad_s[3],
    float accel_body_out[3],
    float gyro_body_out[3]
) {
    if (calib == NULL || accel_sensor_mps2 == NULL || gyro_sensor_rad_s == NULL ||
        accel_body_out == NULL || gyro_body_out == NULL) {
        return VP_ERR_INVALID_ARG;
    }

    vp_status_t res = vp_imu_validate_calib(calib);
    if (res != VP_OK) {
        return res;
    }

    return apply_calib_and_mount_validated(
        calib,
        accel_sensor_mps2,
        gyro_sensor_rad_s,
        accel_body_out,
        gyro_body_out
    );
}

vp_status_t vp_imu_process_sample(
    vp_imu_state_t *st,
    const vp_imu_sensor_si_sample_t *in,
    uint32_t now_us,
    vp_imu_conditioned_t *out
) {
    if (st == NULL || !st->initialized) {
        mark_output_invalid(out);
        return VP_ERR_INVALID_ARG;
    }
    if (in == NULL || out == NULL) {
        mark_output_invalid(out);
        st->health.invalid_count++;
        return VP_ERR_INVALID_ARG;
    }

    /* Validate input sample flag */
    if (!in->valid) {
        mark_output_invalid(out);
        st->health.invalid_count++;
        return VP_ERR_INVALID_ARG;
    }

    /* Modular wraparound-safe timestamp age & ordering checks */
    uint32_t age_us = now_us - in->timestamp_us;
    if (age_us >= VP_IMU_HALF_U32_RANGE) {
        /* Sample appears in the future or delta is ambiguous (>= 2^31 us) */
        mark_output_invalid(out);
        st->health.timestamp_order_error_count++;
        return VP_ERR_INVALID_ARG;
    }
    if (age_us > st->cfg.max_sample_age_us) {
        mark_output_invalid(out);
        st->health.stale_count++;
        return VP_ERR_TIMEOUT;
    }

    uint32_t dt_us = 0U;
    bool dt_valid = false;
    if (st->has_last_timestamp) {
        dt_us = in->timestamp_us - st->last_timestamp_us;
        if (dt_us == 0U || dt_us >= VP_IMU_HALF_U32_RANGE) {
            mark_output_invalid(out);
            st->health.timestamp_order_error_count++;
            return VP_ERR_INVALID_ARG;
        }
        dt_valid = true;
    }

    /* Optional temperature finiteness check */
    if (in->temp_valid && !isfinite(in->temp_c)) {
        mark_output_invalid(out);
        st->health.invalid_count++;
        return VP_ERR_NAN;
    }

    /* Validate calibration on current state */
    vp_status_t cal_res = vp_imu_validate_calib(&st->calib);
    if (cal_res != VP_OK) {
        mark_output_invalid(out);
        st->health.calib_error_count++;
        return cal_res;
    }

    /* Calibrate and transform sensor-frame SI vectors into Body FRD */
    float accel_body[3];
    float gyro_body[3];
    vp_status_t math_res = apply_calib_and_mount_validated(
        &st->calib,
        in->accel_sensor_mps2,
        in->gyro_sensor_rad_s,
        accel_body,
        gyro_body
    );
    if (math_res != VP_OK) {
        mark_output_invalid(out);
        st->health.invalid_count++;
        return math_res;
    }

    /* Configurable physical-limit checks on Body FRD outputs */
    for (size_t i = 0U; i < 3U; ++i) {
        if (fabsf(accel_body[i]) > st->cfg.max_abs_accel_mps2 ||
            fabsf(gyro_body[i]) > st->cfg.max_abs_gyro_rad_s) {
            mark_output_invalid(out);
            st->health.invalid_count++;
            return VP_ERR_INVALID_ARG;
        }
    }

    /* Commit candidate state and output atomically after all checks succeed */
    uint32_t next_seq = st->seq + 1U;
    out->sample.timestamp_us = in->timestamp_us;
    out->sample.accel_mps2[0] = accel_body[0];
    out->sample.accel_mps2[1] = accel_body[1];
    out->sample.accel_mps2[2] = accel_body[2];
    out->sample.gyro_rps[0] = gyro_body[0];
    out->sample.gyro_rps[1] = gyro_body[1];
    out->sample.gyro_rps[2] = gyro_body[2];
    out->sample.valid = true;
    out->temp_c = in->temp_valid ? in->temp_c : 0.0f;
    out->temp_valid = in->temp_valid;
    out->seq = next_seq;
    out->dt_us = dt_us;
    out->dt_valid = dt_valid;

    st->last_timestamp_us = in->timestamp_us;
    st->has_last_timestamp = true;
    st->seq = next_seq;
    st->health.accepted_count++;
    return VP_OK;
}
