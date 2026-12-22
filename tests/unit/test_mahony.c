#include "vp_test.h"
#include "vp_mahony.h"
#include <math.h>
#include <string.h>

#define MAHONY_PI_F 3.14159265358979323846f
#define TOL_EXACT   1e-6
#define TOL_CONV    1e-2
#define TOL_RATE    1e-3
#define TOL_BIAS    5e-3

static vp_imu_sample_t make_imu(
    uint32_t ts_us,
    float ax, float ay, float az,
    float gx, float gy, float gz
) {
    vp_imu_sample_t s;
    memset(&s, 0, sizeof(s));
    s.timestamp_us = ts_us;
    s.accel_mps2[0] = ax;
    s.accel_mps2[1] = ay;
    s.accel_mps2[2] = az;
    s.gyro_rps[0] = gx;
    s.gyro_rps[1] = gy;
    s.gyro_rps[2] = gz;
    s.valid = true;
    return s;
}

static float quat_norm(const vp_quat_t *q) {
    return sqrtf(q->q[0] * q->q[0] + q->q[1] * q->q[1] +
                 q->q[2] * q->q[2] + q->q[3] * q->q[3]);
}

static vp_quat_t axis_angle_q(float ax, float ay, float az, float angle_rad) {
    float h = 0.5f * angle_rad;
    float s = sinf(h);
    vp_quat_t q = { { cosf(h), ax * s, ay * s, az * s } };
    return q;
}

int main(void) {
    vp_mahony_config_t cfg;
    vp_mahony_state_t st;
    vp_attitude_estimate_t est;
    memset(&est, 0, sizeof(est));

    VP_ASSERT_EQ_INT(VP_OK, vp_mahony_default_config(&cfg));
    VP_ASSERT_NEAR(2.0, cfg.kp, TOL_EXACT);
    VP_ASSERT_NEAR(0.05, cfg.ki, TOL_EXACT);

    /* 1. Stationary level identity */
    VP_ASSERT_EQ_INT(VP_OK, vp_mahony_init(&st, &cfg, NULL));
    uint32_t t_us = 10000U;
    for (int i = 0; i < 100; ++i) {
        vp_imu_sample_t s = make_imu(t_us, 0.0f, 0.0f, -VP_MAHONY_GRAVITY_MPS2, 0.0f, 0.0f, 0.0f);
        VP_ASSERT_EQ_INT(VP_OK, vp_mahony_update(&st, &s, &est));
        VP_ASSERT_TRUE(est.valid);
        VP_ASSERT_TRUE(!est.heading_valid);
        t_us += 4000U;
    }
    VP_ASSERT_NEAR(0.0, est.roll_rad, TOL_EXACT);
    VP_ASSERT_NEAR(0.0, est.pitch_rad, TOL_EXACT);
    VP_ASSERT_NEAR(0.0, est.yaw_rad, TOL_EXACT);
    VP_ASSERT_NEAR(1.0, est.q_ned_from_body.q[VP_QUAT_W], TOL_EXACT);

    /* 2 & 3. Positive and negative roll convergence from 15 deg initial error */
    const float deg15 = 15.0f * (MAHONY_PI_F / 180.0f);
    vp_quat_t q_roll_pos_err = axis_angle_q(1.0f, 0.0f, 0.0f, -deg15);
    VP_ASSERT_EQ_INT(VP_OK, vp_mahony_init(&st, &cfg, &q_roll_pos_err));
    /* True roll = +15 deg => stationary accel = [0, -g*sin(15), -g*cos(15)] */
    t_us = 1000U;
    for (int i = 0; i < 1000; ++i) {
        vp_imu_sample_t s = make_imu(
            t_us,
            0.0f,
            -VP_MAHONY_GRAVITY_MPS2 * sinf(deg15),
            -VP_MAHONY_GRAVITY_MPS2 * cosf(deg15),
            0.0f, 0.0f, 0.0f
        );
        VP_ASSERT_EQ_INT(VP_OK, vp_mahony_update(&st, &s, &est));
        t_us += 4000U;
    }
    VP_ASSERT_NEAR(deg15, est.roll_rad, TOL_CONV);

    vp_quat_t q_roll_neg_err = axis_angle_q(1.0f, 0.0f, 0.0f, deg15);
    VP_ASSERT_EQ_INT(VP_OK, vp_mahony_init(&st, &cfg, &q_roll_neg_err));
    t_us = 1000U;
    for (int i = 0; i < 1000; ++i) {
        vp_imu_sample_t s = make_imu(
            t_us,
            0.0f,
            VP_MAHONY_GRAVITY_MPS2 * sinf(deg15),
            -VP_MAHONY_GRAVITY_MPS2 * cosf(deg15),
            0.0f, 0.0f, 0.0f
        );
        VP_ASSERT_EQ_INT(VP_OK, vp_mahony_update(&st, &s, &est));
        t_us += 4000U;
    }
    VP_ASSERT_NEAR(-deg15, est.roll_rad, TOL_CONV);

    /* 4 & 5. Positive and negative pitch convergence */
    vp_quat_t q_pitch_pos_err = axis_angle_q(0.0f, 1.0f, 0.0f, -deg15);
    VP_ASSERT_EQ_INT(VP_OK, vp_mahony_init(&st, &cfg, &q_pitch_pos_err));
    /* True pitch = +15 deg => stationary accel = [+g*sin(15), 0, -g*cos(15)] */
    t_us = 1000U;
    for (int i = 0; i < 1000; ++i) {
        vp_imu_sample_t s = make_imu(
            t_us,
            VP_MAHONY_GRAVITY_MPS2 * sinf(deg15),
            0.0f,
            -VP_MAHONY_GRAVITY_MPS2 * cosf(deg15),
            0.0f, 0.0f, 0.0f
        );
        VP_ASSERT_EQ_INT(VP_OK, vp_mahony_update(&st, &s, &est));
        t_us += 4000U;
    }
    VP_ASSERT_NEAR(deg15, est.pitch_rad, TOL_CONV);

    vp_quat_t q_pitch_neg_err = axis_angle_q(0.0f, 1.0f, 0.0f, deg15);
    VP_ASSERT_EQ_INT(VP_OK, vp_mahony_init(&st, &cfg, &q_pitch_neg_err));
    t_us = 1000U;
    for (int i = 0; i < 1000; ++i) {
        vp_imu_sample_t s = make_imu(
            t_us,
            -VP_MAHONY_GRAVITY_MPS2 * sinf(deg15),
            0.0f,
            -VP_MAHONY_GRAVITY_MPS2 * cosf(deg15),
            0.0f, 0.0f, 0.0f
        );
        VP_ASSERT_EQ_INT(VP_OK, vp_mahony_update(&st, &s, &est));
        t_us += 4000U;
    }
    VP_ASSERT_NEAR(-deg15, est.pitch_rad, TOL_CONV);

    /* 6 & 9. Constant angular rates & yaw integration with heading_valid == false */
    VP_ASSERT_EQ_INT(VP_OK, vp_mahony_init(&st, &cfg, NULL));
    t_us = 1000U;
    for (int i = 0; i <= 250; ++i) { /* first sample + 250 steps = 1.0 s at +1.0 rad/s yaw */
        vp_imu_sample_t s = make_imu(t_us, 0.0f, 0.0f, -VP_MAHONY_GRAVITY_MPS2, 0.0f, 0.0f, 1.0f);
        VP_ASSERT_EQ_INT(VP_OK, vp_mahony_update(&st, &s, &est));
        VP_ASSERT_TRUE(!est.heading_valid);
        t_us += 4000U;
    }
    VP_ASSERT_NEAR(1.0, est.yaw_rad, TOL_RATE);
    VP_ASSERT_NEAR(1.0, est.rate_rad_s[2], TOL_EXACT);

    /* Negative yaw rate */
    VP_ASSERT_EQ_INT(VP_OK, vp_mahony_init(&st, &cfg, NULL));
    t_us = 1000U;
    for (int i = 0; i <= 250; ++i) {
        vp_imu_sample_t s = make_imu(t_us, 0.0f, 0.0f, -VP_MAHONY_GRAVITY_MPS2, 0.0f, 0.0f, -0.8f);
        VP_ASSERT_EQ_INT(VP_OK, vp_mahony_update(&st, &s, &est));
        t_us += 4000U;
    }
    VP_ASSERT_NEAR(-0.8, est.yaw_rad, TOL_RATE);

    /* 7 & 8. Positive and negative stationary gyro-bias convergence */
    vp_mahony_config_t cfg_bias = cfg;
    cfg_bias.ki = 0.5f;
    VP_ASSERT_EQ_INT(VP_OK, vp_mahony_init(&st, &cfg_bias, NULL));
    t_us = 1000U;
    for (int i = 0; i < 4000; ++i) {
        vp_imu_sample_t s = make_imu(t_us, 0.0f, 0.0f, -VP_MAHONY_GRAVITY_MPS2, 0.05f, 0.0f, 0.0f);
        VP_ASSERT_EQ_INT(VP_OK, vp_mahony_update(&st, &s, &est));
        t_us += 4000U;
    }
    VP_ASSERT_NEAR(0.05, st.gyro_bias_rad_s.x, TOL_BIAS);
    VP_ASSERT_NEAR(0.0, est.rate_rad_s[0], TOL_BIAS);

    VP_ASSERT_EQ_INT(VP_OK, vp_mahony_init(&st, &cfg_bias, NULL));
    t_us = 1000U;
    for (int i = 0; i < 4000; ++i) {
        vp_imu_sample_t s = make_imu(t_us, 0.0f, 0.0f, -VP_MAHONY_GRAVITY_MPS2, 0.0f, -0.04f, 0.0f);
        VP_ASSERT_EQ_INT(VP_OK, vp_mahony_update(&st, &s, &est));
        t_us += 4000U;
    }
    VP_ASSERT_NEAR(-0.04, st.gyro_bias_rad_s.y, TOL_BIAS);
    VP_ASSERT_NEAR(0.0, est.rate_rad_s[1], TOL_BIAS);

    /* 10, 11, 12, 14. Acceleration gating, gyro-only propagation, frozen bias, zero accel */
    VP_ASSERT_EQ_INT(VP_OK, vp_mahony_init(&st, &cfg, NULL));
    vp_imu_sample_t s_init = make_imu(1000U, 0.0f, 0.0f, -VP_MAHONY_GRAVITY_MPS2, 0.0f, 0.0f, 0.0f);
    VP_ASSERT_EQ_INT(VP_OK, vp_mahony_update(&st, &s_init, &est));
    /* High linear acceleration (25 m/s^2 > 1.3g) + roll rate +1 rad/s for 0.1 s */
    for (int i = 0; i < 25; ++i) {
        vp_imu_sample_t s_high = make_imu(5000U + (uint32_t)i * 4000U, 25.0f, 0.0f, -VP_MAHONY_GRAVITY_MPS2, 1.0f, 0.0f, 0.0f);
        VP_ASSERT_EQ_INT(VP_OK, vp_mahony_update(&st, &s_high, &est));
    }
    VP_ASSERT_EQ_INT(25U, st.health.accel_gated_count);
    VP_ASSERT_NEAR(0.1, est.roll_rad, TOL_RATE);
    VP_ASSERT_NEAR(0.0, st.gyro_bias_rad_s.x, TOL_EXACT);

    /* Zero acceleration [0,0,0] gated safely without division by zero */
    vp_imu_sample_t s_zero_a = make_imu(105000U, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
    VP_ASSERT_EQ_INT(VP_OK, vp_mahony_update(&st, &s_zero_a, &est));
    VP_ASSERT_TRUE(est.valid);
    VP_ASSERT_EQ_INT(26U, st.health.accel_gated_count);

    /* 13, 15, 16, 17, 18, 23. NaN/Inf, duplicate, backwards, wraparound, min_dt, long gap + recovery */
    VP_ASSERT_EQ_INT(VP_OK, vp_mahony_init(&st, &cfg, NULL));
    vp_imu_sample_t s_w1 = make_imu(0xFFFFF000U, 0.0f, 0.0f, -VP_MAHONY_GRAVITY_MPS2, 0.0f, 0.0f, 1.0f);
    VP_ASSERT_EQ_INT(VP_OK, vp_mahony_update(&st, &s_w1, &est));
    vp_imu_sample_t s_w2 = make_imu(0x00000388U, 0.0f, 0.0f, -VP_MAHONY_GRAVITY_MPS2, 0.0f, 0.0f, 1.0f); /* +5000 us across wrap */
    VP_ASSERT_EQ_INT(VP_OK, vp_mahony_update(&st, &s_w2, &est));
    VP_ASSERT_NEAR(0.005, est.yaw_rad, TOL_RATE);

    const vp_quat_t q_saved = st.q_ned_from_body;
    const uint32_t ts_saved = st.last_timestamp_us;

    /* NaN / Inf / invalid flag */
    vp_imu_sample_t s_nan = make_imu(0x00001000U, NAN, 0.0f, -9.8f, 0.0f, 0.0f, 0.0f);
    VP_ASSERT_EQ_INT(VP_ERR_NAN, vp_mahony_update(&st, &s_nan, &est));
    VP_ASSERT_TRUE(!est.valid);
    VP_ASSERT_TRUE(!est.heading_valid);
    vp_imu_sample_t s_inf = make_imu(0x00001000U, 0.0f, 0.0f, -9.8f, INFINITY, 0.0f, 0.0f);
    VP_ASSERT_EQ_INT(VP_ERR_NAN, vp_mahony_update(&st, &s_inf, &est));
    vp_imu_sample_t s_inv = make_imu(0x00001000U, 0.0f, 0.0f, -9.8f, 0.0f, 0.0f, 0.0f);
    s_inv.valid = false;
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_mahony_update(&st, &s_inv, &est));

    /* Duplicate, backwards, ambiguous, min_dt */
    vp_imu_sample_t s_dup = make_imu(0x00000388U, 0.0f, 0.0f, -9.8f, 0.0f, 0.0f, 0.0f);
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_mahony_update(&st, &s_dup, &est));
    vp_imu_sample_t s_back = make_imu(0x00000100U, 0.0f, 0.0f, -9.8f, 0.0f, 0.0f, 0.0f);
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_mahony_update(&st, &s_back, &est));
    vp_imu_sample_t s_small = make_imu(0x00000388U + 100U, 0.0f, 0.0f, -9.8f, 0.0f, 0.0f, 0.0f);
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_mahony_update(&st, &s_small, &est));
    VP_ASSERT_EQ_INT(ts_saved, st.last_timestamp_us);
    VP_ASSERT_NEAR(q_saved.q[3], st.q_ned_from_body.q[3], TOL_EXACT);

    /* Excessive gap (> 20 ms) re-anchors timestamp and recovers on next valid sample */
    vp_imu_sample_t s_gap = make_imu(0x00000388U + 50000U, 0.0f, 0.0f, -VP_MAHONY_GRAVITY_MPS2, 0.0f, 0.0f, 0.0f);
    VP_ASSERT_EQ_INT(VP_ERR_TIMEOUT, vp_mahony_update(&st, &s_gap, &est));
    VP_ASSERT_TRUE(!est.valid);
    VP_ASSERT_EQ_INT(0x00000388U + 50000U, st.last_timestamp_us);

    vp_imu_sample_t s_rec = make_imu(0x00000388U + 54000U, 0.0f, 0.0f, -VP_MAHONY_GRAVITY_MPS2, 0.0f, 0.0f, 0.0f);
    VP_ASSERT_EQ_INT(VP_OK, vp_mahony_update(&st, &s_rec, &est));
    VP_ASSERT_TRUE(est.valid);
    VP_ASSERT_EQ_INT(1U, st.health.recovery_count);

    /* 20. Gyro-bias anti-windup clamping */
    vp_mahony_config_t cfg_clamp = cfg;
    cfg_clamp.ki = 100.0f;
    cfg_clamp.max_gyro_bias_rad_s = 0.02f;
    VP_ASSERT_EQ_INT(VP_OK, vp_mahony_init(&st, &cfg_clamp, &q_roll_pos_err));
    t_us = 1000U;
    for (int i = 0; i < 50; ++i) {
        vp_imu_sample_t s = make_imu(t_us, 0.0f, -VP_MAHONY_GRAVITY_MPS2 * sinf(deg15), -VP_MAHONY_GRAVITY_MPS2 * cosf(deg15), 0.0f, 0.0f, 0.0f);
        VP_ASSERT_EQ_INT(VP_OK, vp_mahony_update(&st, &s, &est));
        VP_ASSERT_TRUE(fabsf(st.gyro_bias_rad_s.x) <= 0.02f + 1e-6f);
        t_us += 4000U;
    }

    /* 21. Invalid config rejection preserves existing state */
    vp_mahony_config_t bad_cfg = cfg;
    bad_cfg.kp = -1.0f;
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_mahony_init(&st, &bad_cfg, NULL));
    bad_cfg = cfg;
    bad_cfg.min_dt_s = 0.05f;
    bad_cfg.max_dt_s = 0.02f;
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_mahony_init(&st, &bad_cfg, NULL));
    bad_cfg = cfg;
    bad_cfg.accel_min_norm_mps2 = 15.0f;
    bad_cfg.accel_max_norm_mps2 = 10.0f;
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_mahony_init(&st, &bad_cfg, NULL));
    bad_cfg = cfg;
    bad_cfg.ki = NAN;
    VP_ASSERT_EQ_INT(VP_ERR_NAN, vp_mahony_init(&st, &bad_cfg, NULL));

    /* 22. Reset behavior */
    VP_ASSERT_EQ_INT(VP_OK, vp_mahony_reset(&st, NULL));
    VP_ASSERT_EQ_INT(0U, st.health.update_count);
    VP_ASSERT_TRUE(!st.has_last_timestamp);
    VP_ASSERT_NEAR(0.0, st.gyro_bias_rad_s.x, TOL_EXACT);
    VP_ASSERT_NEAR(1.0, st.q_ned_from_body.q[VP_QUAT_W], TOL_EXACT);

    /* 19 & 24. Long-duration stability (10,000 steps @ 250 Hz) + normalization */
    VP_ASSERT_EQ_INT(VP_OK, vp_mahony_init(&st, &cfg, NULL));
    t_us = 1000U;
    for (int i = 0; i < 10000; ++i) {
        vp_imu_sample_t s = make_imu(t_us, 0.0f, 0.0f, -VP_MAHONY_GRAVITY_MPS2, 0.0f, 0.0f, 0.5f);
        VP_ASSERT_EQ_INT(VP_OK, vp_mahony_update(&st, &s, &est));
        t_us += 4000U;
    }
    VP_ASSERT_NEAR(1.0, quat_norm(&st.q_ned_from_body), TOL_EXACT);

    /* 25. vp_mahony_to_attitude_t compatibility */
    vp_attitude_t att;
    VP_ASSERT_EQ_INT(VP_OK, vp_mahony_to_attitude_t(&est, &att));
    VP_ASSERT_TRUE(att.valid);
    VP_ASSERT_EQ_INT(est.timestamp_us, att.timestamp_us);
    VP_ASSERT_NEAR(est.roll_rad, att.roll_rad, TOL_EXACT);
    VP_ASSERT_NEAR(est.pitch_rad, att.pitch_rad, TOL_EXACT);
    VP_ASSERT_NEAR(est.yaw_rad, att.yaw_rad, TOL_EXACT);

    est.valid = false;
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_mahony_to_attitude_t(&est, &att));
    VP_ASSERT_TRUE(!att.valid);

    /* 26. Huge-finite accelerometer gating (1e20f overflows norm^2 -> gated gyro-only) */
    VP_ASSERT_EQ_INT(VP_OK, vp_mahony_init(&st, &cfg, NULL));
    vp_imu_sample_t s_hf0 = make_imu(1000U, 0.0f, 0.0f, -VP_MAHONY_GRAVITY_MPS2, 0.0f, 0.0f, 0.0f);
    VP_ASSERT_EQ_INT(VP_OK, vp_mahony_update(&st, &s_hf0, &est));
    vp_imu_sample_t s_hf1 = make_imu(5000U, 1e20f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f);
    VP_ASSERT_EQ_INT(VP_OK, vp_mahony_update(&st, &s_hf1, &est));
    VP_ASSERT_TRUE(est.valid);
    VP_ASSERT_EQ_INT(1U, st.health.accel_gated_count);
    VP_ASSERT_NEAR(0.004, est.roll_rad, TOL_RATE);
    VP_ASSERT_NEAR(0.0, st.gyro_bias_rad_s.x, TOL_EXACT);
    VP_ASSERT_TRUE(isfinite(st.q_ned_from_body.q[VP_QUAT_W]));
    VP_ASSERT_TRUE(isfinite(st.gyro_bias_rad_s.x));

    /* 27. Ambiguous timestamp delta == 0x80000000U and just-below boundary 0x7FFFFFFFU */
    vp_mahony_config_t cfg_wide = cfg;
    cfg_wide.max_dt_s = 2200.0f; /* allows 2147.48 s forward delta for boundary test */
    VP_ASSERT_EQ_INT(VP_OK, vp_mahony_init(&st, &cfg_wide, NULL));
    vp_imu_sample_t s_amb0 = make_imu(1000U, 0.0f, 0.0f, -VP_MAHONY_GRAVITY_MPS2, 0.0f, 0.0f, 0.0f);
    VP_ASSERT_EQ_INT(VP_OK, vp_mahony_update(&st, &s_amb0, &est));
    vp_imu_sample_t s_amb_exact = make_imu(1000U + 0x80000000U, 0.0f, 0.0f, -VP_MAHONY_GRAVITY_MPS2, 0.0f, 0.0f, 0.0f);
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_mahony_update(&st, &s_amb_exact, &est));
    VP_ASSERT_TRUE(!est.valid);
    VP_ASSERT_EQ_INT(1U, st.health.dt_error_count);
    VP_ASSERT_EQ_INT(1000U, st.last_timestamp_us);
    VP_ASSERT_NEAR(1.0, st.q_ned_from_body.q[VP_QUAT_W], TOL_EXACT);
    VP_ASSERT_NEAR(0.0, st.gyro_bias_rad_s.x, TOL_EXACT);

    vp_imu_sample_t s_below = make_imu(1000U + 0x7FFFFFFFU, 0.0f, 0.0f, -VP_MAHONY_GRAVITY_MPS2, 0.0f, 0.0f, 0.0f);
    VP_ASSERT_EQ_INT(VP_OK, vp_mahony_update(&st, &s_below, &est));
    VP_ASSERT_TRUE(est.valid);
    VP_ASSERT_EQ_INT(1000U + 0x7FFFFFFFU, st.last_timestamp_us);

    /* 28. Output field preservation on failing updates */
    VP_ASSERT_EQ_INT(VP_OK, vp_mahony_init(&st, &cfg, NULL));
    vp_imu_sample_t s_ok0 = make_imu(1000U, 0.0f, 0.0f, -VP_MAHONY_GRAVITY_MPS2, 0.0f, 0.0f, 0.0f);
    VP_ASSERT_EQ_INT(VP_OK, vp_mahony_update(&st, &s_ok0, &est));

    vp_attitude_estimate_t est_sent;
    memset(&est_sent, 0, sizeof(est_sent));
    est_sent.timestamp_us = 777777U;
    est_sent.roll_rad = 0.123f;
    est_sent.pitch_rad = -0.234f;
    est_sent.yaw_rad = 0.345f;
    est_sent.rate_rad_s[0] = 0.4f;
    est_sent.rate_rad_s[1] = -0.5f;
    est_sent.rate_rad_s[2] = 0.6f;
    est_sent.valid = true;
    est_sent.heading_valid = true;

    vp_imu_sample_t s_fail_nan = make_imu(5000U, NAN, 0.0f, -9.8f, 0.0f, 0.0f, 0.0f);
    VP_ASSERT_EQ_INT(VP_ERR_NAN, vp_mahony_update(&st, &s_fail_nan, &est_sent));
    VP_ASSERT_TRUE(!est_sent.valid && !est_sent.heading_valid);
    VP_ASSERT_EQ_INT(777777U, est_sent.timestamp_us);
    VP_ASSERT_NEAR(0.123, est_sent.roll_rad, TOL_EXACT);
    VP_ASSERT_NEAR(-0.234, est_sent.pitch_rad, TOL_EXACT);
    VP_ASSERT_NEAR(0.345, est_sent.yaw_rad, TOL_EXACT);
    VP_ASSERT_NEAR(0.4, est_sent.rate_rad_s[0], TOL_EXACT);

    est_sent.valid = true;
    est_sent.heading_valid = true;
    vp_imu_sample_t s_fail_inv = make_imu(5000U, 0.0f, 0.0f, -9.8f, 0.0f, 0.0f, 0.0f);
    s_fail_inv.valid = false;
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_mahony_update(&st, &s_fail_inv, &est_sent));
    VP_ASSERT_TRUE(!est_sent.valid && !est_sent.heading_valid);
    VP_ASSERT_EQ_INT(777777U, est_sent.timestamp_us);

    est_sent.valid = true;
    vp_imu_sample_t s_fail_dup = make_imu(1000U, 0.0f, 0.0f, -9.8f, 0.0f, 0.0f, 0.0f);
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_mahony_update(&st, &s_fail_dup, &est_sent));
    VP_ASSERT_TRUE(!est_sent.valid);
    VP_ASSERT_EQ_INT(777777U, est_sent.timestamp_us);

    est_sent.valid = true;
    vp_imu_sample_t s_fail_gap = make_imu(50000U, 0.0f, 0.0f, -9.8f, 0.0f, 0.0f, 0.0f);
    VP_ASSERT_EQ_INT(VP_ERR_TIMEOUT, vp_mahony_update(&st, &s_fail_gap, &est_sent));
    VP_ASSERT_TRUE(!est_sent.valid);
    VP_ASSERT_EQ_INT(777777U, est_sent.timestamp_us);
    VP_ASSERT_EQ_INT(50000U, st.last_timestamp_us);

    /* Propagation failure via gyro overflow (1e22f * 0.004)^2 > FLT_MAX */
    est_sent.valid = true;
    vp_imu_sample_t s_fail_prop = make_imu(54000U, 0.0f, 0.0f, -VP_MAHONY_GRAVITY_MPS2, 1e22f, 0.0f, 0.0f);
    VP_ASSERT_EQ_INT(VP_ERR_NAN, vp_mahony_update(&st, &s_fail_prop, &est_sent));
    VP_ASSERT_TRUE(!est_sent.valid);
    VP_ASSERT_EQ_INT(777777U, est_sent.timestamp_us);
    VP_ASSERT_NEAR(0.123, est_sent.roll_rad, TOL_EXACT);
    VP_ASSERT_EQ_INT(50000U, st.last_timestamp_us);

    /* 29. NULL pointers, zero-initialized uninitialized state, and reset edge cases */
    est_sent.valid = true;
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_mahony_update(NULL, &s_ok0, &est_sent));
    VP_ASSERT_TRUE(!est_sent.valid);
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_mahony_update(&st, NULL, &est_sent));
    VP_ASSERT_TRUE(!est_sent.valid);
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_mahony_update(&st, &s_ok0, NULL));

    vp_mahony_state_t st_zero;
    memset(&st_zero, 0, sizeof(st_zero));
    est_sent.valid = true;
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_mahony_update(&st_zero, &s_ok0, &est_sent));
    VP_ASSERT_TRUE(!est_sent.valid);

    /* Valid non-identity reset */
    vp_quat_t q_reset_r = axis_angle_q(1.0f, 0.0f, 0.0f, deg15);
    VP_ASSERT_EQ_INT(VP_OK, vp_mahony_reset(&st, &q_reset_r));
    VP_ASSERT_EQ_INT(VP_OK, vp_mahony_update(&st, &s_ok0, &est));
    VP_ASSERT_NEAR(deg15, est.roll_rad, TOL_EXACT);

    /* Invalid resets (zero / NaN) must preserve valid state */
    vp_quat_t q_deg_zero = { { 0.0f, 0.0f, 0.0f, 0.0f } };
    vp_quat_t q_deg_nan = { { NAN, 0.0f, 0.0f, 0.0f } };
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_mahony_reset(&st, &q_deg_zero));
    VP_ASSERT_EQ_INT(VP_ERR_NAN, vp_mahony_reset(&st, &q_deg_nan));
    VP_ASSERT_NEAR(q_reset_r.q[VP_QUAT_X], st.q_ned_from_body.q[VP_QUAT_X], TOL_EXACT);
    VP_ASSERT_EQ_INT(1000U, st.last_timestamp_us);

    VP_TEST_SUMMARY("test_mahony");
}
