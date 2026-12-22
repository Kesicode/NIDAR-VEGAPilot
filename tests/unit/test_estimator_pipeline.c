#include "vp_test.h"
#include "vp_estimator_pipeline.h"
#include "vp_imu_sim_driver.h"
#include <math.h>
#include <string.h>

#define PIPE_PI_F 3.14159265358979323846f
#define TOL_EXACT 1e-6
#define TOL_RATE  1e-3
#define TOL_BIAS  5e-3
#define TOL_CONV  1e-2

static vp_quat_t axis_angle_q(float ax, float ay, float az, float angle_rad) {
    float h = 0.5f * angle_rad;
    float s = sinf(h);
    vp_quat_t q = { { cosf(h), ax * s, ay * s, az * s } };
    return q;
}

static void setup_sim_driver(
    vp_imu_sim_ctx_t *sim,
    vp_imu_driver_t *drv
) {
    vp_imu_driver_cfg_t drv_cfg = { 250U, 2000U };
    VP_ASSERT_EQ_INT(VP_OK, vp_imu_sim_bind(drv, sim));
    VP_ASSERT_EQ_INT(VP_OK, vp_imu_driver_init(drv));
    VP_ASSERT_EQ_INT(VP_OK, vp_imu_driver_configure(drv, &drv_cfg));
}

int main(void) {
    vp_imu_sim_ctx_t sim;
    vp_imu_driver_t drv;
    vp_estimator_pipeline_config_t cfg;
    vp_estimator_pipeline_t pipe;
    vp_attitude_estimate_t est;
    memset(&est, 0, sizeof(est));

    setup_sim_driver(&sim, &drv);

    /* 1. Successful initialization and invalid initial cached estimate */
    VP_ASSERT_EQ_INT(VP_OK, vp_estimator_pipeline_default_config(&cfg, &drv));
    VP_ASSERT_EQ_INT(VP_OK, vp_estimator_pipeline_init(&pipe, &cfg));
    VP_ASSERT_TRUE(pipe.initialized);
    VP_ASSERT_EQ_INT(VP_OK, vp_estimator_pipeline_get_latest(&pipe, &est));
    VP_ASSERT_TRUE(!est.valid);
    VP_ASSERT_TRUE(!est.heading_valid);
    VP_ASSERT_NEAR(1.0, est.q_ned_from_body.q[VP_QUAT_W], TOL_EXACT);

    /* 2. Failed initialization and failed reinitialization without corruption */
    vp_estimator_pipeline_t uninit_pipe;
    memset(&uninit_pipe, 0, sizeof(uninit_pipe));
    vp_estimator_pipeline_config_t bad_cfg = cfg;
    bad_cfg.imu_drv = NULL;
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_estimator_pipeline_init(&uninit_pipe, &bad_cfg));
    VP_ASSERT_TRUE(!uninit_pipe.initialized);

    bad_cfg = cfg;
    bad_cfg.mahony_cfg.kp = -1.0f;
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_estimator_pipeline_init(&pipe, &bad_cfg));
    VP_ASSERT_TRUE(pipe.initialized);
    VP_ASSERT_NEAR(2.0, pipe.mahony.cfg.kp, TOL_EXACT);

    /* 3. Stationary level operation at 250 Hz */
    uint32_t t_us = 4000U;
    for (int i = 0; i < 250; ++i) {
        VP_ASSERT_EQ_INT(VP_OK, vp_estimator_pipeline_step(&pipe, t_us, &est));
        VP_ASSERT_TRUE(est.valid);
        VP_ASSERT_TRUE(!est.heading_valid);
        t_us += 4000U;
    }
    VP_ASSERT_NEAR(0.0, est.roll_rad, TOL_EXACT);
    VP_ASSERT_NEAR(0.0, est.pitch_rad, TOL_EXACT);
    VP_ASSERT_NEAR(0.0, est.yaw_rad, TOL_EXACT);
    VP_ASSERT_EQ_INT(250U, pipe.stats.step_count);
    VP_ASSERT_EQ_INT(250U, pipe.stats.valid_count);

    /* 4. Positive and negative roll convergence (physically consistent tilted accel) */
    const float deg15 = 15.0f * (PIPE_PI_F / 180.0f);
    vp_quat_t q_roll_neg = axis_angle_q(1.0f, 0.0f, 0.0f, -deg15);
    VP_ASSERT_EQ_INT(VP_OK, vp_estimator_pipeline_default_config(&cfg, &drv));
    cfg.q_init = &q_roll_neg;
    VP_ASSERT_EQ_INT(VP_OK, vp_estimator_pipeline_init(&pipe, &cfg));
    const float a_roll_pos[3] = { 0.0f, -VP_MAHONY_GRAVITY_MPS2 * sinf(deg15), -VP_MAHONY_GRAVITY_MPS2 * cosf(deg15) };
    const float g_zero[3] = { 0.0f, 0.0f, 0.0f };
    vp_imu_sim_set_signal(&sim, a_roll_pos, g_zero, true);
    t_us = 4000U;
    for (int i = 0; i < 1000; ++i) {
        VP_ASSERT_EQ_INT(VP_OK, vp_estimator_pipeline_step(&pipe, t_us, &est));
        t_us += 4000U;
    }
    VP_ASSERT_NEAR(deg15, est.roll_rad, TOL_CONV);

    vp_quat_t q_roll_pos = axis_angle_q(1.0f, 0.0f, 0.0f, deg15);
    cfg.q_init = &q_roll_pos;
    VP_ASSERT_EQ_INT(VP_OK, vp_estimator_pipeline_init(&pipe, &cfg));
    const float a_roll_neg[3] = { 0.0f, VP_MAHONY_GRAVITY_MPS2 * sinf(deg15), -VP_MAHONY_GRAVITY_MPS2 * cosf(deg15) };
    vp_imu_sim_set_signal(&sim, a_roll_neg, g_zero, true);
    t_us = 4000U;
    for (int i = 0; i < 1000; ++i) {
        VP_ASSERT_EQ_INT(VP_OK, vp_estimator_pipeline_step(&pipe, t_us, &est));
        t_us += 4000U;
    }
    VP_ASSERT_NEAR(-deg15, est.roll_rad, TOL_CONV);

    /* 5. Positive and negative pitch convergence (physically consistent tilted accel) */
    vp_quat_t q_pitch_neg = axis_angle_q(0.0f, 1.0f, 0.0f, -deg15);
    cfg.q_init = &q_pitch_neg;
    VP_ASSERT_EQ_INT(VP_OK, vp_estimator_pipeline_init(&pipe, &cfg));
    const float a_pitch_pos[3] = { VP_MAHONY_GRAVITY_MPS2 * sinf(deg15), 0.0f, -VP_MAHONY_GRAVITY_MPS2 * cosf(deg15) };
    vp_imu_sim_set_signal(&sim, a_pitch_pos, g_zero, true);
    t_us = 4000U;
    for (int i = 0; i < 1000; ++i) {
        VP_ASSERT_EQ_INT(VP_OK, vp_estimator_pipeline_step(&pipe, t_us, &est));
        t_us += 4000U;
    }
    VP_ASSERT_NEAR(deg15, est.pitch_rad, TOL_CONV);

    vp_quat_t q_pitch_pos = axis_angle_q(0.0f, 1.0f, 0.0f, deg15);
    cfg.q_init = &q_pitch_pos;
    VP_ASSERT_EQ_INT(VP_OK, vp_estimator_pipeline_init(&pipe, &cfg));
    const float a_pitch_neg[3] = { -VP_MAHONY_GRAVITY_MPS2 * sinf(deg15), 0.0f, -VP_MAHONY_GRAVITY_MPS2 * cosf(deg15) };
    vp_imu_sim_set_signal(&sim, a_pitch_neg, g_zero, true);
    t_us = 4000U;
    for (int i = 0; i < 1000; ++i) {
        VP_ASSERT_EQ_INT(VP_OK, vp_estimator_pipeline_step(&pipe, t_us, &est));
        t_us += 4000U;
    }
    VP_ASSERT_NEAR(-deg15, est.pitch_rad, TOL_CONV);

    /* 6 & 7. Relative positive and negative yaw integration with heading_valid == false */
    cfg.q_init = NULL;
    VP_ASSERT_EQ_INT(VP_OK, vp_estimator_pipeline_init(&pipe, &cfg));
    const float a_level[3] = { 0.0f, 0.0f, -VP_MAHONY_GRAVITY_MPS2 };
    const float g_yaw_pos[3] = { 0.0f, 0.0f, 1.0f };
    vp_imu_sim_set_signal(&sim, a_level, g_yaw_pos, true);
    t_us = 4000U;
    for (int i = 0; i <= 250; ++i) {
        VP_ASSERT_EQ_INT(VP_OK, vp_estimator_pipeline_step(&pipe, t_us, &est));
        VP_ASSERT_TRUE(!est.heading_valid);
        t_us += 4000U;
    }
    VP_ASSERT_NEAR(1.0, est.yaw_rad, TOL_RATE);
    VP_ASSERT_NEAR(1.0, est.rate_rad_s[2], TOL_EXACT);

    VP_ASSERT_EQ_INT(VP_OK, vp_estimator_pipeline_init(&pipe, &cfg));
    const float g_yaw_neg[3] = { 0.0f, 0.0f, -0.75f };
    vp_imu_sim_set_signal(&sim, a_level, g_yaw_neg, true);
    t_us = 4000U;
    for (int i = 0; i <= 250; ++i) {
        VP_ASSERT_EQ_INT(VP_OK, vp_estimator_pipeline_step(&pipe, t_us, &est));
        VP_ASSERT_TRUE(!est.heading_valid);
        t_us += 4000U;
    }
    VP_ASSERT_NEAR(-0.75, est.yaw_rad, TOL_RATE);

    /* 8 & 9. Sensor-to-body mounting rotation (Rz(+90)) and conditioning bias cancellation */
    VP_ASSERT_EQ_INT(VP_OK, vp_estimator_pipeline_default_config(&cfg, &drv));
    cfg.imu_calib.sensor_to_body_dcm[0][0] =  0.0f;
    cfg.imu_calib.sensor_to_body_dcm[0][1] = -1.0f;
    cfg.imu_calib.sensor_to_body_dcm[1][0] =  1.0f;
    cfg.imu_calib.sensor_to_body_dcm[1][1] =  0.0f;
    cfg.imu_calib.accel_bias_sensor_mps2[0] = 0.25f;
    cfg.imu_calib.gyro_bias_sensor_rad_s[1] = -0.05f;
    VP_ASSERT_EQ_INT(VP_OK, vp_estimator_pipeline_init(&pipe, &cfg));
    const float a_bias_s[3] = { 0.25f, 0.0f, -VP_MAHONY_GRAVITY_MPS2 };
    const float g_bias_s[3] = { 0.0f, -0.05f, 0.5f };
    vp_imu_sim_set_signal(&sim, a_bias_s, g_bias_s, true);
    t_us = 4000U;
    for (int i = 0; i <= 250; ++i) {
        VP_ASSERT_EQ_INT(VP_OK, vp_estimator_pipeline_step(&pipe, t_us, &est));
        t_us += 4000U;
    }
    VP_ASSERT_NEAR(0.0, est.rate_rad_s[0], TOL_EXACT);
    VP_ASSERT_NEAR(0.0, est.rate_rad_s[1], TOL_EXACT);
    VP_ASSERT_NEAR(0.5, est.rate_rad_s[2], TOL_EXACT);
    VP_ASSERT_NEAR(0.5, est.yaw_rad, TOL_RATE);

    /* 10. Mahony roll/pitch gyro-bias convergence (6-axis: roll/pitch observable, yaw not) */
    VP_ASSERT_EQ_INT(VP_OK, vp_estimator_pipeline_default_config(&cfg, &drv));
    cfg.mahony_cfg.ki = 0.5f;
    VP_ASSERT_EQ_INT(VP_OK, vp_estimator_pipeline_init(&pipe, &cfg));
    const float g_drift[3] = { 0.04f, -0.03f, 0.0f };
    vp_imu_sim_set_signal(&sim, a_level, g_drift, true);
    t_us = 4000U;
    for (int i = 0; i < 4000; ++i) {
        VP_ASSERT_EQ_INT(VP_OK, vp_estimator_pipeline_step(&pipe, t_us, &est));
        t_us += 4000U;
    }
    VP_ASSERT_NEAR(0.04, pipe.mahony.gyro_bias_rad_s.x, TOL_BIAS);
    VP_ASSERT_NEAR(-0.03, pipe.mahony.gyro_bias_rad_s.y, TOL_BIAS);
    VP_ASSERT_NEAR(0.0, est.rate_rad_s[0], TOL_BIAS);
    VP_ASSERT_NEAR(0.0, est.rate_rad_s[1], TOL_BIAS);

    /* 11. Deterministic zero-mean sensor noise stays bounded and unit-normalized */
    VP_ASSERT_EQ_INT(VP_OK, vp_estimator_pipeline_default_config(&cfg, &drv));
    VP_ASSERT_EQ_INT(VP_OK, vp_estimator_pipeline_init(&pipe, &cfg));
    t_us = 4000U;
    for (int i = 0; i < 400; ++i) {
        float sign = ((i % 2) == 0) ? 1.0f : -1.0f;
        float a_noisy[3] = { 0.15f * sign, -0.10f * sign, -VP_MAHONY_GRAVITY_MPS2 + 0.2f * sign };
        float g_noisy[3] = { 0.02f * sign, -0.02f * sign, 0.0f };
        vp_imu_sim_set_signal(&sim, a_noisy, g_noisy, true);
        VP_ASSERT_EQ_INT(VP_OK, vp_estimator_pipeline_step(&pipe, t_us, &est));
        VP_ASSERT_TRUE(est.valid);
        t_us += 4000U;
    }
    VP_ASSERT_TRUE(fabsf(est.roll_rad) < 0.02f && fabsf(est.pitch_rad) < 0.02f);

    /* 12. Accelerometer magnitude gating (physically consistent accel spike + roll rate) */
    VP_ASSERT_EQ_INT(VP_OK, vp_estimator_pipeline_init(&pipe, &cfg));
    vp_imu_sim_set_signal(&sim, a_level, g_zero, true);
    VP_ASSERT_EQ_INT(VP_OK, vp_estimator_pipeline_step(&pipe, 4000U, &est));
    const float a_gate[3] = { 25.0f, 0.0f, -VP_MAHONY_GRAVITY_MPS2 };
    const float g_roll_rate[3] = { 1.0f, 0.0f, 0.0f };
    vp_imu_sim_set_signal(&sim, a_gate, g_roll_rate, true);
    for (int i = 0; i < 25; ++i) {
        VP_ASSERT_EQ_INT(VP_OK, vp_estimator_pipeline_step(&pipe, 8000U + (uint32_t)i * 4000U, &est));
    }
    VP_ASSERT_EQ_INT(25U, pipe.mahony.health.accel_gated_count);
    VP_ASSERT_NEAR(0.1, est.roll_rad, TOL_RATE);
    VP_ASSERT_NEAR(0.0, pipe.mahony.gyro_bias_rad_s.x, TOL_EXACT);

    /* 13, 14, 15, 19. Invalid/NaN/Inf, driver failures, timestamp faults, cached invalidation */
    VP_ASSERT_EQ_INT(VP_OK, vp_estimator_pipeline_init(&pipe, &cfg));
    vp_imu_sim_set_signal(&sim, a_level, g_yaw_pos, true);
    VP_ASSERT_EQ_INT(VP_OK, vp_estimator_pipeline_step(&pipe, 4000U, &est));
    VP_ASSERT_EQ_INT(VP_OK, vp_estimator_pipeline_step(&pipe, 8000U, &est));
    const float saved_yaw = est.yaw_rad;

    /* Driver failure invalidates both est and cached latest_est */
    vp_imu_sim_inject_fault(&sim, VP_IMU_SIM_FAULT_NEXT_N, 1U, VP_ERR_TIMEOUT, false);
    VP_ASSERT_EQ_INT(VP_ERR_TIMEOUT, vp_estimator_pipeline_step(&pipe, 12000U, &est));
    VP_ASSERT_TRUE(!est.valid && !est.heading_valid);
    VP_ASSERT_NEAR(saved_yaw, est.yaw_rad, TOL_EXACT);
    vp_attitude_estimate_t cached;
    VP_ASSERT_EQ_INT(VP_OK, vp_estimator_pipeline_get_latest(&pipe, &cached));
    VP_ASSERT_TRUE(!cached.valid && !cached.heading_valid);
    VP_ASSERT_EQ_INT(1U, pipe.stats.driver_error_count);

    /* Conditioning failure: NaN, invalid flag, duplicate/backwards/future timestamps */
    const float a_nan[3] = { NAN, 0.0f, -9.8f };
    vp_imu_sim_set_signal(&sim, a_nan, g_zero, true);
    VP_ASSERT_EQ_INT(VP_ERR_NAN, vp_estimator_pipeline_step(&pipe, 16000U, &est));
    VP_ASSERT_TRUE(!est.valid);
    VP_ASSERT_EQ_INT(VP_OK, vp_estimator_pipeline_get_latest(&pipe, &cached));
    VP_ASSERT_TRUE(!cached.valid);

    vp_imu_sim_set_signal(&sim, a_level, g_zero, false);
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_estimator_pipeline_step(&pipe, 20000U, &est));
    VP_ASSERT_TRUE(!est.valid);

    vp_imu_sim_set_signal(&sim, a_level, g_zero, true);
    vp_imu_sim_set_timestamp_override(&sim, 8000U); /* duplicate */
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_estimator_pipeline_step(&pipe, 24000U, &est));
    vp_imu_sim_set_timestamp_override(&sim, 4000U); /* backwards */
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_estimator_pipeline_step(&pipe, 24000U, &est));
    vp_imu_sim_set_timestamp_override(&sim, 30000U); /* future relative to 24000 */
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_estimator_pipeline_step(&pipe, 24000U, &est));
    VP_ASSERT_EQ_INT(5U, pipe.stats.conditioning_error_count);

    /* 16. Exact 20,000 us and 20,001 us sample-age limits */
    VP_ASSERT_EQ_INT(VP_OK, vp_estimator_pipeline_init(&pipe, &cfg));
    vp_imu_sim_set_timestamp_override(&sim, 10000U);
    VP_ASSERT_EQ_INT(VP_OK, vp_estimator_pipeline_step(&pipe, 30000U, &est)); /* age = 20000 */
    VP_ASSERT_TRUE(est.valid);
    vp_imu_sim_set_timestamp_override(&sim, 14000U);
    VP_ASSERT_EQ_INT(VP_ERR_TIMEOUT, vp_estimator_pipeline_step(&pipe, 34001U, &est)); /* age = 20001 */
    VP_ASSERT_TRUE(!est.valid);
    VP_ASSERT_EQ_INT(1U, pipe.stats.conditioning_error_count);

    /* 17 & 18. Exact 20,000 us and 20,001 us Mahony dt limits + long-gap re-anchoring & recovery */
    VP_ASSERT_EQ_INT(VP_OK, vp_estimator_pipeline_init(&pipe, &cfg));
    vp_imu_sim_set_timestamp_lag(&sim, 0U);
    VP_ASSERT_EQ_INT(VP_OK, vp_estimator_pipeline_step(&pipe, 10000U, &est));
    VP_ASSERT_EQ_INT(VP_OK, vp_estimator_pipeline_step(&pipe, 30000U, &est)); /* dt = 20000 us */
    VP_ASSERT_TRUE(est.valid);
    VP_ASSERT_EQ_INT(VP_ERR_TIMEOUT, vp_estimator_pipeline_step(&pipe, 50001U, &est)); /* dt = 20001 us */
    VP_ASSERT_TRUE(!est.valid);
    VP_ASSERT_EQ_INT(1U, pipe.stats.mahony_error_count);
    VP_ASSERT_EQ_INT(50001U, pipe.mahony.last_timestamp_us);
    VP_ASSERT_EQ_INT(VP_OK, vp_estimator_pipeline_get_latest(&pipe, &cached));
    VP_ASSERT_TRUE(!cached.valid);

    /* Next valid sample recovers */
    VP_ASSERT_EQ_INT(VP_OK, vp_estimator_pipeline_step(&pipe, 54001U, &est));
    VP_ASSERT_TRUE(est.valid);
    VP_ASSERT_EQ_INT(1U, pipe.mahony.health.recovery_count);

    /* 20 & 21. Explicit driver recovery, pipeline reset, and stats reset */
    vp_imu_sim_inject_fault(&sim, VP_IMU_SIM_FAULT_RECOVERABLE, 0U, VP_ERR_TIMEOUT, false);
    VP_ASSERT_EQ_INT(VP_ERR_TIMEOUT, vp_estimator_pipeline_step(&pipe, 58001U, &est));
    VP_ASSERT_TRUE(!est.valid);

    /* Pipeline reset preserves stats and does NOT recover driver */
    VP_ASSERT_EQ_INT(VP_OK, vp_estimator_pipeline_reset(&pipe, NULL));
    VP_ASSERT_EQ_INT(1U, pipe.stats.driver_error_count);
    VP_ASSERT_EQ_INT(0U, pipe.imu_cond.health.accepted_count);
    VP_ASSERT_EQ_INT(0U, pipe.mahony.health.update_count);
    VP_ASSERT_EQ_INT(VP_ERR_TIMEOUT, vp_estimator_pipeline_step(&pipe, 62001U, &est));

    VP_ASSERT_EQ_INT(VP_OK, vp_estimator_pipeline_recover_driver(&pipe));
    VP_ASSERT_EQ_INT(VP_OK, vp_estimator_pipeline_step(&pipe, 66001U, &est));
    VP_ASSERT_TRUE(est.valid);

    VP_ASSERT_EQ_INT(VP_OK, vp_estimator_pipeline_reset_stats(&pipe));
    VP_ASSERT_EQ_INT(0U, pipe.stats.step_count);
    VP_ASSERT_EQ_INT(0U, pipe.stats.valid_count);
    VP_ASSERT_EQ_INT(0U, pipe.stats.driver_error_count);

    VP_TEST_SUMMARY("test_estimator_pipeline");
}
