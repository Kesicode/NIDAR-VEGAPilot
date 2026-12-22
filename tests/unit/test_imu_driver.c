#include "vp_test.h"
#include "vp_imu_driver.h"
#include "vp_imu_sim_driver.h"
#include "vp_imu.h"
#include <math.h>
#include <string.h>

#define TOL_EXACT 1e-6
#define TOL_CAL   1e-5

static vp_imu_config_t make_cond_cfg(void) {
    vp_imu_config_t cfg;
    cfg.max_sample_age_us = VP_IMU_PROVISIONAL_MAX_AGE_US;
    cfg.max_abs_accel_mps2 = 160.0f;
    cfg.max_abs_gyro_rad_s = 35.0f;
    return cfg;
}

static vp_status_t poll_and_condition(
    const vp_imu_driver_t *drv,
    vp_imu_state_t *cond,
    uint32_t now_us,
    vp_imu_sensor_si_sample_t *raw_out,
    vp_imu_conditioned_t *cond_out
) {
    vp_status_t res = vp_imu_driver_read_sample(drv, now_us, raw_out);
    if (res != VP_OK) {
        return res;
    }
    return vp_imu_process_sample(cond, raw_out, now_us, cond_out);
}

static vp_status_t mock_partial_read_fail(
    void *ctx,
    uint32_t now_us,
    vp_imu_sensor_si_sample_t *out
) {
    (void)ctx;
    (void)now_us;
    out->timestamp_us = 999999U;
    out->accel_sensor_mps2[0] = 77.0f;
    out->gyro_sensor_rad_s[0] = -88.0f;
    out->temp_c = 123.0f;
    out->valid = true;
    out->temp_valid = true;
    return VP_ERR_TIMEOUT;
}

static vp_status_t mock_partial_status_fail(
    const void *ctx,
    vp_imu_driver_status_t *out
) {
    (void)ctx;
    out->initialized = false;
    out->configured = false;
    out->healthy = false;
    out->actual_odr_hz = 999U;
    out->comm_error_count = 555U;
    out->recovery_count = 444U;
    out->last_error = VP_ERR_NAN;
    return VP_ERR_STATE;
}

int main(void) {
    vp_imu_sim_ctx_t sim_ctx;
    vp_imu_driver_t drv;
    vp_imu_driver_cfg_t drv_cfg = { 250U, 2000U };
    vp_imu_driver_status_t drv_st;
    vp_imu_sensor_si_sample_t raw_sample;
    memset(&raw_sample, 0, sizeof(raw_sample));

    /* A. Driver contract: NULL handle, NULL ops, missing callbacks, NULL ctx */
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_imu_driver_init(NULL));
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_imu_driver_configure(NULL, &drv_cfg));
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_imu_driver_read_sample(NULL, 1000U, &raw_sample));
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_imu_driver_get_status(NULL, &drv_st));
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_imu_driver_recover(NULL));

    vp_imu_driver_t bad_drv = { NULL, &sim_ctx };
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_imu_driver_init(&bad_drv));
    vp_imu_driver_ops_t empty_ops;
    memset(&empty_ops, 0, sizeof(empty_ops));
    bad_drv.ops = &empty_ops;
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_imu_driver_init(&bad_drv));
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_imu_driver_read_sample(&bad_drv, 1000U, &raw_sample));

    bad_drv.ops = &VP_IMU_SIM_DRIVER_OPS;
    bad_drv.ctx = NULL;
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_imu_driver_init(&bad_drv));
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_imu_driver_read_sample(&bad_drv, 1000U, &raw_sample));

    /* Read before init / before configure */
    memset(&sim_ctx, 0, sizeof(sim_ctx));
    VP_ASSERT_EQ_INT(VP_OK, vp_imu_sim_bind(&drv, &sim_ctx));
    VP_ASSERT_EQ_INT(VP_ERR_STATE, vp_imu_driver_read_sample(&drv, 1000U, &raw_sample));
    VP_ASSERT_TRUE(!raw_sample.valid);

    VP_ASSERT_EQ_INT(VP_OK, vp_imu_driver_init(&drv));
    VP_ASSERT_EQ_INT(VP_OK, vp_imu_driver_get_status(&drv, &drv_st));
    VP_ASSERT_TRUE(drv_st.initialized);
    VP_ASSERT_TRUE(!drv_st.configured);
    VP_ASSERT_EQ_INT(0U, drv_st.actual_odr_hz);
    VP_ASSERT_EQ_INT(VP_ERR_STATE, vp_imu_driver_read_sample(&drv, 1000U, &raw_sample));
    VP_ASSERT_TRUE(!raw_sample.valid);

    VP_ASSERT_EQ_INT(VP_OK, vp_imu_driver_configure(&drv, &drv_cfg));
    VP_ASSERT_EQ_INT(VP_OK, vp_imu_driver_get_status(&drv, &drv_st));
    VP_ASSERT_TRUE(drv_st.initialized);
    VP_ASSERT_TRUE(drv_st.configured);
    VP_ASSERT_TRUE(drv_st.healthy);
    VP_ASSERT_EQ_INT(250U, drv_st.actual_odr_hz);

    /* B. Normal acquisition: stationary level, timestamp lag, positive/negative rates */
    vp_imu_sim_set_timestamp_lag(&sim_ctx, 400U);
    VP_ASSERT_EQ_INT(VP_OK, vp_imu_driver_read_sample(&drv, 5000U, &raw_sample));
    VP_ASSERT_TRUE(raw_sample.valid);
    VP_ASSERT_EQ_INT(4600U, raw_sample.timestamp_us);
    VP_ASSERT_NEAR(0.0, raw_sample.accel_sensor_mps2[0], TOL_EXACT);
    VP_ASSERT_NEAR(0.0, raw_sample.accel_sensor_mps2[1], TOL_EXACT);
    VP_ASSERT_NEAR(-9.80665, raw_sample.accel_sensor_mps2[2], TOL_EXACT);

    const float g_pos[3] = { 1.2f, -0.8f, 0.4f };
    const float a_level[3] = { 0.0f, 0.0f, -9.80665f };
    vp_imu_sim_set_signal(&sim_ctx, a_level, g_pos, true);
    VP_ASSERT_EQ_INT(VP_OK, vp_imu_driver_read_sample(&drv, 9000U, &raw_sample));
    VP_ASSERT_NEAR(1.2, raw_sample.gyro_sensor_rad_s[0], TOL_EXACT);
    VP_ASSERT_NEAR(-0.8, raw_sample.gyro_sensor_rad_s[1], TOL_EXACT);
    VP_ASSERT_NEAR(0.4, raw_sample.gyro_sensor_rad_s[2], TOL_EXACT);

    const float g_neg[3] = { -1.5f, 0.6f, -0.9f };
    vp_imu_sim_set_signal(&sim_ctx, a_level, g_neg, true);
    VP_ASSERT_EQ_INT(VP_OK, vp_imu_driver_read_sample(&drv, 9500U, &raw_sample));
    VP_ASSERT_NEAR(-1.5, raw_sample.gyro_sensor_rad_s[0], TOL_EXACT);
    VP_ASSERT_NEAR(0.6, raw_sample.gyro_sensor_rad_s[1], TOL_EXACT);
    VP_ASSERT_NEAR(-0.9, raw_sample.gyro_sensor_rad_s[2], TOL_EXACT);

    /* C. Driver-to-conditioning pipeline: identity + non-identity mounting + bias cancellation */
    vp_imu_calib_t calib_id;
    vp_imu_config_t cond_cfg = make_cond_cfg();
    vp_imu_state_t cond;
    vp_imu_conditioned_t cond_out;
    memset(&cond_out, 0, sizeof(cond_out));

    VP_ASSERT_EQ_INT(VP_OK, vp_imu_calib_identity(&calib_id));
    VP_ASSERT_EQ_INT(VP_OK, vp_imu_init(&cond, &calib_id, &cond_cfg));
    vp_imu_sim_set_signal(&sim_ctx, a_level, g_pos, true);
    VP_ASSERT_EQ_INT(VP_OK, poll_and_condition(&drv, &cond, 10000U, &raw_sample, &cond_out));
    VP_ASSERT_TRUE(cond_out.sample.valid);
    VP_ASSERT_NEAR(-9.80665, cond_out.sample.accel_mps2[2], TOL_EXACT);
    VP_ASSERT_NEAR(1.2, cond_out.sample.gyro_rps[0], TOL_EXACT);

    /* Non-identity mounting (Rz(+90): body_x = -sensor_y, body_y = +sensor_x) + sensor bias */
    vp_imu_calib_t calib_rz;
    VP_ASSERT_EQ_INT(VP_OK, vp_imu_calib_identity(&calib_rz));
    calib_rz.sensor_to_body_dcm[0][0] =  0.0f;
    calib_rz.sensor_to_body_dcm[0][1] = -1.0f;
    calib_rz.sensor_to_body_dcm[1][0] =  1.0f;
    calib_rz.sensor_to_body_dcm[1][1] =  0.0f;
    calib_rz.accel_bias_sensor_mps2[0] = 0.35f;
    calib_rz.accel_bias_sensor_mps2[1] = -0.15f;
    calib_rz.gyro_bias_sensor_rad_s[0] = 0.04f;
    calib_rz.gyro_bias_sensor_rad_s[1] = -0.03f;
    VP_ASSERT_EQ_INT(VP_OK, vp_imu_init(&cond, &calib_rz, &cond_cfg));

    const float a_sens_true[3] = { 1.0f, -2.0f, -9.80665f };
    const float g_sens_true[3] = { 0.5f, -1.5f, 0.25f };
    vp_imu_sim_set_signal(&sim_ctx, a_sens_true, g_sens_true, true);
    vp_imu_sim_set_bias(&sim_ctx, calib_rz.accel_bias_sensor_mps2, calib_rz.gyro_bias_sensor_rad_s);
    VP_ASSERT_EQ_INT(VP_OK, poll_and_condition(&drv, &cond, 14000U, &raw_sample, &cond_out));
    VP_ASSERT_TRUE(cond_out.sample.valid);
    VP_ASSERT_NEAR(2.0, cond_out.sample.accel_mps2[0], TOL_CAL);
    VP_ASSERT_NEAR(1.0, cond_out.sample.accel_mps2[1], TOL_CAL);
    VP_ASSERT_NEAR(-9.80665, cond_out.sample.accel_mps2[2], TOL_CAL);
    VP_ASSERT_NEAR(1.5, cond_out.sample.gyro_rps[0], TOL_CAL);
    VP_ASSERT_NEAR(0.5, cond_out.sample.gyro_rps[1], TOL_CAL);
    VP_ASSERT_NEAR(0.25, cond_out.sample.gyro_rps[2], TOL_CAL);

    /* D. Failure injection: invalid, NaN, Inf, spikes, preserving conditioning & raw arrays */
    const uint32_t saved_ts = cond.last_timestamp_us;
    const uint32_t saved_seq = cond.seq;

    vp_imu_sim_set_signal(&sim_ctx, a_sens_true, g_sens_true, false);
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, poll_and_condition(&drv, &cond, 18000U, &raw_sample, &cond_out));
    VP_ASSERT_TRUE(!cond_out.sample.valid);

    const float a_nan[3] = { NAN, 0.0f, -9.8f };
    vp_imu_sim_set_signal(&sim_ctx, a_nan, g_sens_true, true);
    VP_ASSERT_EQ_INT(VP_ERR_NAN, poll_and_condition(&drv, &cond, 22000U, &raw_sample, &cond_out));
    VP_ASSERT_TRUE(!cond_out.sample.valid);

    const float g_inf[3] = { 0.0f, INFINITY, 0.0f };
    vp_imu_sim_set_signal(&sim_ctx, a_sens_true, g_inf, true);
    VP_ASSERT_EQ_INT(VP_ERR_NAN, poll_and_condition(&drv, &cond, 26000U, &raw_sample, &cond_out));
    VP_ASSERT_TRUE(!cond_out.sample.valid);

    const float a_spike[3] = { 250.0f, 0.0f, -9.8f };
    vp_imu_sim_set_signal(&sim_ctx, a_spike, g_sens_true, true);
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, poll_and_condition(&drv, &cond, 30000U, &raw_sample, &cond_out));
    VP_ASSERT_TRUE(!cond_out.sample.valid);

    VP_ASSERT_EQ_INT(saved_ts, cond.last_timestamp_us);
    VP_ASSERT_EQ_INT(saved_seq, cond.seq);

    /* E. Timestamp integration: valid progression, stale, duplicate, out-of-order, future, wrap */
    const float zero_bias[3] = { 0.0f, 0.0f, 0.0f };
    vp_imu_sim_set_bias(&sim_ctx, zero_bias, zero_bias);
    vp_imu_sim_set_signal(&sim_ctx, a_level, g_pos, true);
    VP_ASSERT_EQ_INT(VP_OK, vp_imu_init(&cond, &calib_id, &cond_cfg));

    vp_imu_sim_set_timestamp_override(&sim_ctx, 0xFFFFF000U);
    VP_ASSERT_EQ_INT(VP_OK, poll_and_condition(&drv, &cond, 0xFFFFF200U, &raw_sample, &cond_out));
    VP_ASSERT_TRUE(!cond_out.dt_valid);

    /* Wraparound */
    vp_imu_sim_set_timestamp_override(&sim_ctx, 0x00000388U);
    VP_ASSERT_EQ_INT(VP_OK, poll_and_condition(&drv, &cond, 0x00000400U, &raw_sample, &cond_out));
    VP_ASSERT_TRUE(cond_out.dt_valid);
    VP_ASSERT_EQ_INT(0x1388U, cond_out.dt_us);

    /* Duplicate */
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, poll_and_condition(&drv, &cond, 0x00000500U, &raw_sample, &cond_out));
    /* Out-of-order */
    vp_imu_sim_set_timestamp_override(&sim_ctx, 0x00000200U);
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, poll_and_condition(&drv, &cond, 0x00000500U, &raw_sample, &cond_out));
    /* Future */
    vp_imu_sim_set_timestamp_override(&sim_ctx, 0x00000900U);
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, poll_and_condition(&drv, &cond, 0x00000500U, &raw_sample, &cond_out));
    /* Stale */
    vp_imu_sim_set_timestamp_override(&sim_ctx, 0x00001000U);
    VP_ASSERT_EQ_INT(VP_ERR_TIMEOUT, poll_and_condition(&drv, &cond, 0x00001000U + 25000U, &raw_sample, &cond_out));

    /* F. Recovery: fail-next-N, persistent fault, explicit clearance, recovery counters */
    const float saved_raw_ax = raw_sample.accel_sensor_mps2[0];
    vp_imu_sim_set_timestamp_lag(&sim_ctx, 100U);
    vp_imu_sim_inject_fault(&sim_ctx, VP_IMU_SIM_FAULT_NEXT_N, 2U, VP_ERR_TIMEOUT, false);
    VP_ASSERT_EQ_INT(VP_ERR_TIMEOUT, vp_imu_driver_read_sample(&drv, 0x00002000U, &raw_sample));
    VP_ASSERT_TRUE(!raw_sample.valid);
    VP_ASSERT_NEAR(saved_raw_ax, raw_sample.accel_sensor_mps2[0], TOL_EXACT); /* raw array untouched */
    VP_ASSERT_EQ_INT(VP_ERR_TIMEOUT, vp_imu_driver_read_sample(&drv, 0x00003000U, &raw_sample));
    VP_ASSERT_EQ_INT(VP_OK, vp_imu_driver_read_sample(&drv, 0x00004000U, &raw_sample));
    VP_ASSERT_TRUE(raw_sample.valid);

    VP_ASSERT_EQ_INT(VP_OK, vp_imu_driver_get_status(&drv, &drv_st));
    VP_ASSERT_EQ_INT(2U, drv_st.comm_error_count);
    VP_ASSERT_TRUE(drv_st.healthy);

    /* Persistent fault cannot be erased by recover() unless explicitly allowed */
    vp_imu_sim_inject_fault(&sim_ctx, VP_IMU_SIM_FAULT_PERSISTENT, 0U, VP_ERR_STATE, false);
    VP_ASSERT_EQ_INT(VP_ERR_STATE, vp_imu_driver_read_sample(&drv, 0x00005000U, &raw_sample));
    VP_ASSERT_EQ_INT(VP_ERR_STATE, vp_imu_driver_recover(&drv));
    VP_ASSERT_EQ_INT(VP_ERR_STATE, vp_imu_driver_read_sample(&drv, 0x00006000U, &raw_sample));

    vp_imu_sim_clear_fault(&sim_ctx);
    VP_ASSERT_EQ_INT(VP_OK, vp_imu_driver_read_sample(&drv, 0x00007000U, &raw_sample));
    VP_ASSERT_TRUE(raw_sample.valid);

    /* Explicitly recoverable fault */
    vp_imu_sim_inject_fault(&sim_ctx, VP_IMU_SIM_FAULT_RECOVERABLE, 0U, VP_ERR_TIMEOUT, false);
    VP_ASSERT_EQ_INT(VP_ERR_TIMEOUT, vp_imu_driver_read_sample(&drv, 0x00008000U, &raw_sample));
    VP_ASSERT_EQ_INT(VP_OK, vp_imu_driver_recover(&drv));
    VP_ASSERT_EQ_INT(VP_OK, vp_imu_driver_get_status(&drv, &drv_st));
    VP_ASSERT_EQ_INT(1U, drv_st.recovery_count);
    VP_ASSERT_TRUE(drv_st.healthy);
    VP_ASSERT_EQ_INT(VP_OK, poll_and_condition(&drv, &cond, 0x00009000U, &raw_sample, &cond_out));
    VP_ASSERT_TRUE(cond_out.sample.valid);

    /* G. Output atomicity against partial-write mock callbacks */
    int mock_ctx_dummy = 0;
    const vp_imu_driver_ops_t mock_partial_ops = {
        NULL,
        NULL,
        mock_partial_read_fail,
        mock_partial_status_fail,
        NULL
    };
    vp_imu_driver_t mock_drv = { &mock_partial_ops, &mock_ctx_dummy };

    vp_imu_sensor_si_sample_t kept_sample = {
        12345U,
        { 1.1f, 2.2f, -9.8f },
        { 0.1f, -0.2f, 0.3f },
        true,
        24.5f,
        true
    };
    VP_ASSERT_EQ_INT(VP_ERR_TIMEOUT, vp_imu_driver_read_sample(&mock_drv, 20000U, &kept_sample));
    VP_ASSERT_TRUE(!kept_sample.valid);
    VP_ASSERT_TRUE(!kept_sample.temp_valid);
    VP_ASSERT_EQ_INT(12345U, kept_sample.timestamp_us);
    VP_ASSERT_NEAR(1.1, kept_sample.accel_sensor_mps2[0], TOL_EXACT);
    VP_ASSERT_NEAR(2.2, kept_sample.accel_sensor_mps2[1], TOL_EXACT);
    VP_ASSERT_NEAR(-9.8, kept_sample.accel_sensor_mps2[2], TOL_EXACT);
    VP_ASSERT_NEAR(0.1, kept_sample.gyro_sensor_rad_s[0], TOL_EXACT);
    VP_ASSERT_NEAR(-0.2, kept_sample.gyro_sensor_rad_s[1], TOL_EXACT);
    VP_ASSERT_NEAR(0.3, kept_sample.gyro_sensor_rad_s[2], TOL_EXACT);
    VP_ASSERT_NEAR(24.5, kept_sample.temp_c, TOL_EXACT);

    vp_imu_driver_status_t kept_st = {
        true, true, true, 250U, 3U, 1U, VP_OK
    };
    VP_ASSERT_EQ_INT(VP_ERR_STATE, vp_imu_driver_get_status(&mock_drv, &kept_st));
    VP_ASSERT_TRUE(kept_st.initialized);
    VP_ASSERT_TRUE(kept_st.configured);
    VP_ASSERT_TRUE(kept_st.healthy);
    VP_ASSERT_EQ_INT(250U, kept_st.actual_odr_hz);
    VP_ASSERT_EQ_INT(3U, kept_st.comm_error_count);
    VP_ASSERT_EQ_INT(1U, kept_st.recovery_count);
    VP_ASSERT_EQ_INT(VP_OK, kept_st.last_error);

    /* Missing callbacks and NULL output checks */
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_imu_driver_configure(&mock_drv, &drv_cfg));
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_imu_driver_recover(&mock_drv));
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_imu_driver_get_status(&drv, NULL));
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_imu_driver_read_sample(&drv, 1000U, NULL));
    vp_imu_driver_ops_t no_read_ops = VP_IMU_SIM_DRIVER_OPS;
    no_read_ops.read_sample = NULL;
    no_read_ops.get_status = NULL;
    vp_imu_driver_t no_read_drv = { &no_read_ops, &sim_ctx };
    kept_sample.valid = true;
    kept_sample.temp_valid = true;
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_imu_driver_read_sample(&no_read_drv, 1000U, &kept_sample));
    VP_ASSERT_TRUE(!kept_sample.valid);
    VP_ASSERT_TRUE(!kept_sample.temp_valid);
    VP_ASSERT_EQ_INT(12345U, kept_sample.timestamp_us);
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_imu_driver_get_status(&no_read_drv, &kept_st));
    VP_ASSERT_EQ_INT(250U, kept_st.actual_odr_hz);

    /* H. Configuration & lifecycle edge cases */
    vp_imu_sim_ctx_t cfg_ctx;
    vp_imu_driver_t cfg_drv;
    memset(&cfg_ctx, 0, sizeof(cfg_ctx));
    VP_ASSERT_EQ_INT(VP_OK, vp_imu_sim_bind(&cfg_drv, &cfg_ctx));
    /* Configure before init */
    VP_ASSERT_EQ_INT(VP_ERR_STATE, vp_imu_driver_configure(&cfg_drv, &drv_cfg));
    VP_ASSERT_EQ_INT(VP_OK, vp_imu_driver_init(&cfg_drv));
    /* NULL cfg */
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_imu_driver_configure(&cfg_drv, NULL));
    /* requested_odr_hz == 0 */
    vp_imu_driver_cfg_t bad_odr = { 0U, 2000U };
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_imu_driver_configure(&cfg_drv, &bad_odr));
    /* comm_timeout_us == 0 */
    vp_imu_driver_cfg_t bad_to = { 250U, 0U };
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_imu_driver_configure(&cfg_drv, &bad_to));
    VP_ASSERT_EQ_INT(VP_OK, vp_imu_driver_get_status(&cfg_drv, &drv_st));
    VP_ASSERT_TRUE(drv_st.initialized);
    VP_ASSERT_TRUE(!drv_st.configured);
    VP_ASSERT_EQ_INT(0U, drv_st.actual_odr_hz);

    /* I. Persistent recovery permission: false fails, true succeeds */
    VP_ASSERT_EQ_INT(VP_OK, vp_imu_driver_configure(&cfg_drv, &drv_cfg));
    vp_imu_sim_inject_fault(&cfg_ctx, VP_IMU_SIM_FAULT_PERSISTENT, 0U, VP_ERR_STATE, false);
    VP_ASSERT_EQ_INT(VP_ERR_STATE, vp_imu_driver_recover(&cfg_drv));
    VP_ASSERT_EQ_INT(VP_OK, vp_imu_driver_get_status(&cfg_drv, &drv_st));
    VP_ASSERT_EQ_INT(0U, drv_st.recovery_count);
    VP_ASSERT_TRUE(!drv_st.healthy);

    vp_imu_sim_inject_fault(&cfg_ctx, VP_IMU_SIM_FAULT_PERSISTENT, 0U, VP_ERR_STATE, true);
    VP_ASSERT_EQ_INT(VP_OK, vp_imu_driver_recover(&cfg_drv));
    VP_ASSERT_EQ_INT(VP_OK, vp_imu_driver_get_status(&cfg_drv, &drv_st));
    VP_ASSERT_EQ_INT(1U, drv_st.recovery_count);
    VP_ASSERT_TRUE(drv_st.healthy);
    VP_ASSERT_EQ_INT(VP_OK, vp_imu_driver_read_sample(&cfg_drv, 10000U, &raw_sample));
    VP_ASSERT_TRUE(raw_sample.valid);

    VP_TEST_SUMMARY("test_imu_driver");
}
