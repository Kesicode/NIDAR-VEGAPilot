#include "vp_test.h"
#include "vp_imu.h"
#include <math.h>
#include <string.h>

#define TOL_EXACT 1e-6
#define TOL_CAL   1e-5

static vp_imu_config_t make_default_cfg(void) {
    vp_imu_config_t cfg;
    cfg.max_sample_age_us = VP_IMU_PROVISIONAL_MAX_AGE_US;
    cfg.max_abs_accel_mps2 = 160.0f;
    cfg.max_abs_gyro_rad_s = 35.0f;
    return cfg;
}

static vp_imu_sensor_si_sample_t make_sample(
    uint32_t ts_us,
    float ax, float ay, float az,
    float gx, float gy, float gz
) {
    vp_imu_sensor_si_sample_t s;
    memset(&s, 0, sizeof(s));
    s.timestamp_us = ts_us;
    s.accel_sensor_mps2[0] = ax;
    s.accel_sensor_mps2[1] = ay;
    s.accel_sensor_mps2[2] = az;
    s.gyro_sensor_rad_s[0] = gx;
    s.gyro_sensor_rad_s[1] = gy;
    s.gyro_sensor_rad_s[2] = gz;
    s.valid = true;
    return s;
}

int main(void) {
    vp_imu_calib_t calib;
    vp_imu_config_t cfg = make_default_cfg();
    vp_imu_state_t st;
    vp_imu_conditioned_t out;
    memset(&out, 0, sizeof(out));

    /* 1 & 8. Identity mounting and stationary level FRD accel = [0, 0, -9.80665] */
    VP_ASSERT_EQ_INT(VP_OK, vp_imu_calib_identity(&calib));
    VP_ASSERT_EQ_INT(VP_OK, vp_imu_init(&st, &calib, &cfg));
    vp_imu_sensor_si_sample_t s_level = make_sample(1000U, 0.0f, 0.0f, -9.80665f, 0.1f, -0.2f, 0.3f);
    VP_ASSERT_EQ_INT(VP_OK, vp_imu_process_sample(&st, &s_level, 1500U, &out));
    VP_ASSERT_TRUE(out.sample.valid);
    VP_ASSERT_NEAR(0.0, out.sample.accel_mps2[0], TOL_EXACT);
    VP_ASSERT_NEAR(0.0, out.sample.accel_mps2[1], TOL_EXACT);
    VP_ASSERT_NEAR(-9.80665, out.sample.accel_mps2[2], TOL_EXACT);
    VP_ASSERT_NEAR(0.1, out.sample.gyro_rps[0], TOL_EXACT);
    VP_ASSERT_NEAR(-0.2, out.sample.gyro_rps[1], TOL_EXACT);
    VP_ASSERT_NEAR(0.3, out.sample.gyro_rps[2], TOL_EXACT);
    VP_ASSERT_EQ_INT(1U, out.seq);
    VP_ASSERT_TRUE(!out.dt_valid);

    /* 2 & 9. Axis permutation and sign changes: sensor FLU -> body FRD
     * body X = +sensor X, body Y = -sensor Y, body Z = -sensor Z (det = +1) */
    vp_imu_calib_t calib_flu;
    VP_ASSERT_EQ_INT(VP_OK, vp_imu_calib_identity(&calib_flu));
    calib_flu.sensor_to_body_dcm[0][0] =  1.0f;
    calib_flu.sensor_to_body_dcm[1][1] = -1.0f;
    calib_flu.sensor_to_body_dcm[2][2] = -1.0f;
    VP_ASSERT_EQ_INT(VP_OK, vp_imu_init(&st, &calib_flu, &cfg));
    vp_imu_sensor_si_sample_t s_flu = make_sample(2000U, 1.5f, -2.5f, 9.80665f, -0.4f, 0.5f, -0.6f);
    VP_ASSERT_EQ_INT(VP_OK, vp_imu_process_sample(&st, &s_flu, 2100U, &out));
    VP_ASSERT_NEAR(1.5, out.sample.accel_mps2[0], TOL_EXACT);
    VP_ASSERT_NEAR(2.5, out.sample.accel_mps2[1], TOL_EXACT);
    VP_ASSERT_NEAR(-9.80665, out.sample.accel_mps2[2], TOL_EXACT);
    VP_ASSERT_NEAR(-0.4, out.sample.gyro_rps[0], TOL_EXACT);
    VP_ASSERT_NEAR(-0.5, out.sample.gyro_rps[1], TOL_EXACT);
    VP_ASSERT_NEAR(0.6, out.sample.gyro_rps[2], TOL_EXACT);

    /* 3. Non-identity mounting DCM (90 deg rotation about +Z: body_x = -sensor_y, body_y = +sensor_x) */
    vp_imu_calib_t calib_rz;
    VP_ASSERT_EQ_INT(VP_OK, vp_imu_calib_identity(&calib_rz));
    calib_rz.sensor_to_body_dcm[0][0] =  0.0f;
    calib_rz.sensor_to_body_dcm[0][1] = -1.0f;
    calib_rz.sensor_to_body_dcm[1][0] =  1.0f;
    calib_rz.sensor_to_body_dcm[1][1] =  0.0f;
    calib_rz.sensor_to_body_dcm[2][2] =  1.0f;
    VP_ASSERT_EQ_INT(VP_OK, vp_imu_init(&st, &calib_rz, &cfg));
    vp_imu_sensor_si_sample_t s_rz = make_sample(1000U, 2.0f, -3.0f, -9.80665f, 0.2f, 0.4f, -0.1f);
    VP_ASSERT_EQ_INT(VP_OK, vp_imu_process_sample(&st, &s_rz, 1200U, &out));
    VP_ASSERT_NEAR(3.0, out.sample.accel_mps2[0], TOL_EXACT);
    VP_ASSERT_NEAR(2.0, out.sample.accel_mps2[1], TOL_EXACT);
    VP_ASSERT_NEAR(-9.80665, out.sample.accel_mps2[2], TOL_EXACT);
    VP_ASSERT_NEAR(-0.4, out.sample.gyro_rps[0], TOL_EXACT);
    VP_ASSERT_NEAR(0.2, out.sample.gyro_rps[1], TOL_EXACT);
    VP_ASSERT_NEAR(-0.1, out.sample.gyro_rps[2], TOL_EXACT);

    /* 4, 5, 6, 7. Combined accel bias, accel scale, gyro bias, and mounting DCM */
    vp_imu_calib_t calib_comb = calib_rz;
    calib_comb.accel_bias_sensor_mps2[0] =  0.5f;
    calib_comb.accel_bias_sensor_mps2[1] = -0.25f;
    calib_comb.accel_bias_sensor_mps2[2] =  0.1f;
    calib_comb.accel_scale[0] = 1.02f;
    calib_comb.accel_scale[1] = 0.98f;
    calib_comb.accel_scale[2] = 1.01f;
    calib_comb.gyro_bias_sensor_rad_s[0] =  0.05f;
    calib_comb.gyro_bias_sensor_rad_s[1] = -0.02f;
    calib_comb.gyro_bias_sensor_rad_s[2] =  0.01f;
    VP_ASSERT_EQ_INT(VP_OK, vp_imu_init(&st, &calib_comb, &cfg));
    /* accel_cal_sensor = [(2.5-0.5)*1.02, (-1.25+0.25)*0.98, (-9.7-0.1)*1.01]
     *                  = [2.04, -0.98, -9.898]
     * accel_body = Rz(+90)*accel_cal_sensor = [+0.98, +2.04, -9.898]
     * gyro_cal_sensor = [0.25-0.05, 0.38+0.02, -0.09-0.01] = [0.20, 0.40, -0.10]
     * gyro_body = [-0.40, 0.20, -0.10] */
    vp_imu_sensor_si_sample_t s_comb = make_sample(5000U, 2.5f, -1.25f, -9.7f, 0.25f, 0.38f, -0.09f);
    s_comb.temp_c = 28.5f;
    s_comb.temp_valid = true;
    VP_ASSERT_EQ_INT(VP_OK, vp_imu_process_sample(&st, &s_comb, 5500U, &out));
    VP_ASSERT_TRUE(out.sample.valid);
    VP_ASSERT_TRUE(out.temp_valid);
    VP_ASSERT_NEAR(28.5, out.temp_c, TOL_EXACT);
    VP_ASSERT_NEAR(0.98, out.sample.accel_mps2[0], TOL_CAL);
    VP_ASSERT_NEAR(2.04, out.sample.accel_mps2[1], TOL_CAL);
    VP_ASSERT_NEAR(-9.898, out.sample.accel_mps2[2], TOL_CAL);
    VP_ASSERT_NEAR(-0.40, out.sample.gyro_rps[0], TOL_CAL);
    VP_ASSERT_NEAR(0.20, out.sample.gyro_rps[1], TOL_CAL);
    VP_ASSERT_NEAR(-0.10, out.sample.gyro_rps[2], TOL_CAL);

    /* 10. Valid timestamp progression */
    vp_imu_sensor_si_sample_t s_next = make_sample(9000U, 0.5f, -0.25f, 0.1f, 0.05f, -0.02f, 0.01f);
    VP_ASSERT_EQ_INT(VP_OK, vp_imu_process_sample(&st, &s_next, 9500U, &out));
    VP_ASSERT_TRUE(out.dt_valid);
    VP_ASSERT_EQ_INT(4000U, out.dt_us);
    VP_ASSERT_EQ_INT(2U, out.seq);

    /* 11. uint32_t timestamp wraparound */
    VP_ASSERT_EQ_INT(VP_OK, vp_imu_init(&st, &calib, &cfg));
    vp_imu_sensor_si_sample_t s_pre_wrap = make_sample(0xFFFFF000U, 0.0f, 0.0f, -9.80665f, 0.0f, 0.0f, 0.0f);
    VP_ASSERT_EQ_INT(VP_OK, vp_imu_process_sample(&st, &s_pre_wrap, 0xFFFFF200U, &out));
    vp_imu_sensor_si_sample_t s_post_wrap = make_sample(0x00000388U, 0.0f, 0.0f, -9.80665f, 0.0f, 0.0f, 0.0f);
    VP_ASSERT_EQ_INT(VP_OK, vp_imu_process_sample(&st, &s_post_wrap, 0x00000400U, &out));
    VP_ASSERT_TRUE(out.sample.valid);
    VP_ASSERT_TRUE(out.dt_valid);
    VP_ASSERT_EQ_INT(0x1388U, out.dt_us); /* 5000 us across 32-bit wrap */

    /* 12, 13, 18, 19, 20. Duplicate, out-of-order, future, stale, invalid, physical-limit, state preservation */
    vp_imu_sensor_si_sample_t s_saved_check = make_sample(0x00001000U, 1.0f, 2.0f, -9.0f, 0.1f, 0.2f, 0.3f);
    VP_ASSERT_EQ_INT(VP_OK, vp_imu_process_sample(&st, &s_saved_check, 0x00001100U, &out));
    const uint32_t saved_ts = st.last_timestamp_us;
    const uint32_t saved_seq = st.seq;
    const float saved_ax = out.sample.accel_mps2[0];
    const float saved_gx = out.sample.gyro_rps[0];

    /* Duplicate timestamp */
    vp_imu_sensor_si_sample_t s_dup = make_sample(0x00001000U, 9.0f, 9.0f, 9.0f, 9.0f, 9.0f, 9.0f);
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_imu_process_sample(&st, &s_dup, 0x00001200U, &out));
    VP_ASSERT_TRUE(!out.sample.valid);
    VP_ASSERT_NEAR(saved_ax, out.sample.accel_mps2[0], TOL_EXACT);
    VP_ASSERT_NEAR(saved_gx, out.sample.gyro_rps[0], TOL_EXACT);

    /* Out-of-order (older than last committed) */
    vp_imu_sensor_si_sample_t s_ooo = make_sample(0x00000F00U, 9.0f, 9.0f, 9.0f, 9.0f, 9.0f, 9.0f);
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_imu_process_sample(&st, &s_ooo, 0x00001200U, &out));
    VP_ASSERT_TRUE(!out.sample.valid);

    /* Future timestamp */
    vp_imu_sensor_si_sample_t s_future = make_sample(0x00002000U, 0.0f, 0.0f, -9.8f, 0.0f, 0.0f, 0.0f);
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_imu_process_sample(&st, &s_future, 0x00001500U, &out));
    VP_ASSERT_TRUE(!out.sample.valid);

    /* Ambiguous delta >= 2^31 us */
    vp_imu_sensor_si_sample_t s_ambig = make_sample(0x00001000U, 0.0f, 0.0f, -9.8f, 0.0f, 0.0f, 0.0f);
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_imu_process_sample(&st, &s_ambig, 0x80001000U, &out));
    VP_ASSERT_TRUE(!out.sample.valid);

    /* Stale sample (> 20000 us) */
    vp_imu_sensor_si_sample_t s_stale = make_sample(0x00001100U, 0.0f, 0.0f, -9.8f, 0.0f, 0.0f, 0.0f);
    VP_ASSERT_EQ_INT(VP_ERR_TIMEOUT, vp_imu_process_sample(&st, &s_stale, 0x00001100U + 25000U, &out));
    VP_ASSERT_TRUE(!out.sample.valid);

    /* 14. NaN and Inf rejection */
    vp_imu_sensor_si_sample_t s_nan = make_sample(0x00001200U, NAN, 0.0f, -9.8f, 0.0f, 0.0f, 0.0f);
    VP_ASSERT_EQ_INT(VP_ERR_NAN, vp_imu_process_sample(&st, &s_nan, 0x00001250U, &out));
    VP_ASSERT_TRUE(!out.sample.valid);
    vp_imu_sensor_si_sample_t s_inf = make_sample(0x00001200U, 0.0f, 0.0f, -9.8f, 0.0f, INFINITY, 0.0f);
    VP_ASSERT_EQ_INT(VP_ERR_NAN, vp_imu_process_sample(&st, &s_inf, 0x00001250U, &out));
    VP_ASSERT_TRUE(!out.sample.valid);
    vp_imu_sensor_si_sample_t s_temp_nan = make_sample(0x00001200U, 0.0f, 0.0f, -9.8f, 0.0f, 0.0f, 0.0f);
    s_temp_nan.temp_c = NAN;
    s_temp_nan.temp_valid = true;
    VP_ASSERT_EQ_INT(VP_ERR_NAN, vp_imu_process_sample(&st, &s_temp_nan, 0x00001250U, &out));
    VP_ASSERT_TRUE(!out.sample.valid);

    /* 15. Invalid input sample flag and NULL pointers */
    vp_imu_sensor_si_sample_t s_inv = make_sample(0x00001200U, 0.0f, 0.0f, -9.8f, 0.0f, 0.0f, 0.0f);
    s_inv.valid = false;
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_imu_process_sample(&st, &s_inv, 0x00001250U, &out));
    VP_ASSERT_TRUE(!out.sample.valid);
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_imu_process_sample(&st, NULL, 0x00001250U, &out));
    VP_ASSERT_TRUE(!out.sample.valid);
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_imu_process_sample(NULL, &s_next, 0x00001250U, &out));

    /* 16. Physical-limit violation */
    vp_imu_sensor_si_sample_t s_over_a = make_sample(0x00001200U, 165.0f, 0.0f, -9.8f, 0.0f, 0.0f, 0.0f);
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_imu_process_sample(&st, &s_over_a, 0x00001250U, &out));
    VP_ASSERT_TRUE(!out.sample.valid);
    vp_imu_sensor_si_sample_t s_over_g = make_sample(0x00001200U, 0.0f, 0.0f, -9.8f, 0.0f, 0.0f, 40.0f);
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_imu_process_sample(&st, &s_over_g, 0x00001250U, &out));
    VP_ASSERT_TRUE(!out.sample.valid);

    /* Confirm state preserved & health counters exact */
    VP_ASSERT_EQ_INT(saved_ts, st.last_timestamp_us);
    VP_ASSERT_EQ_INT(saved_seq, st.seq);
    VP_ASSERT_EQ_INT(3U, st.health.accepted_count);
    VP_ASSERT_EQ_INT(4U, st.health.timestamp_order_error_count);
    VP_ASSERT_EQ_INT(1U, st.health.stale_count);
    VP_ASSERT_EQ_INT(7U, st.health.invalid_count);
    VP_ASSERT_EQ_INT(0U, st.health.calib_error_count);

    /* 17. Invalid DCM (reflection det=-1, non-orthonormal) and invalid scale rejection */
    vp_imu_calib_t bad_refl;
    VP_ASSERT_EQ_INT(VP_OK, vp_imu_calib_identity(&bad_refl));
    bad_refl.sensor_to_body_dcm[2][2] = -1.0f; /* det = -1 */
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_imu_validate_calib(&bad_refl));

    vp_imu_calib_t bad_ortho;
    VP_ASSERT_EQ_INT(VP_OK, vp_imu_calib_identity(&bad_ortho));
    bad_ortho.sensor_to_body_dcm[0][1] = 0.2f;
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_imu_validate_calib(&bad_ortho));

    vp_imu_calib_t bad_scale;
    VP_ASSERT_EQ_INT(VP_OK, vp_imu_calib_identity(&bad_scale));
    bad_scale.accel_scale[1] = 0.0f;
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_imu_validate_calib(&bad_scale));
    bad_scale.accel_scale[1] = -1.0f;
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_imu_validate_calib(&bad_scale));
    bad_scale.accel_scale[1] = NAN;
    VP_ASSERT_EQ_INT(VP_ERR_NAN, vp_imu_validate_calib(&bad_scale));

    /* Corrupted in-state calibration increments calib_error_count without mutating output arrays */
    st.calib.accel_scale[0] = -1.0f;
    vp_imu_sensor_si_sample_t s_after = make_sample(0x00001300U, 0.0f, 0.0f, -9.8f, 0.0f, 0.0f, 0.0f);
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_imu_process_sample(&st, &s_after, 0x00001350U, &out));
    VP_ASSERT_TRUE(!out.sample.valid);
    VP_ASSERT_EQ_INT(1U, st.health.calib_error_count);
    VP_ASSERT_NEAR(saved_ax, out.sample.accel_mps2[0], TOL_EXACT);

    /* Identical consecutive readings with valid timestamps are accepted (no false stuck detection) */
    VP_ASSERT_EQ_INT(VP_OK, vp_imu_init(&st, &calib, &cfg));
    vp_imu_sensor_si_sample_t s_same1 = make_sample(1000U, 0.0f, 0.0f, -9.80665f, 0.0f, 0.0f, 0.0f);
    vp_imu_sensor_si_sample_t s_same2 = make_sample(5000U, 0.0f, 0.0f, -9.80665f, 0.0f, 0.0f, 0.0f);
    VP_ASSERT_EQ_INT(VP_OK, vp_imu_process_sample(&st, &s_same1, 1100U, &out));
    VP_ASSERT_EQ_INT(VP_OK, vp_imu_process_sample(&st, &s_same2, 5100U, &out));
    VP_ASSERT_TRUE(out.sample.valid);
    VP_ASSERT_EQ_INT(2U, st.health.accepted_count);

    /* 21. Finite-input arithmetic overflow tests */
    vp_imu_calib_t c_ovf_bias;
    VP_ASSERT_EQ_INT(VP_OK, vp_imu_calib_identity(&c_ovf_bias));
    c_ovf_bias.accel_bias_sensor_mps2[0] = -3.0e38f;
    c_ovf_bias.gyro_bias_sensor_rad_s[1] = -3.0e38f;
    VP_ASSERT_EQ_INT(VP_OK, vp_imu_init(&st, &c_ovf_bias, &cfg));
    vp_imu_sensor_si_sample_t s_seed = make_sample(1000U, -3.0e38f, 0.0f, -9.8f, 0.0f, -3.0e38f, 0.0f);
    VP_ASSERT_EQ_INT(VP_OK, vp_imu_process_sample(&st, &s_seed, 1100U, &out));
    const uint32_t ovf_saved_ts = st.last_timestamp_us;
    const uint32_t ovf_saved_seq = st.seq;
    const float ovf_saved_az = out.sample.accel_mps2[2];

    /* Accel subtraction overflow: 3.0e38f - (-3.0e38f) = 6.0e38f > FLT_MAX */
    vp_imu_sensor_si_sample_t s_ovf_sub = make_sample(2000U, 3.0e38f, 0.0f, -9.8f, 0.0f, -3.0e38f, 0.0f);
    VP_ASSERT_EQ_INT(VP_ERR_NAN, vp_imu_process_sample(&st, &s_ovf_sub, 2100U, &out));
    VP_ASSERT_TRUE(!out.sample.valid);
    VP_ASSERT_NEAR(ovf_saved_az, out.sample.accel_mps2[2], TOL_EXACT);
    VP_ASSERT_EQ_INT(ovf_saved_ts, st.last_timestamp_us);
    VP_ASSERT_EQ_INT(ovf_saved_seq, st.seq);

    /* Gyro subtraction overflow: 3.0e38f - (-3.0e38f) = 6.0e38f > FLT_MAX */
    vp_imu_sensor_si_sample_t s_ovf_gyro = make_sample(2000U, -3.0e38f, 0.0f, -9.8f, 0.0f, 3.0e38f, 0.0f);
    VP_ASSERT_EQ_INT(VP_ERR_NAN, vp_imu_process_sample(&st, &s_ovf_gyro, 2100U, &out));
    VP_ASSERT_TRUE(!out.sample.valid);
    VP_ASSERT_EQ_INT(ovf_saved_ts, st.last_timestamp_us);
    VP_ASSERT_EQ_INT(ovf_saved_seq, st.seq);

    /* Accel scale multiply overflow: 1.0e20f * 1.0e20f = 1.0e40f > FLT_MAX */
    vp_imu_calib_t c_ovf_scale;
    VP_ASSERT_EQ_INT(VP_OK, vp_imu_calib_identity(&c_ovf_scale));
    c_ovf_scale.accel_scale[0] = 1.0e20f;
    VP_ASSERT_EQ_INT(VP_OK, vp_imu_init(&st, &c_ovf_scale, &cfg));
    vp_imu_sensor_si_sample_t s_ovf_scale = make_sample(2000U, 1.0e20f, 0.0f, -9.8f, 0.0f, 0.0f, 0.0f);
    VP_ASSERT_EQ_INT(VP_ERR_NAN, vp_imu_process_sample(&st, &s_ovf_scale, 2100U, &out));
    VP_ASSERT_TRUE(!out.sample.valid);
    VP_ASSERT_NEAR(ovf_saved_az, out.sample.accel_mps2[2], TOL_EXACT);

    /* DCM multiplication intermediate overflow (Rz(45 deg): c*2.5e38 + s*2.5e38 > FLT_MAX) */
    vp_imu_calib_t c_rz45;
    VP_ASSERT_EQ_INT(VP_OK, vp_imu_calib_identity(&c_rz45));
    const float cs45 = 0.70710678f;
    c_rz45.sensor_to_body_dcm[0][0] =  cs45;
    c_rz45.sensor_to_body_dcm[0][1] = -cs45;
    c_rz45.sensor_to_body_dcm[1][0] =  cs45;
    c_rz45.sensor_to_body_dcm[1][1] =  cs45;
    c_rz45.sensor_to_body_dcm[2][2] =  1.0f;
    float a_keep[3] = { 1.0f, 2.0f, 3.0f };
    float g_keep[3] = { 4.0f, 5.0f, 6.0f };
    const float a_dcm_ovf[3] = { 2.5e38f, -2.5e38f, 0.0f };
    const float g_zero_in[3] = { 0.0f, 0.0f, 0.0f };
    VP_ASSERT_EQ_INT(VP_ERR_NAN, vp_imu_apply_calib_and_mount(&c_rz45, a_dcm_ovf, g_zero_in, a_keep, g_keep));
    VP_ASSERT_NEAR(1.0, a_keep[0], TOL_EXACT);
    VP_ASSERT_NEAR(2.0, a_keep[1], TOL_EXACT);
    VP_ASSERT_NEAR(3.0, a_keep[2], TOL_EXACT);

    /* DCM validation row_dot overflow */
    vp_imu_calib_t c_dcm_ovf;
    VP_ASSERT_EQ_INT(VP_OK, vp_imu_calib_identity(&c_dcm_ovf));
    c_dcm_ovf.sensor_to_body_dcm[0][0] = 1.0e20f;
    VP_ASSERT_EQ_INT(VP_ERR_NAN, vp_imu_validate_calib(&c_dcm_ovf));

    /* 22. Exact stale timeout boundary (20,000 us accepted; 20,001 us rejected) + wraparound */
    VP_ASSERT_EQ_INT(VP_OK, vp_imu_init(&st, &calib, &cfg));
    vp_imu_sensor_si_sample_t s_exact_ok = make_sample(10000U, 0.0f, 0.0f, -9.80665f, 0.0f, 0.0f, 0.0f);
    VP_ASSERT_EQ_INT(VP_OK, vp_imu_process_sample(&st, &s_exact_ok, 30000U, &out));
    VP_ASSERT_TRUE(out.sample.valid);
    VP_ASSERT_EQ_INT(1U, st.health.accepted_count);
    VP_ASSERT_EQ_INT(0U, st.health.stale_count);

    vp_imu_sensor_si_sample_t s_exact_stale = make_sample(14000U, 0.0f, 0.0f, -9.80665f, 0.0f, 0.0f, 0.0f);
    VP_ASSERT_EQ_INT(VP_ERR_TIMEOUT, vp_imu_process_sample(&st, &s_exact_stale, 34001U, &out));
    VP_ASSERT_TRUE(!out.sample.valid);
    VP_ASSERT_EQ_INT(1U, st.health.stale_count);
    VP_ASSERT_EQ_INT(10000U, st.last_timestamp_us);

    /* Across uint32_t wraparound: 0x00001E20 - 0xFFFFD000 = 0x4E20 = 20000 us */
    vp_imu_sensor_si_sample_t s_wrap_ok = make_sample(0xFFFFD000U, 0.0f, 0.0f, -9.80665f, 0.0f, 0.0f, 0.0f);
    VP_ASSERT_EQ_INT(VP_OK, vp_imu_init(&st, &calib, &cfg));
    VP_ASSERT_EQ_INT(VP_OK, vp_imu_process_sample(&st, &s_wrap_ok, 0x00001E20U, &out));
    VP_ASSERT_TRUE(out.sample.valid);
    vp_imu_sensor_si_sample_t s_wrap_stale = make_sample(0xFFFFE000U, 0.0f, 0.0f, -9.80665f, 0.0f, 0.0f, 0.0f);
    VP_ASSERT_EQ_INT(VP_ERR_TIMEOUT, vp_imu_process_sample(&st, &s_wrap_stale, 0x00002E21U, &out));
    VP_ASSERT_TRUE(!out.sample.valid);
    VP_ASSERT_EQ_INT(1U, st.health.stale_count);

    /* 23. Configuration validation edge cases */
    vp_imu_state_t st_uninit;
    memset(&st_uninit, 0, sizeof(st_uninit));
    vp_imu_config_t bad_cfg = make_default_cfg();

    bad_cfg.max_sample_age_us = 0U;
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_imu_init(&st_uninit, &calib, &bad_cfg));
    VP_ASSERT_TRUE(!st_uninit.initialized);

    bad_cfg.max_sample_age_us = 0x80000000U;
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_imu_init(&st_uninit, &calib, &bad_cfg));
    VP_ASSERT_TRUE(!st_uninit.initialized);

    bad_cfg = make_default_cfg();
    bad_cfg.max_abs_accel_mps2 = 0.0f;
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_imu_init(&st_uninit, &calib, &bad_cfg));
    bad_cfg.max_abs_accel_mps2 = -5.0f;
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_imu_init(&st_uninit, &calib, &bad_cfg));
    bad_cfg.max_abs_accel_mps2 = NAN;
    VP_ASSERT_EQ_INT(VP_ERR_NAN, vp_imu_init(&st_uninit, &calib, &bad_cfg));
    bad_cfg.max_abs_accel_mps2 = INFINITY;
    VP_ASSERT_EQ_INT(VP_ERR_NAN, vp_imu_init(&st_uninit, &calib, &bad_cfg));

    bad_cfg = make_default_cfg();
    bad_cfg.max_abs_gyro_rad_s = 0.0f;
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_imu_init(&st_uninit, &calib, &bad_cfg));
    bad_cfg.max_abs_gyro_rad_s = -1.0f;
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_imu_init(&st_uninit, &calib, &bad_cfg));
    bad_cfg.max_abs_gyro_rad_s = NAN;
    VP_ASSERT_EQ_INT(VP_ERR_NAN, vp_imu_init(&st_uninit, &calib, &bad_cfg));
    bad_cfg.max_abs_gyro_rad_s = INFINITY;
    VP_ASSERT_EQ_INT(VP_ERR_NAN, vp_imu_init(&st_uninit, &calib, &bad_cfg));
    VP_ASSERT_TRUE(!st_uninit.initialized);

    /* Failed reinit must preserve existing initialized state */
    VP_ASSERT_EQ_INT(VP_OK, vp_imu_init(&st, &calib_rz, &cfg));
    VP_ASSERT_EQ_INT(VP_ERR_NAN, vp_imu_init(&st, &calib_rz, &bad_cfg));
    VP_ASSERT_TRUE(st.initialized);
    VP_ASSERT_NEAR(-1.0, st.calib.sensor_to_body_dcm[0][1], TOL_EXACT);

    /* 24. Reset and valid reinitialization */
    VP_ASSERT_EQ_INT(VP_OK, vp_imu_process_sample(&st, &s_rz, 1200U, &out));
    VP_ASSERT_EQ_INT(VP_ERR_TIMEOUT, vp_imu_process_sample(&st, &s_exact_stale, 50000U, &out));
    VP_ASSERT_EQ_INT(1U, st.health.accepted_count);
    VP_ASSERT_EQ_INT(1U, st.health.stale_count);

    VP_ASSERT_EQ_INT(VP_OK, vp_imu_reset(&st));
    VP_ASSERT_EQ_INT(0U, st.health.accepted_count);
    VP_ASSERT_EQ_INT(0U, st.health.invalid_count);
    VP_ASSERT_EQ_INT(0U, st.health.stale_count);
    VP_ASSERT_EQ_INT(0U, st.health.timestamp_order_error_count);
    VP_ASSERT_EQ_INT(0U, st.health.calib_error_count);
    VP_ASSERT_EQ_INT(0U, st.seq);
    VP_ASSERT_EQ_INT(0U, st.last_timestamp_us);
    VP_ASSERT_TRUE(!st.has_last_timestamp);
    VP_ASSERT_NEAR(-1.0, st.calib.sensor_to_body_dcm[0][1], TOL_EXACT);
    VP_ASSERT_EQ_INT(cfg.max_sample_age_us, st.cfg.max_sample_age_us);

    /* First sample after reset must have dt_valid == false and seq == 1 */
    VP_ASSERT_EQ_INT(VP_OK, vp_imu_process_sample(&st, &s_rz, 1300U, &out));
    VP_ASSERT_TRUE(out.sample.valid);
    VP_ASSERT_TRUE(!out.dt_valid);
    VP_ASSERT_EQ_INT(1U, out.seq);
    VP_ASSERT_NEAR(3.0, out.sample.accel_mps2[0], TOL_EXACT);

    /* Valid reinit replaces calibration and config */
    vp_imu_config_t cfg_new = { 10000U, 80.0f, 20.0f };
    VP_ASSERT_EQ_INT(VP_OK, vp_imu_init(&st, &calib, &cfg_new));
    VP_ASSERT_EQ_INT(10000U, st.cfg.max_sample_age_us);
    VP_ASSERT_NEAR(1.0, st.calib.sensor_to_body_dcm[0][0], TOL_EXACT);
    VP_ASSERT_NEAR(0.0, st.calib.sensor_to_body_dcm[0][1], TOL_EXACT);

    VP_TEST_SUMMARY("test_imu");
}
