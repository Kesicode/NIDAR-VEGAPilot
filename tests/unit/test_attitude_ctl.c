#include "vp_test.h"
#include "vp_attitude_ctl.h"
#include <math.h>
#include <string.h>

#define TOL_EXACT 1e-6

static vp_rc_input_t make_rc(uint32_t ts_us, float r, float p, float y, float t, bool ok) {
    vp_rc_input_t rc;
    rc.timestamp_us = ts_us;
    rc.roll = r;
    rc.pitch = p;
    rc.yaw = y;
    rc.throttle = t;
    rc.link_ok = ok;
    return rc;
}

static vp_attitude_estimate_t make_est(uint32_t ts_us, float r, float p, float gx, float gy, float gz) {
    vp_attitude_estimate_t est;
    memset(&est, 0, sizeof(est));
    (void)vp_quat_identity(&est.q_ned_from_body);
    est.timestamp_us = ts_us;
    est.roll_rad = r;
    est.pitch_rad = p;
    est.rate_rad_s[0] = gx;
    est.rate_rad_s[1] = gy;
    est.rate_rad_s[2] = gz;
    est.valid = true;
    est.heading_valid = false;
    return est;
}

static vp_attitude_setpoint_t make_sp(uint32_t ts_us, float r, float p, float yr, float t) {
    vp_attitude_setpoint_t sp;
    sp.timestamp_us = ts_us;
    sp.roll_rad = r;
    sp.pitch_rad = p;
    sp.yaw_rate_rad_s = yr;
    sp.thrust_norm = t;
    sp.valid = true;
    return sp;
}

int main(void) {
    vp_attitude_ctl_config_t cfg;
    vp_attitude_ctl_state_t st;
    vp_attitude_setpoint_t sp;
    vp_axis_effort_t eff;
    memset(&sp, 0, sizeof(sp));
    memset(&eff, 0, sizeof(eff));

    /* 1 & 2. Default config & valid initialization */
    VP_ASSERT_EQ_INT(VP_OK, vp_attitude_ctl_default_config(&cfg));
    VP_ASSERT_TRUE(cfg.max_tilt_sp_rad < VP_MAX_SAFE_TILT_RAD);
    VP_ASSERT_TRUE(cfg.rate_d_lpf_cutoff_hz < (0.5f / cfg.max_dt_s));
    VP_ASSERT_EQ_INT(VP_OK, vp_attitude_ctl_init(&st, &cfg));
    VP_ASSERT_TRUE(st.initialized);
    VP_ASSERT_TRUE(!st.has_last_update);

    /* 3 & 4. Invalid config rejection & failed reinitialization atomicity */
    vp_attitude_ctl_state_t st_uninit;
    memset(&st_uninit, 0, sizeof(st_uninit));
    vp_attitude_ctl_config_t bad_cfg = cfg;
    bad_cfg.max_tilt_sp_rad = VP_MAX_SAFE_TILT_RAD; /* not strictly < */
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_attitude_ctl_init(&st_uninit, &bad_cfg));
    VP_ASSERT_TRUE(!st_uninit.initialized);

    bad_cfg = cfg;
    bad_cfg.rate_d_lpf_cutoff_hz = 25.0f; /* == Nyquist for max_dt_s=0.020 */
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_attitude_ctl_init(&st, &bad_cfg));
    VP_ASSERT_NEAR(15.0, st.cfg.rate_d_lpf_cutoff_hz, TOL_EXACT);

    bad_cfg = cfg;
    bad_cfg.rate_i_max[0] = 1.1f;
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_attitude_ctl_init(&st_uninit, &bad_cfg));

    bad_cfg = cfg;
    bad_cfg.rate_kp[0] = NAN;
    VP_ASSERT_EQ_INT(VP_ERR_NAN, vp_attitude_ctl_init(&st_uninit, &bad_cfg));

    /* 6-12. RC mapping: +/- roll, pitch, yaw, limits, link loss, NaN, timestamps */
    vp_rc_input_t rc_pos = make_rc(10000U, 1.0f, 0.5f, -0.5f, 0.6f, true);
    VP_ASSERT_EQ_INT(VP_OK, vp_attitude_ctl_map_rc(&cfg, 12000U, &rc_pos, &sp));
    VP_ASSERT_TRUE(sp.valid);
    VP_ASSERT_EQ_INT(10000U, sp.timestamp_us);
    VP_ASSERT_NEAR(cfg.max_tilt_sp_rad, sp.roll_rad, TOL_EXACT);
    VP_ASSERT_NEAR(0.5 * cfg.max_tilt_sp_rad, sp.pitch_rad, TOL_EXACT);
    VP_ASSERT_NEAR(-0.5 * cfg.max_rate_sp_rad_s[2], sp.yaw_rate_rad_s, TOL_EXACT);
    VP_ASSERT_NEAR(0.6, sp.thrust_norm, TOL_EXACT);

    vp_rc_input_t rc_neg = make_rc(10000U, -1.0f, -1.0f, 1.0f, 0.0f, true);
    VP_ASSERT_EQ_INT(VP_OK, vp_attitude_ctl_map_rc(&cfg, 12000U, &rc_neg, &sp));
    VP_ASSERT_NEAR(-cfg.max_tilt_sp_rad, sp.roll_rad, TOL_EXACT);
    VP_ASSERT_NEAR(-cfg.max_tilt_sp_rad, sp.pitch_rad, TOL_EXACT);
    VP_ASSERT_NEAR(cfg.max_rate_sp_rad_s[2], sp.yaw_rate_rad_s, TOL_EXACT);

    /* RC error preserves numerical fields and sets valid = false */
    const float kept_sp_roll = sp.roll_rad;
    vp_rc_input_t rc_bad = make_rc(10000U, 1.1f, 0.0f, 0.0f, 0.5f, true);
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_attitude_ctl_map_rc(&cfg, 12000U, &rc_bad, &sp));
    VP_ASSERT_TRUE(!sp.valid);
    VP_ASSERT_NEAR(kept_sp_roll, sp.roll_rad, TOL_EXACT);

    rc_bad = make_rc(10000U, 0.0f, 0.0f, 0.0f, -0.1f, true);
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_attitude_ctl_map_rc(&cfg, 12000U, &rc_bad, &sp));
    rc_bad = make_rc(10000U, 0.0f, 0.0f, 0.0f, 1.1f, true);
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_attitude_ctl_map_rc(&cfg, 12000U, &rc_bad, &sp));
    rc_bad = make_rc(10000U, 0.0f, 0.0f, 0.0f, 0.5f, false);
    VP_ASSERT_EQ_INT(VP_ERR_STATE, vp_attitude_ctl_map_rc(&cfg, 12000U, &rc_bad, &sp));
    rc_bad = make_rc(10000U, NAN, 0.0f, 0.0f, 0.5f, true);
    VP_ASSERT_EQ_INT(VP_ERR_NAN, vp_attitude_ctl_map_rc(&cfg, 12000U, &rc_bad, &sp));
    /* Stale RC (> 100,000 us) & future RC & wraparound RC */
    rc_bad = make_rc(10000U, 0.0f, 0.0f, 0.0f, 0.5f, true);
    VP_ASSERT_EQ_INT(VP_ERR_TIMEOUT, vp_attitude_ctl_map_rc(&cfg, 110001U, &rc_bad, &sp));
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_attitude_ctl_map_rc(&cfg, 9000U, &rc_bad, &sp));
    vp_rc_input_t rc_wrap = make_rc(0xFFFFE000U, 0.2f, 0.0f, 0.0f, 0.5f, true);
    VP_ASSERT_EQ_INT(VP_OK, vp_attitude_ctl_map_rc(&cfg, 0x00001000U, &rc_wrap, &sp));
    VP_ASSERT_TRUE(sp.valid);

    /* 13 & 14. Independent validation of manually constructed setpoints & stale est */
    VP_ASSERT_EQ_INT(VP_OK, vp_attitude_ctl_init(&st, &cfg));
    vp_attitude_setpoint_t sp_man = make_sp(10000U, 0.8f, 0.0f, 0.0f, 0.5f); /* 0.8 > max_tilt */
    vp_attitude_estimate_t est_ok = make_est(10000U, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_attitude_ctl_step(&st, 10000U, &sp_man, &est_ok, false, &eff));
    VP_ASSERT_TRUE(!eff.valid);

    sp_man = make_sp(10000U, 0.1f, 0.0f, 0.0f, 0.5f);
    VP_ASSERT_EQ_INT(VP_ERR_TIMEOUT, vp_attitude_ctl_step(&st, 120000U, &sp_man, &est_ok, false, &eff)); /* stale sp */
    sp_man = make_sp(120000U, 0.1f, 0.0f, 0.0f, 0.5f);
    VP_ASSERT_EQ_INT(VP_ERR_TIMEOUT, vp_attitude_ctl_step(&st, 120000U, &sp_man, &est_ok, false, &eff)); /* stale est */
    VP_ASSERT_TRUE(!st.has_last_update);

    /* 15 & 16. First-tick P-only and variable-dt operation + sign check */
    VP_ASSERT_EQ_INT(VP_OK, vp_attitude_ctl_init(&st, &cfg));
    sp = make_sp(10000U, 0.2f, -0.1f, 0.5f, 0.5f);
    est_ok = make_est(10000U, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
    VP_ASSERT_EQ_INT(VP_OK, vp_attitude_ctl_step(&st, 10000U, &sp, &est_ok, false, &eff));
    VP_ASSERT_TRUE(eff.valid);
    /* P-only: roll_rate_sp = 4.5*0.2 = 0.9 -> roll_norm = 0.15*0.9 = 0.135; I=0, D=0 */
    VP_ASSERT_NEAR(0.135, eff.roll_norm, TOL_EXACT);
    VP_ASSERT_NEAR(-0.0675, eff.pitch_norm, TOL_EXACT);
    VP_ASSERT_NEAR(0.125, eff.yaw_norm, TOL_EXACT);
    VP_ASSERT_NEAR(0.0, st.rate_i[0], TOL_EXACT);

    /* Normal variable-dt step (5,000 us = 0.005 s): integrator grows */
    sp.timestamp_us = 15000U;
    est_ok.timestamp_us = 15000U;
    VP_ASSERT_EQ_INT(VP_OK, vp_attitude_ctl_step(&st, 15000U, &sp, &est_ok, false, &eff));
    VP_ASSERT_TRUE(st.rate_i[0] > 0.0f);
    VP_ASSERT_TRUE(eff.roll_norm > 0.135f);

    /* 17, 18, 19. Duplicate/backwards/min_dt/max_dt/long-gap recovery */
    const float kept_roll_eff = eff.roll_norm;
    const float kept_i0 = st.rate_i[0];
    sp.timestamp_us = 15000U;
    est_ok.timestamp_us = 15000U;
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_attitude_ctl_step(&st, 15000U, &sp, &est_ok, false, &eff)); /* dup */
    VP_ASSERT_TRUE(!eff.valid);
    VP_ASSERT_NEAR(kept_roll_eff, eff.roll_norm, TOL_EXACT);
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_attitude_ctl_step(&st, 14000U, &sp, &est_ok, false, &eff)); /* back */
    sp.timestamp_us = 15100U;
    est_ok.timestamp_us = 15100U;
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_attitude_ctl_step(&st, 15100U, &sp, &est_ok, false, &eff)); /* < min_dt */
    VP_ASSERT_EQ_INT(15000U, st.last_update_us);

    /* Exact 20,000 us accepted; 20,001 us triggers long gap & re-anchor */
    sp.timestamp_us = 35000U;
    est_ok.timestamp_us = 35000U;
    VP_ASSERT_EQ_INT(VP_OK, vp_attitude_ctl_step(&st, 35000U, &sp, &est_ok, false, &eff));
    VP_ASSERT_TRUE(eff.valid);

    sp.timestamp_us = 55001U;
    est_ok.timestamp_us = 55001U;
    VP_ASSERT_EQ_INT(VP_ERR_TIMEOUT, vp_attitude_ctl_step(&st, 55001U, &sp, &est_ok, false, &eff));
    VP_ASSERT_TRUE(!eff.valid);
    VP_ASSERT_EQ_INT(55001U, st.last_update_us);
    VP_ASSERT_TRUE(!st.has_prev_rate);
    VP_ASSERT_TRUE(st.rate_i[0] > kept_i0);

    /* Next valid step recovers with D = 0 (no spike even if rate changed) */
    sp.timestamp_us = 59001U;
    est_ok = make_est(59001U, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f);
    VP_ASSERT_EQ_INT(VP_OK, vp_attitude_ctl_step(&st, 59001U, &sp, &est_ok, false, &eff));
    VP_ASSERT_TRUE(eff.valid);
    VP_ASSERT_NEAR(0.0, st.d_filt[0], TOL_EXACT);

    /* 20 & 21. Derivative-on-measurement (no setpoint kick) and D-LPF response */
    VP_ASSERT_EQ_INT(VP_OK, vp_attitude_ctl_init(&st, &cfg));
    sp = make_sp(10000U, 0.0f, 0.0f, 0.0f, 0.5f);
    est_ok = make_est(10000U, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
    VP_ASSERT_EQ_INT(VP_OK, vp_attitude_ctl_step(&st, 10000U, &sp, &est_ok, false, &eff));
    /* Step change in setpoint roll_rad with zero measured rate change -> d_filt must remain 0 */
    sp = make_sp(14000U, 0.25f, 0.0f, 0.0f, 0.5f);
    est_ok.timestamp_us = 14000U;
    VP_ASSERT_EQ_INT(VP_OK, vp_attitude_ctl_step(&st, 14000U, &sp, &est_ok, false, &eff));
    VP_ASSERT_NEAR(0.0, st.d_filt[0], TOL_EXACT);

    /* Positive jump in measured rate -> negative filtered derivative opposing positive rate change */
    sp.timestamp_us = 18000U;
    est_ok = make_est(18000U, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f);
    VP_ASSERT_EQ_INT(VP_OK, vp_attitude_ctl_step(&st, 18000U, &sp, &est_ok, false, &eff));
    VP_ASSERT_TRUE(st.d_filt[0] < 0.0f && st.d_filt[0] > -250.0f); /* LPF attenuates -250 rad/s^2 */

    /* 22, 23, 24, 25. Integral clamp, low-thrust inhibition, mixer sat inhibition, local sat + unwind */
    VP_ASSERT_EQ_INT(VP_OK, vp_attitude_ctl_init(&st, &cfg));
    sp = make_sp(10000U, 0.3f, 0.0f, 0.0f, 0.05f); /* low thrust <= 0.10 */
    est_ok = make_est(10000U, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
    VP_ASSERT_EQ_INT(VP_OK, vp_attitude_ctl_step(&st, 10000U, &sp, &est_ok, false, &eff));
    sp.timestamp_us = 14000U;
    est_ok.timestamp_us = 14000U;
    VP_ASSERT_EQ_INT(VP_OK, vp_attitude_ctl_step(&st, 14000U, &sp, &est_ok, false, &eff));
    VP_ASSERT_NEAR(0.0, st.rate_i[0], TOL_EXACT); /* frozen by low-thrust heuristic */

    sp.thrust_norm = 0.5f;
    sp.timestamp_us = 18000U;
    est_ok.timestamp_us = 18000U;
    VP_ASSERT_EQ_INT(VP_OK, vp_attitude_ctl_step(&st, 18000U, &sp, &est_ok, true, &eff));
    VP_ASSERT_NEAR(0.0, st.rate_i[0], TOL_EXACT); /* frozen by prev_mixer_saturated */

    /* Local saturation + unwinding */
    vp_attitude_ctl_config_t cfg_sat = cfg;
    cfg_sat.out_max[0] = 0.20f;
    cfg_sat.rate_i_max[0] = 0.20f;
    cfg_sat.rate_kp[0] = 1.0f;
    cfg_sat.rate_ki[0] = 1.0f;
    VP_ASSERT_EQ_INT(VP_OK, vp_attitude_ctl_init(&st, &cfg_sat));
    sp = make_sp(10000U, 0.3f, 0.0f, 0.0f, 0.5f);
    est_ok = make_est(10000U, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
    VP_ASSERT_EQ_INT(VP_OK, vp_attitude_ctl_step(&st, 10000U, &sp, &est_ok, false, &eff));
    /* u_pre > 0.20 and err > 0 -> integrator frozen at 0 */
    sp.timestamp_us = 14000U;
    est_ok.timestamp_us = 14000U;
    VP_ASSERT_EQ_INT(VP_OK, vp_attitude_ctl_step(&st, 14000U, &sp, &est_ok, false, &eff));
    VP_ASSERT_NEAR(0.0, st.rate_i[0], TOL_EXACT);
    VP_ASSERT_NEAR(0.20, eff.roll_norm, TOL_EXACT);

    /* Active positive saturation unwinding:
     * Setup tick 1 at rate=0.20 rad/s; tick 2 (dt=0.004 s) drops rate to 0.01 rad/s
     * with sp.roll=0, est.roll=0 -> err = -0.01 rad/s (< 0), d_raw = +47.5 rad/s^2,
     * d_filt ~ +13.00 rad/s^2, d_term ~ +0.0390. With rate_i=0.19:
     * u_pre = -0.01 + 0.19 + 0.0390 ~ +0.219 > out_max (0.20), while err < 0. */
    VP_ASSERT_EQ_INT(VP_OK, vp_attitude_ctl_init(&st, &cfg_sat));
    sp = make_sp(10000U, 0.0f, 0.0f, 0.0f, 0.5f);
    est_ok = make_est(10000U, 0.0f, 0.0f, 0.20f, 0.0f, 0.0f);
    VP_ASSERT_EQ_INT(VP_OK, vp_attitude_ctl_step(&st, 10000U, &sp, &est_ok, false, &eff));
    st.rate_i[0] = 0.19f;
    sp = make_sp(14000U, 0.0f, 0.0f, 0.0f, 0.5f);
    est_ok = make_est(14000U, 0.0f, 0.0f, 0.01f, 0.0f, 0.0f);
    VP_ASSERT_EQ_INT(VP_OK, vp_attitude_ctl_step(&st, 14000U, &sp, &est_ok, false, &eff));
    VP_ASSERT_TRUE(eff.valid);
    VP_ASSERT_TRUE(st.rate_i[0] < 0.19f);
    VP_ASSERT_NEAR(0.18996, st.rate_i[0], 1e-5);
    VP_ASSERT_TRUE(eff.roll_norm <= cfg_sat.out_max[0] + 1e-6f);
    VP_ASSERT_NEAR(0.20, eff.roll_norm, TOL_EXACT);

    /* Controller step uint32_t timestamp wraparound (0xFFFFF000U -> 0x00000388U = 5000 us) */
    VP_ASSERT_EQ_INT(VP_OK, vp_attitude_ctl_init(&st, &cfg));
    sp = make_sp(0xFFFFF000U, 0.1f, 0.0f, 0.0f, 0.5f);
    est_ok = make_est(0xFFFFF000U, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
    VP_ASSERT_EQ_INT(VP_OK, vp_attitude_ctl_step(&st, 0xFFFFF000U, &sp, &est_ok, false, &eff));
    VP_ASSERT_TRUE(eff.valid);
    VP_ASSERT_EQ_INT(0xFFFFF000U, st.last_update_us);

    sp = make_sp(0x00000388U, 0.1f, 0.0f, 0.0f, 0.5f);
    est_ok = make_est(0x00000388U, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
    VP_ASSERT_EQ_INT(VP_OK, vp_attitude_ctl_step(&st, 0x00000388U, &sp, &est_ok, false, &eff));
    VP_ASSERT_TRUE(eff.valid);
    VP_ASSERT_EQ_INT(0x00000388U, st.last_update_us);
    /* roll_rate_sp = 4.5 * 0.1 = 0.45 rad/s; rate_i = 0.10 * 0.45 * 0.005 = 0.000225 */
    VP_ASSERT_NEAR(0.000225, st.rate_i[0], TOL_EXACT);

    /* Integral clamp check */
    VP_ASSERT_EQ_INT(VP_OK, vp_attitude_ctl_init(&st, &cfg_sat));
    sp = make_sp(10000U, 0.05f, 0.0f, 0.0f, 0.5f);
    est_ok = make_est(10000U, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
    for (int i = 0; i < 200; ++i) {
        uint32_t tu = 10000U + (uint32_t)i * 4000U;
        sp.timestamp_us = tu;
        est_ok.timestamp_us = tu;
        VP_ASSERT_EQ_INT(VP_OK, vp_attitude_ctl_step(&st, tu, &sp, &est_ok, false, &eff));
        VP_ASSERT_TRUE(fabsf(st.rate_i[0]) <= cfg_sat.rate_i_max[0] + 1e-6f);
    }

    /* 5 & 26 & 27 & 28. Reset, NaN prevention, and failure atomicity */
    VP_ASSERT_EQ_INT(VP_OK, vp_attitude_ctl_reset(&st));
    VP_ASSERT_NEAR(0.0, st.rate_i[0], TOL_EXACT);
    VP_ASSERT_NEAR(0.0, st.d_filt[0], TOL_EXACT);
    VP_ASSERT_TRUE(!st.has_last_update);
    VP_ASSERT_TRUE(!st.has_prev_rate);

    sp = make_sp(10000U, 0.05f, 0.0f, 0.0f, 0.5f);
    est_ok = make_est(10000U, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_attitude_ctl_step(&st, 10000U, &sp, &est_ok, false, NULL));
    eff.valid = true;
    eff.roll_norm = 0.42f;
    est_ok.rate_rad_s[0] = NAN;
    VP_ASSERT_EQ_INT(VP_ERR_NAN, vp_attitude_ctl_step(&st, 10000U, &sp, &est_ok, false, &eff));
    VP_ASSERT_TRUE(!eff.valid);
    VP_ASSERT_NEAR(0.42, eff.roll_norm, TOL_EXACT);

    VP_TEST_SUMMARY("test_attitude_ctl");
}
