#include "vp_test.h"
#include "vp_arming.h"
#include <math.h>

static void make_healthy_inputs(
    uint32_t now_ms,
    vp_imu_sample_t *imu,
    vp_battery_sample_t *batt,
    vp_rc_input_t *rc,
    vp_gnss_sample_t *gnss,
    vp_attitude_t *att
) {
    uint32_t now_us = now_ms * 1000U;
    imu->timestamp_us = now_us;
    imu->accel_mps2[0] = 0.0f;
    imu->accel_mps2[1] = 0.0f;
    imu->accel_mps2[2] = -9.81f;
    imu->gyro_rps[0] = 0.0f;
    imu->gyro_rps[1] = 0.0f;
    imu->gyro_rps[2] = 0.0f;
    imu->valid = true;

    batt->timestamp_us = now_us;
    batt->voltage_v = 16.0f;
    batt->current_a = 1.5f;
    batt->remaining_pct = 90.0f;
    batt->valid = true;

    rc->timestamp_us = now_us;
    rc->roll = 0.0f;
    rc->pitch = 0.0f;
    rc->yaw = 0.0f;
    rc->throttle = 0.0f;
    rc->link_ok = true;

    gnss->timestamp_us = now_us;
    gnss->lat_deg = 28.6139;
    gnss->lon_deg = 77.2090;
    gnss->alt_m = 215.0f;
    gnss->fix_type = 3U;
    gnss->satellites = 10U;
    gnss->hdop = 1.1f;
    gnss->valid = true;

    att->timestamp_us = now_us;
    att->roll_deg = 0.0f;
    att->pitch_deg = 0.0f;
    att->yaw_deg = 0.0f;
    att->valid = true;
}

int main(void) {
    vp_safety_ctx_t ctx;
    vp_safety_init(&ctx);

    vp_imu_sample_t imu;
    vp_battery_sample_t batt;
    vp_rc_input_t rc;
    vp_gnss_sample_t gnss;
    vp_attitude_t att;
    uint32_t t = 100U;

    /* 1. High throttle blocks arming */
    make_healthy_inputs(t, &imu, &batt, &rc, &gnss, &att);
    rc.throttle = 0.4f;
    vp_safety_update(&ctx, t, &imu, &batt, &rc, &gnss, &att, false);
    VP_ASSERT_EQ_INT(VP_ARM_PREARM_FAIL, ctx.arm_state);
    VP_ASSERT_EQ_INT(VP_ERR_SAFETY_LOCK, vp_safety_request_arm(&ctx));
    VP_ASSERT_TRUE(!vp_safety_motors_allowed(&ctx));

    /* 2. Invalid/stale/NaN battery and attitude block arming */
    make_healthy_inputs(t, &imu, &batt, &rc, &gnss, &att);
    batt.valid = false;
    vp_safety_update(&ctx, t, &imu, &batt, &rc, &gnss, &att, false);
    VP_ASSERT_EQ_INT(VP_ARM_PREARM_FAIL, ctx.arm_state);
    VP_ASSERT_TRUE((ctx.failsafe_flags & VP_FS_BATT_FAULT) != 0U);

    make_healthy_inputs(t, &imu, &batt, &rc, &gnss, &att);
    att.roll_deg = NAN;
    vp_safety_update(&ctx, t, &imu, &batt, &rc, &gnss, &att, false);
    VP_ASSERT_EQ_INT(VP_ARM_PREARM_FAIL, ctx.arm_state);
    VP_ASSERT_TRUE((ctx.failsafe_flags & VP_FS_ATTITUDE_FAULT) != 0U);

    /* 3. Valid pre-arm transitions to DISARMED and permits arming */
    t = 120U;
    make_healthy_inputs(t, &imu, &batt, &rc, &gnss, &att);
    vp_safety_update(&ctx, t, &imu, &batt, &rc, &gnss, &att, false);
    VP_ASSERT_EQ_INT(VP_ARM_DISARMED, ctx.arm_state);
    VP_ASSERT_EQ_INT(VP_OK, vp_safety_request_arm(&ctx));
    VP_ASSERT_EQ_INT(VP_ARM_ARMED, ctx.arm_state);
    VP_ASSERT_TRUE(vp_safety_motors_allowed(&ctx));

    /* 4. Mid-air disarm rejected unless forced */
    vp_safety_set_landed(&ctx, false);
    VP_ASSERT_EQ_INT(VP_ERR_SAFETY_LOCK, vp_safety_request_disarm(&ctx, false));
    VP_ASSERT_EQ_INT(VP_ARM_ARMED, ctx.arm_state);

    /* 5. Recoverable GNSS loss while in AUTO_MISSION -> FAILSAFE_ACTIVE (motors disabled in M1) */
    VP_ASSERT_EQ_INT(VP_OK, vp_safety_request_mode(&ctx, VP_MODE_AUTO_MISSION));
    t = 5000U;
    make_healthy_inputs(t, &imu, &batt, &rc, &gnss, &att);
    gnss.valid = false;
    vp_safety_update(&ctx, t, &imu, &batt, &rc, &gnss, &att, false);
    VP_ASSERT_EQ_INT(VP_ARM_FAILSAFE_ACTIVE, ctx.arm_state);
    VP_ASSERT_EQ_INT(VP_MODE_LAND, ctx.flight_mode);
    VP_ASSERT_TRUE((ctx.failsafe_flags & VP_FS_GNSS_LOSS) != 0U);
    VP_ASSERT_TRUE(!vp_safety_motors_allowed(&ctx));

    /* 6. Stale battery during flight -> recoverable FAILSAFE_ACTIVE, not treated healthy */
    t = 5100U;
    make_healthy_inputs(t, &imu, &batt, &rc, &gnss, &att);
    vp_safety_set_landed(&ctx, true);
    vp_safety_update(&ctx, t, &imu, &batt, &rc, &gnss, &att, false);
    VP_ASSERT_EQ_INT(VP_ARM_DISARMED, ctx.arm_state);
    VP_ASSERT_EQ_INT(VP_OK, vp_safety_request_mode(&ctx, VP_MODE_POS_HOLD));
    VP_ASSERT_EQ_INT(VP_OK, vp_safety_request_arm(&ctx));
    vp_safety_set_landed(&ctx, false);

    t = 8000U;
    make_healthy_inputs(t, &imu, &batt, &rc, &gnss, &att);
    batt.timestamp_us = 1000U * 1000U; /* 7s old > 2s timeout */
    vp_safety_update(&ctx, t, &imu, &batt, &rc, &gnss, &att, false);
    VP_ASSERT_EQ_INT(VP_ARM_FAILSAFE_ACTIVE, ctx.arm_state);
    VP_ASSERT_TRUE((ctx.failsafe_flags & VP_FS_BATT_FAULT) != 0U);
    VP_ASSERT_TRUE(!vp_safety_motors_allowed(&ctx));

    /* 7. Critical low battery -> FAILSAFE_ACTIVE (RTL target, M1 motors locked off) */
    t = 8100U;
    make_healthy_inputs(t, &imu, &batt, &rc, &gnss, &att);
    batt.voltage_v = 13.1f;
    vp_safety_update(&ctx, t, &imu, &batt, &rc, &gnss, &att, false);
    VP_ASSERT_EQ_INT(VP_ARM_FAILSAFE_ACTIVE, ctx.arm_state);
    VP_ASSERT_EQ_INT(VP_MODE_RTL, ctx.flight_mode);
    VP_ASSERT_TRUE((ctx.failsafe_flags & VP_FS_LOW_BATT_CRIT) != 0U);
    VP_ASSERT_TRUE(!vp_safety_motors_allowed(&ctx));

    /* 8. Loss of essential flight-control capability: IMU fault -> immediate EMERGENCY_STOP */
    t = 8200U;
    make_healthy_inputs(t, &imu, &batt, &rc, &gnss, &att);
    imu.valid = false;
    vp_safety_update(&ctx, t, &imu, &batt, &rc, &gnss, &att, false);
    VP_ASSERT_EQ_INT(VP_ARM_EMERGENCY_STOP, ctx.arm_state);
    VP_ASSERT_EQ_INT(VP_MODE_EMERGENCY_STOP, ctx.flight_mode);
    VP_ASSERT_TRUE(!vp_safety_motors_allowed(&ctx));

    /* 9. Clearing EMERGENCY_STOP blocked while airborne, allowed when landed */
    VP_ASSERT_EQ_INT(VP_ERR_SAFETY_LOCK, vp_safety_clear_emergency_stop(&ctx));
    vp_safety_set_landed(&ctx, true);
    t = 8300U;
    make_healthy_inputs(t, &imu, &batt, &rc, &gnss, &att);
    vp_safety_update(&ctx, t, &imu, &batt, &rc, &gnss, &att, false);
    VP_ASSERT_EQ_INT(VP_OK, vp_safety_clear_emergency_stop(&ctx));
    VP_ASSERT_EQ_INT(VP_ARM_DISARMED, ctx.arm_state);

    /* 10. Stale attitude while ARMED -> immediate EMERGENCY_STOP */
    VP_ASSERT_EQ_INT(VP_OK, vp_safety_request_arm(&ctx));
    vp_safety_set_landed(&ctx, false);
    t = 8500U;
    make_healthy_inputs(t, &imu, &batt, &rc, &gnss, &att);
    att.timestamp_us = (t - 200U) * 1000U; /* 200ms > 50ms timeout */
    vp_safety_update(&ctx, t, &imu, &batt, &rc, &gnss, &att, false);
    VP_ASSERT_EQ_INT(VP_ARM_EMERGENCY_STOP, ctx.arm_state);
    VP_ASSERT_TRUE((ctx.failsafe_flags & VP_FS_ATTITUDE_FAULT) != 0U);
    VP_ASSERT_TRUE(!vp_safety_motors_allowed(&ctx));

    VP_TEST_SUMMARY("test_arming");
}
