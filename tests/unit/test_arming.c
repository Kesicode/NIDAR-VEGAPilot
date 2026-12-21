#include "vp_test.h"
#include "vp_arming.h"
#include <math.h>
#include <string.h>

static void make_healthy_inputs(
    uint32_t now_us,
    vp_imu_sample_t *imu,
    vp_battery_sample_t *batt,
    vp_rc_input_t *rc,
    vp_gnss_sample_t *gnss,
    vp_attitude_t *att
) {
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
    att->roll_rad = 0.0f;
    att->pitch_rad = 0.0f;
    att->yaw_rad = 0.0f;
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
    uint32_t t_us = 100000U;

    /* 1. Zero-initialized attitude (without explicit valid source) MUST block arming */
    make_healthy_inputs(t_us, &imu, &batt, &rc, &gnss, &att);
    memset(&att, 0, sizeof(att));
    vp_safety_update(&ctx, t_us, &imu, &batt, &rc, &gnss, &att, false);
    VP_ASSERT_EQ_INT(VP_ARM_PREARM_FAIL, ctx.arm_state);
    VP_ASSERT_TRUE((ctx.prearm_mask & VP_PREARM_ATT_OK) == 0U);
    VP_ASSERT_TRUE((ctx.failsafe_flags & VP_FS_ATTITUDE_FAULT) != 0U);
    VP_ASSERT_EQ_INT(VP_ERR_SAFETY_LOCK, vp_safety_request_arm(&ctx));

    /* 2. High throttle blocks arming */
    make_healthy_inputs(t_us, &imu, &batt, &rc, &gnss, &att);
    rc.throttle = 0.4f;
    vp_safety_update(&ctx, t_us, &imu, &batt, &rc, &gnss, &att, false);
    VP_ASSERT_EQ_INT(VP_ARM_PREARM_FAIL, ctx.arm_state);
    VP_ASSERT_EQ_INT(VP_ERR_SAFETY_LOCK, vp_safety_request_arm(&ctx));
    VP_ASSERT_TRUE(!vp_safety_motors_allowed(&ctx));

    /* 3. Invalid/stale/NaN battery and attitude block arming */
    make_healthy_inputs(t_us, &imu, &batt, &rc, &gnss, &att);
    batt.valid = false;
    vp_safety_update(&ctx, t_us, &imu, &batt, &rc, &gnss, &att, false);
    VP_ASSERT_EQ_INT(VP_ARM_PREARM_FAIL, ctx.arm_state);
    VP_ASSERT_TRUE((ctx.failsafe_flags & VP_FS_BATT_FAULT) != 0U);

    make_healthy_inputs(t_us, &imu, &batt, &rc, &gnss, &att);
    att.roll_rad = NAN;
    vp_safety_update(&ctx, t_us, &imu, &batt, &rc, &gnss, &att, false);
    VP_ASSERT_EQ_INT(VP_ARM_PREARM_FAIL, ctx.arm_state);
    VP_ASSERT_TRUE((ctx.failsafe_flags & VP_FS_ATTITUDE_FAULT) != 0U);

    /* 4. Timestamp freshness: old, current, slightly future, excessively future, wraparound */
    VP_ASSERT_TRUE(vp_safety_timestamp_fresh(100000U, 100000U, 20U));  /* current */
    VP_ASSERT_TRUE(vp_safety_timestamp_fresh(100000U, 80000U, 20U));   /* exact max age */
    VP_ASSERT_TRUE(!vp_safety_timestamp_fresh(100000U, 79999U, 20U));  /* old by 1 us */
    VP_ASSERT_TRUE(vp_safety_timestamp_fresh(100000U, 102000U, 20U));  /* slightly future (2 ms <= 4 ms) */
    VP_ASSERT_TRUE(vp_safety_timestamp_fresh(100000U, 104000U, 20U));  /* exact future limit (4 ms) */
    VP_ASSERT_TRUE(!vp_safety_timestamp_fresh(100000U, 104001U, 20U)); /* excessively future */
    VP_ASSERT_TRUE(!vp_safety_timestamp_fresh(100000U, 2000000U, 20U));/* far future */
    /* Wraparound: past sample before UINT32_MAX, now after 0 */
    VP_ASSERT_TRUE(vp_safety_timestamp_fresh(2000U, 0xFFFFF060U, 20U));  /* 6000 us old across wrap */
    VP_ASSERT_TRUE(!vp_safety_timestamp_fresh(17000U, 0xFFFFF060U, 20U));/* 21000 us old across wrap */
    /* Wraparound: slightly future & excessively future across UINT32_MAX */
    VP_ASSERT_TRUE(vp_safety_timestamp_fresh(0xFFFFFC18U, 1000U, 20U));  /* 2000 us future across wrap */
    VP_ASSERT_TRUE(!vp_safety_timestamp_fresh(0xFFFFFC18U, 5000U, 20U)); /* 6000 us future across wrap */
    /* Exact half-range ambiguity rejected */
    VP_ASSERT_TRUE(!vp_safety_timestamp_fresh(0x80000000U, 0U, 20U));

    /* 5. Valid pre-arm transitions to DISARMED and permits arming */
    t_us = 120000U;
    make_healthy_inputs(t_us, &imu, &batt, &rc, &gnss, &att);
    vp_safety_update(&ctx, t_us, &imu, &batt, &rc, &gnss, &att, false);
    VP_ASSERT_EQ_INT(VP_ARM_DISARMED, ctx.arm_state);
    VP_ASSERT_EQ_INT(VP_OK, vp_safety_request_arm(&ctx));
    VP_ASSERT_EQ_INT(VP_ARM_ARMED, ctx.arm_state);
    VP_ASSERT_TRUE(vp_safety_motors_allowed(&ctx));

    /* 6. Mid-air disarm rejected unless forced */
    vp_safety_set_landed(&ctx, false);
    VP_ASSERT_EQ_INT(VP_ERR_SAFETY_LOCK, vp_safety_request_disarm(&ctx, false));
    VP_ASSERT_EQ_INT(VP_ARM_ARMED, ctx.arm_state);

    /* 7. Recoverable GNSS loss while in AUTO_MISSION -> FAILSAFE_ACTIVE (motors disabled in M1) */
    VP_ASSERT_EQ_INT(VP_OK, vp_safety_request_mode(&ctx, VP_MODE_AUTO_MISSION));
    t_us = 5000000U;
    make_healthy_inputs(t_us, &imu, &batt, &rc, &gnss, &att);
    gnss.valid = false;
    vp_safety_update(&ctx, t_us, &imu, &batt, &rc, &gnss, &att, false);
    VP_ASSERT_EQ_INT(VP_ARM_FAILSAFE_ACTIVE, ctx.arm_state);
    VP_ASSERT_EQ_INT(VP_MODE_LAND, ctx.flight_mode);
    VP_ASSERT_TRUE((ctx.failsafe_flags & VP_FS_GNSS_LOSS) != 0U);
    VP_ASSERT_TRUE(!vp_safety_motors_allowed(&ctx));

    /* 8. Stale battery during flight -> recoverable FAILSAFE_ACTIVE, not treated healthy */
    t_us = 5100000U;
    make_healthy_inputs(t_us, &imu, &batt, &rc, &gnss, &att);
    vp_safety_set_landed(&ctx, true);
    vp_safety_update(&ctx, t_us, &imu, &batt, &rc, &gnss, &att, false);
    VP_ASSERT_EQ_INT(VP_ARM_DISARMED, ctx.arm_state);
    VP_ASSERT_EQ_INT(VP_OK, vp_safety_request_mode(&ctx, VP_MODE_POS_HOLD));
    VP_ASSERT_EQ_INT(VP_OK, vp_safety_request_arm(&ctx));
    vp_safety_set_landed(&ctx, false);

    t_us = 8000000U;
    make_healthy_inputs(t_us, &imu, &batt, &rc, &gnss, &att);
    batt.timestamp_us = 1000000U; /* 7s old > 2s timeout */
    vp_safety_update(&ctx, t_us, &imu, &batt, &rc, &gnss, &att, false);
    VP_ASSERT_EQ_INT(VP_ARM_FAILSAFE_ACTIVE, ctx.arm_state);
    VP_ASSERT_TRUE((ctx.failsafe_flags & VP_FS_BATT_FAULT) != 0U);
    VP_ASSERT_TRUE(!vp_safety_motors_allowed(&ctx));

    /* 9. Critical low battery -> FAILSAFE_ACTIVE (RTL target, M1 motors locked off) */
    t_us = 8100000U;
    make_healthy_inputs(t_us, &imu, &batt, &rc, &gnss, &att);
    batt.voltage_v = 13.1f;
    vp_safety_update(&ctx, t_us, &imu, &batt, &rc, &gnss, &att, false);
    VP_ASSERT_EQ_INT(VP_ARM_FAILSAFE_ACTIVE, ctx.arm_state);
    VP_ASSERT_EQ_INT(VP_MODE_RTL, ctx.flight_mode);
    VP_ASSERT_TRUE((ctx.failsafe_flags & VP_FS_LOW_BATT_CRIT) != 0U);
    VP_ASSERT_TRUE(!vp_safety_motors_allowed(&ctx));

    /* 10. Loss of essential flight-control capability: IMU fault -> immediate EMERGENCY_STOP */
    t_us = 8200000U;
    make_healthy_inputs(t_us, &imu, &batt, &rc, &gnss, &att);
    imu.valid = false;
    vp_safety_update(&ctx, t_us, &imu, &batt, &rc, &gnss, &att, false);
    VP_ASSERT_EQ_INT(VP_ARM_EMERGENCY_STOP, ctx.arm_state);
    VP_ASSERT_EQ_INT(VP_MODE_EMERGENCY_STOP, ctx.flight_mode);
    VP_ASSERT_TRUE(!vp_safety_motors_allowed(&ctx));

    /* 11. Clearing EMERGENCY_STOP blocked while airborne, allowed when landed */
    VP_ASSERT_EQ_INT(VP_ERR_SAFETY_LOCK, vp_safety_clear_emergency_stop(&ctx));
    vp_safety_set_landed(&ctx, true);
    t_us = 8300000U;
    make_healthy_inputs(t_us, &imu, &batt, &rc, &gnss, &att);
    vp_safety_update(&ctx, t_us, &imu, &batt, &rc, &gnss, &att, false);
    VP_ASSERT_EQ_INT(VP_OK, vp_safety_clear_emergency_stop(&ctx));
    VP_ASSERT_EQ_INT(VP_ARM_DISARMED, ctx.arm_state);

    /* 12. Fast-path safety check transitions ARMED -> EMERGENCY_STOP on stale attitude */
    VP_ASSERT_EQ_INT(VP_OK, vp_safety_request_arm(&ctx));
    vp_safety_set_landed(&ctx, false);
    t_us = 8500000U;
    make_healthy_inputs(t_us, &imu, &batt, &rc, &gnss, &att);
    att.timestamp_us = t_us - 200000U; /* 200 ms > 50 ms timeout */
    vp_safety_fast_check(&ctx, t_us, &imu, &rc, &att, false);
    VP_ASSERT_EQ_INT(VP_ARM_EMERGENCY_STOP, ctx.arm_state);
    VP_ASSERT_TRUE((ctx.failsafe_flags & VP_FS_ATTITUDE_FAULT) != 0U);
    VP_ASSERT_TRUE(!vp_safety_motors_allowed(&ctx));

    /* 13. Radian tilt-limit boundary tests (65 deg equiv = VP_MAX_SAFE_TILT_RAD) */
    const float deg_to_rad = 3.14159265358979323846f / 180.0f;
    const float tilt_within_rad = 64.9f * deg_to_rad;
    const float tilt_over_rad = 65.1f * deg_to_rad;
    const float safe_samples[] = {
        tilt_within_rad, -tilt_within_rad,
        1.0f, -1.0f,
        VP_MAX_SAFE_TILT_RAD, -VP_MAX_SAFE_TILT_RAD
    };
    for (size_t i = 0U; i < (sizeof(safe_samples) / sizeof(safe_samples[0])); ++i) {
        vp_safety_init(&ctx);
        vp_safety_set_landed(&ctx, true);
        t_us = 100000U;
        make_healthy_inputs(t_us, &imu, &batt, &rc, &gnss, &att);
        vp_safety_update(&ctx, t_us, &imu, &batt, &rc, &gnss, &att, false);
        VP_ASSERT_EQ_INT(VP_OK, vp_safety_request_arm(&ctx));
        vp_safety_set_landed(&ctx, false);

        /* Test roll within limit on both fast_check and update */
        t_us += 4000U;
        make_healthy_inputs(t_us, &imu, &batt, &rc, &gnss, &att);
        att.roll_rad = safe_samples[i];
        vp_safety_fast_check(&ctx, t_us, &imu, &rc, &att, false);
        VP_ASSERT_EQ_INT(VP_ARM_ARMED, ctx.arm_state);
        VP_ASSERT_TRUE((ctx.failsafe_flags & VP_FS_ATTITUDE_LIMIT) == 0U);
        vp_safety_update(&ctx, t_us, &imu, &batt, &rc, &gnss, &att, false);
        VP_ASSERT_EQ_INT(VP_ARM_ARMED, ctx.arm_state);
        VP_ASSERT_TRUE((ctx.failsafe_flags & VP_FS_ATTITUDE_LIMIT) == 0U);

        /* Test pitch within limit on both fast_check and update */
        t_us += 4000U;
        make_healthy_inputs(t_us, &imu, &batt, &rc, &gnss, &att);
        att.pitch_rad = safe_samples[i];
        vp_safety_fast_check(&ctx, t_us, &imu, &rc, &att, false);
        VP_ASSERT_EQ_INT(VP_ARM_ARMED, ctx.arm_state);
        VP_ASSERT_TRUE((ctx.failsafe_flags & VP_FS_ATTITUDE_LIMIT) == 0U);
        vp_safety_update(&ctx, t_us, &imu, &batt, &rc, &gnss, &att, false);
        VP_ASSERT_EQ_INT(VP_ARM_ARMED, ctx.arm_state);
        VP_ASSERT_TRUE((ctx.failsafe_flags & VP_FS_ATTITUDE_LIMIT) == 0U);
    }

    const float exceed_samples[] = { tilt_over_rad, -tilt_over_rad, 1.2f, -1.2f };
    for (size_t i = 0U; i < (sizeof(exceed_samples) / sizeof(exceed_samples[0])); ++i) {
        /* Roll exceed via vp_safety_fast_check */
        vp_safety_init(&ctx);
        vp_safety_set_landed(&ctx, true);
        t_us = 100000U;
        make_healthy_inputs(t_us, &imu, &batt, &rc, &gnss, &att);
        vp_safety_update(&ctx, t_us, &imu, &batt, &rc, &gnss, &att, false);
        VP_ASSERT_EQ_INT(VP_OK, vp_safety_request_arm(&ctx));
        vp_safety_set_landed(&ctx, false);
        t_us += 4000U;
        make_healthy_inputs(t_us, &imu, &batt, &rc, &gnss, &att);
        att.roll_rad = exceed_samples[i];
        vp_safety_fast_check(&ctx, t_us, &imu, &rc, &att, false);
        VP_ASSERT_EQ_INT(VP_ARM_EMERGENCY_STOP, ctx.arm_state);
        VP_ASSERT_EQ_INT(VP_MODE_EMERGENCY_STOP, ctx.flight_mode);
        VP_ASSERT_TRUE((ctx.failsafe_flags & VP_FS_ATTITUDE_LIMIT) != 0U);
        VP_ASSERT_TRUE(!vp_safety_motors_allowed(&ctx));

        /* Pitch exceed via vp_safety_fast_check */
        vp_safety_init(&ctx);
        vp_safety_set_landed(&ctx, true);
        t_us = 100000U;
        make_healthy_inputs(t_us, &imu, &batt, &rc, &gnss, &att);
        vp_safety_update(&ctx, t_us, &imu, &batt, &rc, &gnss, &att, false);
        VP_ASSERT_EQ_INT(VP_OK, vp_safety_request_arm(&ctx));
        vp_safety_set_landed(&ctx, false);
        t_us += 4000U;
        make_healthy_inputs(t_us, &imu, &batt, &rc, &gnss, &att);
        att.pitch_rad = exceed_samples[i];
        vp_safety_fast_check(&ctx, t_us, &imu, &rc, &att, false);
        VP_ASSERT_EQ_INT(VP_ARM_EMERGENCY_STOP, ctx.arm_state);
        VP_ASSERT_EQ_INT(VP_MODE_EMERGENCY_STOP, ctx.flight_mode);
        VP_ASSERT_TRUE((ctx.failsafe_flags & VP_FS_ATTITUDE_LIMIT) != 0U);
        VP_ASSERT_TRUE(!vp_safety_motors_allowed(&ctx));

        /* Roll exceed via vp_safety_update */
        vp_safety_init(&ctx);
        vp_safety_set_landed(&ctx, true);
        t_us = 100000U;
        make_healthy_inputs(t_us, &imu, &batt, &rc, &gnss, &att);
        vp_safety_update(&ctx, t_us, &imu, &batt, &rc, &gnss, &att, false);
        VP_ASSERT_EQ_INT(VP_OK, vp_safety_request_arm(&ctx));
        vp_safety_set_landed(&ctx, false);
        t_us += 4000U;
        make_healthy_inputs(t_us, &imu, &batt, &rc, &gnss, &att);
        att.roll_rad = exceed_samples[i];
        vp_safety_update(&ctx, t_us, &imu, &batt, &rc, &gnss, &att, false);
        VP_ASSERT_EQ_INT(VP_ARM_EMERGENCY_STOP, ctx.arm_state);
        VP_ASSERT_EQ_INT(VP_MODE_EMERGENCY_STOP, ctx.flight_mode);
        VP_ASSERT_TRUE((ctx.failsafe_flags & VP_FS_ATTITUDE_LIMIT) != 0U);
        VP_ASSERT_TRUE(!vp_safety_motors_allowed(&ctx));

        /* Pitch exceed via vp_safety_update */
        vp_safety_init(&ctx);
        vp_safety_set_landed(&ctx, true);
        t_us = 100000U;
        make_healthy_inputs(t_us, &imu, &batt, &rc, &gnss, &att);
        vp_safety_update(&ctx, t_us, &imu, &batt, &rc, &gnss, &att, false);
        VP_ASSERT_EQ_INT(VP_OK, vp_safety_request_arm(&ctx));
        vp_safety_set_landed(&ctx, false);
        t_us += 4000U;
        make_healthy_inputs(t_us, &imu, &batt, &rc, &gnss, &att);
        att.pitch_rad = exceed_samples[i];
        vp_safety_update(&ctx, t_us, &imu, &batt, &rc, &gnss, &att, false);
        VP_ASSERT_EQ_INT(VP_ARM_EMERGENCY_STOP, ctx.arm_state);
        VP_ASSERT_EQ_INT(VP_MODE_EMERGENCY_STOP, ctx.flight_mode);
        VP_ASSERT_TRUE((ctx.failsafe_flags & VP_FS_ATTITUDE_LIMIT) != 0U);
        VP_ASSERT_TRUE(!vp_safety_motors_allowed(&ctx));
    }

    VP_TEST_SUMMARY("test_arming");
}
