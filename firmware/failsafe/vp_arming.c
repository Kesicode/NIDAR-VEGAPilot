#include "vp_arming.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

static bool imu_sample_healthy(uint32_t now_us, const vp_imu_sample_t *imu) {
    if (imu == NULL || !imu->valid) {
        return false;
    }
    uint32_t age_ms = (now_us - imu->timestamp_us) / 1000U;
    if (age_ms > VP_IMU_TIMEOUT_MS) {
        return false;
    }
    for (uint32_t i = 0U; i < 3U; ++i) {
        if (!isfinite(imu->accel_mps2[i]) || !isfinite(imu->gyro_rps[i])) {
            return false;
        }
    }
    return true;
}

static bool gnss_sample_healthy(uint32_t now_us, const vp_gnss_sample_t *gnss) {
    if (gnss == NULL || !gnss->valid) {
        return false;
    }
    uint32_t age_ms = (now_us - gnss->timestamp_us) / 1000U;
    if (age_ms > VP_GNSS_TIMEOUT_MS) {
        return false;
    }
    if (gnss->fix_type < 3U || gnss->satellites < VP_GNSS_MIN_SATS ||
        !isfinite(gnss->hdop) || gnss->hdop > VP_GNSS_MAX_HDOP) {
        return false;
    }
    return true;
}

static bool mode_requires_gnss(vp_flight_mode_t mode) {
    return (mode == VP_MODE_POS_HOLD || mode == VP_MODE_AUTO_MISSION || mode == VP_MODE_RTL);
}

void vp_safety_init(vp_safety_ctx_t *ctx) {
    if (ctx == NULL) {
        return;
    }
    memset(ctx, 0, sizeof(*ctx));
    ctx->arm_state = VP_ARM_BOOT_INIT;
    ctx->flight_mode = VP_MODE_MANUAL_STABILIZE;
    ctx->landed = true;
}

void vp_safety_update(
    vp_safety_ctx_t *ctx,
    uint32_t now_ms,
    const vp_imu_sample_t *imu,
    const vp_battery_sample_t *batt,
    const vp_rc_input_t *rc,
    const vp_gnss_sample_t *gnss,
    const vp_attitude_t *att,
    bool watchdog_tripped
) {
    if (ctx == NULL) {
        return;
    }

    uint32_t now_us = now_ms * 1000U;
    uint32_t fs = VP_FS_NONE;
    uint32_t prearm = 0U;

    /* 1. IMU check */
    bool imu_ok = imu_sample_healthy(now_us, imu);
    if (imu_ok) {
        prearm |= VP_PREARM_IMU_OK;
    } else {
        fs |= VP_FS_IMU_FAULT;
    }

    /* 2. Battery check */
    bool batt_valid = (batt != NULL && batt->valid && isfinite(batt->voltage_v));
    if (batt_valid && batt->voltage_v >= VP_BATT_ARM_MIN_V) {
        prearm |= VP_PREARM_BATT_OK;
    }
    if (batt_valid) {
        if (batt->voltage_v < VP_BATT_CRIT_V) {
            fs |= (VP_FS_LOW_BATT_WARN | VP_FS_LOW_BATT_CRIT);
        } else if (batt->voltage_v < VP_BATT_WARN_V) {
            fs |= VP_FS_LOW_BATT_WARN;
        }
    }

    /* 3. RC link & throttle low check */
    bool rc_ok = (rc != NULL && rc->link_ok && ((now_us - rc->timestamp_us) / 1000U) <= VP_RC_TIMEOUT_MS);
    if (rc_ok) {
        prearm |= VP_PREARM_RC_OK;
        if (isfinite(rc->throttle) && rc->throttle <= VP_THROTTLE_ARM_MAX) {
            prearm |= VP_PREARM_THROTTLE_OK;
        }
    } else {
        fs |= VP_FS_RC_LOSS;
    }

    /* 4. GCS link timeout (if GCS link has ever been seen) */
    if (ctx->gcs_link_seen && (now_ms - ctx->last_gcs_heartbeat_ms) > VP_GCS_TIMEOUT_MS) {
        fs |= VP_FS_GCS_LOSS;
    }

    /* 5. GNSS health */
    bool gnss_ok = gnss_sample_healthy(now_us, gnss);
    if (!gnss_ok) {
        fs |= VP_FS_GNSS_LOSS;
    }

    /* 6. Attitude safety limit */
    if (att != NULL && isfinite(att->roll_deg) && isfinite(att->pitch_deg)) {
        if (fabsf(att->roll_deg) > VP_MAX_SAFE_TILT_DEG || fabsf(att->pitch_deg) > VP_MAX_SAFE_TILT_DEG) {
            fs |= VP_FS_ATTITUDE_LIMIT;
        }
    }

    /* 7. Watchdog */
    if (!watchdog_tripped) {
        prearm |= VP_PREARM_WDT_OK;
    } else {
        fs |= VP_FS_WATCHDOG;
    }

    /* Critical failsafes that prevent arming */
    uint32_t blocking_fs = fs & (VP_FS_LOW_BATT_CRIT | VP_FS_RC_LOSS | VP_FS_IMU_FAULT |
                                 VP_FS_ATTITUDE_LIMIT | VP_FS_WATCHDOG | VP_FS_MISSION_ABORT);
    if (blocking_fs == 0U) {
        prearm |= VP_PREARM_NO_FS_OK;
    }

    ctx->prearm_mask = prearm;
    ctx->failsafe_flags = fs;
    ctx->latched_failsafes |= fs;

    if (ctx->arm_state == VP_ARM_EMERGENCY_STOP) {
        ctx->flight_mode = VP_MODE_EMERGENCY_STOP;
        return;
    }

    /* Transition from BOOT_INIT / PREARM_FAIL / DISARMED based on pre-arm checks */
    if (ctx->arm_state == VP_ARM_BOOT_INIT || ctx->arm_state == VP_ARM_PREARM_FAIL ||
        ctx->arm_state == VP_ARM_DISARMED) {
        ctx->arm_state = (prearm == VP_PREARM_ALL_OK) ? VP_ARM_DISARMED : VP_ARM_PREARM_FAIL;
        return;
    }

    /* While ARMED or FAILSAFE_ACTIVE, enforce failsafe responses */
    if (ctx->arm_state == VP_ARM_ARMED || ctx->arm_state == VP_ARM_FAILSAFE_ACTIVE) {
        if ((fs & (VP_FS_WATCHDOG | VP_FS_ATTITUDE_LIMIT)) != 0U) {
            ctx->arm_state = VP_ARM_EMERGENCY_STOP;
            ctx->flight_mode = VP_MODE_EMERGENCY_STOP;
            return;
        }

        if ((fs & VP_FS_IMU_FAULT) != 0U) {
            if (ctx->landed) {
                ctx->arm_state = VP_ARM_DISARMED;
            } else {
                ctx->arm_state = VP_ARM_FAILSAFE_ACTIVE;
                ctx->flight_mode = VP_MODE_LAND;
            }
            return;
        }

        if ((fs & (VP_FS_LOW_BATT_CRIT | VP_FS_RC_LOSS | VP_FS_GCS_LOSS)) != 0U) {
            ctx->arm_state = VP_ARM_FAILSAFE_ACTIVE;
            ctx->flight_mode = gnss_ok ? VP_MODE_RTL : VP_MODE_LAND;
        }

        /* GNSS failure while in GNSS-dependent mode degrades safely to ALT_HOLD/LAND */
        if (!gnss_ok && mode_requires_gnss(ctx->flight_mode)) {
            ctx->arm_state = VP_ARM_FAILSAFE_ACTIVE;
            ctx->flight_mode = VP_MODE_LAND;
        }

        /* Auto-disarm once landed in active failsafe */
        if (ctx->arm_state == VP_ARM_FAILSAFE_ACTIVE && ctx->landed &&
            (ctx->flight_mode == VP_MODE_LAND || ctx->flight_mode == VP_MODE_RTL)) {
            ctx->arm_state = (prearm == VP_PREARM_ALL_OK) ? VP_ARM_DISARMED : VP_ARM_PREARM_FAIL;
        }
    }
}

vp_status_t vp_safety_request_arm(vp_safety_ctx_t *ctx) {
    if (ctx == NULL) {
        return VP_ERR_INVALID_ARG;
    }
    if (ctx->arm_state != VP_ARM_DISARMED || ctx->prearm_mask != VP_PREARM_ALL_OK) {
        return VP_ERR_SAFETY_LOCK;
    }
    if (mode_requires_gnss(ctx->flight_mode) && (ctx->failsafe_flags & VP_FS_GNSS_LOSS) != 0U) {
        return VP_ERR_SAFETY_LOCK;
    }
    ctx->arm_state = VP_ARM_ARMED;
    return VP_OK;
}

vp_status_t vp_safety_request_disarm(vp_safety_ctx_t *ctx, bool force_emergency) {
    if (ctx == NULL) {
        return VP_ERR_INVALID_ARG;
    }
    if (ctx->arm_state == VP_ARM_EMERGENCY_STOP) {
        return VP_OK;
    }
    if (!ctx->landed && !force_emergency) {
        return VP_ERR_SAFETY_LOCK;
    }
    ctx->arm_state = (ctx->prearm_mask == VP_PREARM_ALL_OK) ? VP_ARM_DISARMED : VP_ARM_PREARM_FAIL;
    return VP_OK;
}

vp_status_t vp_safety_request_mode(vp_safety_ctx_t *ctx, vp_flight_mode_t requested_mode) {
    if (ctx == NULL) {
        return VP_ERR_INVALID_ARG;
    }
    if (ctx->arm_state == VP_ARM_EMERGENCY_STOP) {
        return VP_ERR_SAFETY_LOCK;
    }
    if (requested_mode == VP_MODE_EMERGENCY_STOP) {
        vp_safety_trigger_emergency_stop(ctx, VP_FS_MISSION_ABORT);
        return VP_OK;
    }
    if (mode_requires_gnss(requested_mode) && (ctx->failsafe_flags & VP_FS_GNSS_LOSS) != 0U) {
        return VP_ERR_SAFETY_LOCK;
    }
    ctx->flight_mode = requested_mode;
    if (ctx->arm_state == VP_ARM_FAILSAFE_ACTIVE &&
        (requested_mode == VP_MODE_MANUAL_STABILIZE || requested_mode == VP_MODE_ALT_HOLD ||
         requested_mode == VP_MODE_LAND)) {
        ctx->arm_state = VP_ARM_ARMED;
    }
    return VP_OK;
}

void vp_safety_trigger_emergency_stop(vp_safety_ctx_t *ctx, uint32_t reason_flag) {
    if (ctx == NULL) {
        return;
    }
    ctx->failsafe_flags |= reason_flag;
    ctx->latched_failsafes |= reason_flag;
    ctx->arm_state = VP_ARM_EMERGENCY_STOP;
    ctx->flight_mode = VP_MODE_EMERGENCY_STOP;
}

vp_status_t vp_safety_clear_emergency_stop(vp_safety_ctx_t *ctx) {
    if (ctx == NULL) {
        return VP_ERR_INVALID_ARG;
    }
    if (ctx->arm_state != VP_ARM_EMERGENCY_STOP) {
        return VP_ERR_STATE;
    }
    if (!ctx->landed) {
        return VP_ERR_SAFETY_LOCK;
    }
    ctx->latched_failsafes = VP_FS_NONE;
    ctx->flight_mode = VP_MODE_MANUAL_STABILIZE;
    ctx->arm_state = (ctx->prearm_mask == VP_PREARM_ALL_OK) ? VP_ARM_DISARMED : VP_ARM_PREARM_FAIL;
    return VP_OK;
}

void vp_safety_notify_gcs_heartbeat(vp_safety_ctx_t *ctx, uint32_t now_ms) {
    if (ctx == NULL) {
        return;
    }
    ctx->gcs_link_seen = true;
    ctx->last_gcs_heartbeat_ms = now_ms;
}

void vp_safety_set_landed(vp_safety_ctx_t *ctx, bool landed) {
    if (ctx != NULL) {
        ctx->landed = landed;
    }
}

bool vp_safety_motors_allowed(const vp_safety_ctx_t *ctx) {
    if (ctx == NULL) {
        return false;
    }
    return (ctx->arm_state == VP_ARM_ARMED || ctx->arm_state == VP_ARM_FAILSAFE_ACTIVE);
}
