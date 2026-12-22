#include "vp_imu_sim_driver.h"
#include <stddef.h>
#include <string.h>

static vp_status_t sim_init(void *raw_ctx) {
    if (raw_ctx == NULL) {
        return VP_ERR_INVALID_ARG;
    }
    vp_imu_sim_ctx_t *ctx = (vp_imu_sim_ctx_t *)raw_ctx;
    memset(ctx, 0, sizeof(*ctx));
    ctx->initialized = true;
    ctx->configured = false;
    ctx->healthy = false;
    ctx->last_error = VP_OK;
    ctx->accel_sensor_mps2[2] = -9.80665f; /* Stationary level sensor-frame baseline */
    ctx->sample_valid = true;
    ctx->ts_mode = VP_IMU_SIM_TS_RELATIVE_OFFSET;
    ctx->comm_fault_status = VP_ERR_TIMEOUT;
    return VP_OK;
}

static vp_status_t sim_configure(void *raw_ctx, const vp_imu_driver_cfg_t *cfg) {
    if (raw_ctx == NULL || cfg == NULL) {
        return VP_ERR_INVALID_ARG;
    }
    vp_imu_sim_ctx_t *ctx = (vp_imu_sim_ctx_t *)raw_ctx;
    if (!ctx->initialized) {
        return VP_ERR_STATE;
    }
    if (cfg->requested_odr_hz == 0U || cfg->comm_timeout_us == 0U) {
        ctx->last_error = VP_ERR_INVALID_ARG;
        return VP_ERR_INVALID_ARG;
    }
    ctx->actual_odr_hz = cfg->requested_odr_hz;
    ctx->comm_timeout_us = cfg->comm_timeout_us;
    ctx->configured = true;
    ctx->healthy = (ctx->fault_mode == VP_IMU_SIM_FAULT_NONE);
    ctx->last_error = VP_OK;
    return VP_OK;
}

static vp_status_t sim_read_sample(
    void *raw_ctx,
    uint32_t now_us,
    vp_imu_sensor_si_sample_t *out
) {
    if (raw_ctx == NULL || out == NULL) {
        return VP_ERR_INVALID_ARG;
    }
    vp_imu_sim_ctx_t *ctx = (vp_imu_sim_ctx_t *)raw_ctx;
    if (!ctx->initialized || !ctx->configured) {
        out->valid = false;
        out->temp_valid = false;
        ctx->last_error = VP_ERR_STATE;
        return VP_ERR_STATE;
    }

    if (ctx->fault_mode != VP_IMU_SIM_FAULT_NONE) {
        vp_status_t err = (ctx->comm_fault_status != VP_OK) ? ctx->comm_fault_status : VP_ERR_TIMEOUT;
        bool fail_now = true;
        if (ctx->fault_mode == VP_IMU_SIM_FAULT_NEXT_N) {
            if (ctx->fail_remaining > 0U) {
                ctx->fail_remaining--;
                if (ctx->fail_remaining == 0U) {
                    ctx->fault_mode = VP_IMU_SIM_FAULT_NONE;
                }
            } else {
                ctx->fault_mode = VP_IMU_SIM_FAULT_NONE;
                fail_now = false;
            }
        }
        if (fail_now) {
            out->valid = false;
            out->temp_valid = false;
            ctx->comm_error_count++;
            ctx->healthy = false;
            ctx->last_error = err;
            return err;
        }
    }

    uint32_t sample_ts = (ctx->ts_mode == VP_IMU_SIM_TS_FIXED_OVERRIDE)
        ? ctx->timestamp_override_us
        : (now_us - ctx->timestamp_lag_us);

    out->timestamp_us = sample_ts;
    for (size_t i = 0U; i < 3U; ++i) {
        out->accel_sensor_mps2[i] = ctx->accel_sensor_mps2[i] + ctx->accel_bias_sensor_mps2[i];
        out->gyro_sensor_rad_s[i] = ctx->gyro_sensor_rad_s[i] + ctx->gyro_bias_sensor_rad_s[i];
    }
    out->valid = ctx->sample_valid;
    out->temp_c = ctx->temp_valid ? ctx->temp_c : 0.0f;
    out->temp_valid = ctx->temp_valid;

    ctx->healthy = true;
    ctx->last_error = VP_OK;
    return VP_OK;
}

static vp_status_t sim_get_status(const void *raw_ctx, vp_imu_driver_status_t *out) {
    if (raw_ctx == NULL || out == NULL) {
        return VP_ERR_INVALID_ARG;
    }
    const vp_imu_sim_ctx_t *ctx = (const vp_imu_sim_ctx_t *)raw_ctx;
    out->initialized = ctx->initialized;
    out->configured = ctx->configured;
    out->healthy = ctx->healthy;
    out->actual_odr_hz = ctx->configured ? ctx->actual_odr_hz : 0U;
    out->comm_error_count = ctx->comm_error_count;
    out->recovery_count = ctx->recovery_count;
    out->last_error = ctx->last_error;
    return VP_OK;
}

static vp_status_t sim_recover(void *raw_ctx) {
    if (raw_ctx == NULL) {
        return VP_ERR_INVALID_ARG;
    }
    vp_imu_sim_ctx_t *ctx = (vp_imu_sim_ctx_t *)raw_ctx;
    if (!ctx->initialized) {
        return VP_ERR_STATE;
    }
    if (ctx->fault_mode == VP_IMU_SIM_FAULT_PERSISTENT && !ctx->allow_recover_persistent) {
        ctx->healthy = false;
        ctx->last_error = VP_ERR_STATE;
        return VP_ERR_STATE;
    }
    ctx->fault_mode = VP_IMU_SIM_FAULT_NONE;
    ctx->fail_remaining = 0U;
    ctx->healthy = ctx->configured;
    ctx->recovery_count++;
    ctx->last_error = VP_OK;
    return VP_OK;
}

const vp_imu_driver_ops_t VP_IMU_SIM_DRIVER_OPS = {
    sim_init,
    sim_configure,
    sim_read_sample,
    sim_get_status,
    sim_recover
};

vp_status_t vp_imu_sim_bind(vp_imu_driver_t *drv, vp_imu_sim_ctx_t *ctx) {
    if (drv == NULL || ctx == NULL) {
        return VP_ERR_INVALID_ARG;
    }
    drv->ops = &VP_IMU_SIM_DRIVER_OPS;
    drv->ctx = ctx;
    return VP_OK;
}

void vp_imu_sim_set_signal(
    vp_imu_sim_ctx_t *ctx,
    const float accel_sensor_mps2[3],
    const float gyro_sensor_rad_s[3],
    bool sample_valid
) {
    if (ctx == NULL) {
        return;
    }
    if (accel_sensor_mps2 != NULL) {
        ctx->accel_sensor_mps2[0] = accel_sensor_mps2[0];
        ctx->accel_sensor_mps2[1] = accel_sensor_mps2[1];
        ctx->accel_sensor_mps2[2] = accel_sensor_mps2[2];
    }
    if (gyro_sensor_rad_s != NULL) {
        ctx->gyro_sensor_rad_s[0] = gyro_sensor_rad_s[0];
        ctx->gyro_sensor_rad_s[1] = gyro_sensor_rad_s[1];
        ctx->gyro_sensor_rad_s[2] = gyro_sensor_rad_s[2];
    }
    ctx->sample_valid = sample_valid;
}

void vp_imu_sim_set_bias(
    vp_imu_sim_ctx_t *ctx,
    const float accel_bias_sensor_mps2[3],
    const float gyro_bias_sensor_rad_s[3]
) {
    if (ctx == NULL) {
        return;
    }
    if (accel_bias_sensor_mps2 != NULL) {
        ctx->accel_bias_sensor_mps2[0] = accel_bias_sensor_mps2[0];
        ctx->accel_bias_sensor_mps2[1] = accel_bias_sensor_mps2[1];
        ctx->accel_bias_sensor_mps2[2] = accel_bias_sensor_mps2[2];
    }
    if (gyro_bias_sensor_rad_s != NULL) {
        ctx->gyro_bias_sensor_rad_s[0] = gyro_bias_sensor_rad_s[0];
        ctx->gyro_bias_sensor_rad_s[1] = gyro_bias_sensor_rad_s[1];
        ctx->gyro_bias_sensor_rad_s[2] = gyro_bias_sensor_rad_s[2];
    }
}

void vp_imu_sim_set_timestamp_lag(vp_imu_sim_ctx_t *ctx, uint32_t lag_us) {
    if (ctx == NULL) {
        return;
    }
    ctx->ts_mode = VP_IMU_SIM_TS_RELATIVE_OFFSET;
    ctx->timestamp_lag_us = lag_us;
}

void vp_imu_sim_set_timestamp_override(vp_imu_sim_ctx_t *ctx, uint32_t timestamp_us) {
    if (ctx == NULL) {
        return;
    }
    ctx->ts_mode = VP_IMU_SIM_TS_FIXED_OVERRIDE;
    ctx->timestamp_override_us = timestamp_us;
}

void vp_imu_sim_inject_fault(
    vp_imu_sim_ctx_t *ctx,
    vp_imu_sim_fault_mode_t mode,
    uint32_t fail_count,
    vp_status_t fault_status,
    bool allow_recover_persistent
) {
    if (ctx == NULL) {
        return;
    }
    ctx->fault_mode = mode;
    ctx->fail_remaining = fail_count;
    ctx->comm_fault_status = fault_status;
    ctx->allow_recover_persistent = allow_recover_persistent;
}

void vp_imu_sim_clear_fault(vp_imu_sim_ctx_t *ctx) {
    if (ctx == NULL) {
        return;
    }
    ctx->fault_mode = VP_IMU_SIM_FAULT_NONE;
    ctx->fail_remaining = 0U;
    ctx->allow_recover_persistent = false;
    ctx->healthy = ctx->configured;
    ctx->last_error = VP_OK;
}
