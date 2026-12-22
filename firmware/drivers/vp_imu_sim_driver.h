#ifndef VP_IMU_SIM_DRIVER_H
#define VP_IMU_SIM_DRIVER_H

#include <stdbool.h>
#include <stdint.h>
#include "vp_imu_driver.h"

/*
 * Deterministic caller-owned simulated IMU driver implementing vp_imu_driver_ops_t.
 * Produces sensor-frame SI values (does NOT apply mounting DCM or simulate flight dynamics).
 */

typedef enum {
    VP_IMU_SIM_FAULT_NONE = 0,
    VP_IMU_SIM_FAULT_NEXT_N = 1,
    VP_IMU_SIM_FAULT_RECOVERABLE = 2,
    VP_IMU_SIM_FAULT_PERSISTENT = 3
} vp_imu_sim_fault_mode_t;

typedef enum {
    VP_IMU_SIM_TS_RELATIVE_OFFSET = 0, /* out->timestamp_us = now_us - timestamp_lag_us */
    VP_IMU_SIM_TS_FIXED_OVERRIDE = 1   /* out->timestamp_us = timestamp_override_us */
} vp_imu_sim_ts_mode_t;

typedef struct {
    /* Lifecycle & status */
    bool initialized;
    bool configured;
    bool healthy;
    uint32_t actual_odr_hz;
    uint32_t comm_timeout_us;
    uint32_t comm_error_count;
    uint32_t recovery_count;
    vp_status_t last_error;

    /* Sensor-frame SI signal & bias controls */
    float accel_sensor_mps2[3];
    float gyro_sensor_rad_s[3];
    float accel_bias_sensor_mps2[3];
    float gyro_bias_sensor_rad_s[3];
    bool sample_valid;
    float temp_c;
    bool temp_valid;

    /* Timestamp controls */
    vp_imu_sim_ts_mode_t ts_mode;
    uint32_t timestamp_lag_us;
    uint32_t timestamp_override_us;

    /* Fault-injection controls */
    vp_imu_sim_fault_mode_t fault_mode;
    uint32_t fail_remaining;
    vp_status_t comm_fault_status;
    bool allow_recover_persistent;
} vp_imu_sim_ctx_t;

extern const vp_imu_driver_ops_t VP_IMU_SIM_DRIVER_OPS;

/* Bind a caller-owned vp_imu_sim_ctx_t into a generic vp_imu_driver_t handle. */
vp_status_t vp_imu_sim_bind(vp_imu_driver_t *drv, vp_imu_sim_ctx_t *ctx);

/* Simulator test-control helpers (safe to call after vp_imu_driver_init). */
void vp_imu_sim_set_signal(
    vp_imu_sim_ctx_t *ctx,
    const float accel_sensor_mps2[3],
    const float gyro_sensor_rad_s[3],
    bool sample_valid
);
void vp_imu_sim_set_bias(
    vp_imu_sim_ctx_t *ctx,
    const float accel_bias_sensor_mps2[3],
    const float gyro_bias_sensor_rad_s[3]
);
void vp_imu_sim_set_timestamp_lag(vp_imu_sim_ctx_t *ctx, uint32_t lag_us);
void vp_imu_sim_set_timestamp_override(vp_imu_sim_ctx_t *ctx, uint32_t timestamp_us);
void vp_imu_sim_inject_fault(
    vp_imu_sim_ctx_t *ctx,
    vp_imu_sim_fault_mode_t mode,
    uint32_t fail_count,
    vp_status_t fault_status,
    bool allow_recover_persistent
);
void vp_imu_sim_clear_fault(vp_imu_sim_ctx_t *ctx);

#endif /* VP_IMU_SIM_DRIVER_H */
