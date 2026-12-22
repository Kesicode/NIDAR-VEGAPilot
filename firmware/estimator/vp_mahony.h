#ifndef VP_MAHONY_H
#define VP_MAHONY_H

#include <stdbool.h>
#include <stdint.h>
#include "vp_quat.h"
#include "vp_types.h"

/*
 * Six-axis Mahony AHRS estimator (gyro + accelerometer only).
 *
 * Conventions (frozen in INTERFACE_CONTRACTS.md):
 *   - q_ned_from_body: scalar-first (w, x, y, z) rotating Body FRD -> World NED.
 *   - Gravity in NED: [0, 0, +9.80665] m/s^2; stationary level accel: [0, 0, -9.80665].
 *   - Internal angles in radians, angular rates in rad/s.
 *   - heading_valid is ALWAYS false for 6-axis IMU operation (no magnetometer).
 *
 * All state is caller-owned and statically allocated (zero heap allocation).
 */

#define VP_MAHONY_GRAVITY_MPS2 9.80665f

typedef struct {
    uint32_t timestamp_us;
    vp_quat_t q_ned_from_body;
    float roll_rad;
    float pitch_rad;
    float yaw_rad;
    float rate_rad_s[3]; /* Bias-corrected Body FRD rate: gyro_measured - gyro_bias */
    bool valid;
    bool heading_valid;  /* Always false for 6-axis IMU without external heading aid */
} vp_attitude_estimate_t;

typedef struct {
    float kp;
    float ki;
    float max_gyro_bias_rad_s;
    float min_dt_s;
    float max_dt_s;
    float accel_min_norm_mps2;
    float accel_max_norm_mps2;
} vp_mahony_config_t;

typedef struct {
    uint32_t update_count;
    uint32_t accel_used_count;
    uint32_t accel_gated_count;
    uint32_t invalid_input_count;
    uint32_t dt_error_count;
    uint32_t recovery_count;
} vp_mahony_health_t;

typedef struct {
    vp_mahony_config_t cfg;
    vp_quat_t q_ned_from_body;
    vp_vec3_t gyro_bias_rad_s;
    vp_mahony_health_t health;
    uint32_t last_timestamp_us;
    bool has_last_timestamp;
    bool faulted;
    bool initialized;
} vp_mahony_state_t;

/*
 * Populate provisional SIL starting configuration:
 *   kp = 2.0f, ki = 0.05f, max_gyro_bias_rad_s = 0.5f,
 *   min_dt_s = 0.0005f, max_dt_s = 0.020f,
 *   accel_min_norm_mps2 = 0.7f * 9.80665f, accel_max_norm_mps2 = 1.3f * 9.80665f.
 * Not hardware- or flight-tuned.
 */
vp_status_t vp_mahony_default_config(vp_mahony_config_t *cfg);

/*
 * Initialize Mahony estimator with validated config and optional q_init
 * (identity if q_init == NULL). Preserves *st unchanged if validation fails.
 */
vp_status_t vp_mahony_init(
    vp_mahony_state_t *st,
    const vp_mahony_config_t *cfg,
    const vp_quat_t *q_init
);

/* Reset quaternion, gyro bias, timestamp tracking, and health counters. */
vp_status_t vp_mahony_reset(vp_mahony_state_t *st, const vp_quat_t *q_init);

/*
 * Update Mahony estimator with one validated Body FRD IMU sample.
 * On failure: preserves q and gyro_bias, sets out->valid = false and
 * out->heading_valid = false (if out != NULL), and returns the error code.
 * On dt_s > max_dt_s: re-anchors last_timestamp_us and returns VP_ERR_TIMEOUT.
 */
vp_status_t vp_mahony_update(
    vp_mahony_state_t *st,
    const vp_imu_sample_t *imu,
    vp_attitude_estimate_t *out
);

/* Convert vp_attitude_estimate_t to legacy M1 vp_attitude_t (radians). */
vp_status_t vp_mahony_to_attitude_t(
    const vp_attitude_estimate_t *est,
    vp_attitude_t *out
);

#endif /* VP_MAHONY_H */
