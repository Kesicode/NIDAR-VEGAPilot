#ifndef VP_IMU_H
#define VP_IMU_H

#include <stdbool.h>
#include <stdint.h>
#include "vp_types.h"

/*
 * Provisional default maximum IMU sample age in microseconds (20 ms).
 * NOTE: Not a hardware-validated failsafe threshold; configurable via
 * vp_imu_config_t.max_sample_age_us.
 */
#define VP_IMU_PROVISIONAL_MAX_AGE_US  20000U

/* Mounting DCM validation tolerances */
#define VP_IMU_DCM_ORTHO_TOL           1e-4f
#define VP_IMU_DCM_DET_TOL             1e-4f

/*
 * Hardware-agnostic sensor-frame SI IMU sample.
 * Contains values ALREADY scaled to SI units by a device driver or simulator,
 * expressed in the sensor's native axes (prior to calibration and FRD mounting).
 *
 * Deferred items (not implemented in B4.2a):
 *   - Lever-arm compensation (requires physical CoM-to-IMU offset r_imu).
 *   - Digital low-pass filtering (requires confirmed IMU ODR & bandwidth).
 */
typedef struct {
    uint32_t timestamp_us;
    float accel_sensor_mps2[3];
    float gyro_sensor_rad_s[3];
    bool valid;
    float temp_c;      /* Optional temperature (deg C); valid iff temp_valid == true */
    bool temp_valid;
} vp_imu_sensor_si_sample_t;

/*
 * Sensor-frame calibration parameters and sensor-to-body FRD mounting DCM:
 *   accel_cal_sensor[i] = (accel_sensor[i] - accel_bias_sensor_mps2[i]) * accel_scale[i]
 *   gyro_cal_sensor[i]  =  gyro_sensor[i]  - gyro_bias_sensor_rad_s[i]
 *   accel_body          = sensor_to_body_dcm * accel_cal_sensor
 *   gyro_body           = sensor_to_body_dcm * gyro_cal_sensor
 */
typedef struct {
    float accel_bias_sensor_mps2[3];
    float accel_scale[3];
    float gyro_bias_sensor_rad_s[3];
    float sensor_to_body_dcm[3][3];
} vp_imu_calib_t;

/* Configurable timing and physical-limit checks (no device full-scale assumed). */
typedef struct {
    uint32_t max_sample_age_us;
    float max_abs_accel_mps2;
    float max_abs_gyro_rad_s;
} vp_imu_config_t;

/* Conditioning health counters. Value-only stuck detection is deferred. */
typedef struct {
    uint32_t accepted_count;
    uint32_t invalid_count;
    uint32_t stale_count;
    uint32_t timestamp_order_error_count;
    uint32_t calib_error_count;
} vp_imu_health_t;

/* Conditioned Body FRD output wrapping the existing vp_imu_sample_t contract. */
typedef struct {
    vp_imu_sample_t sample;
    float temp_c;
    bool temp_valid;
    uint32_t seq;
    uint32_t dt_us;
    bool dt_valid;
} vp_imu_conditioned_t;

typedef struct {
    vp_imu_calib_t calib;
    vp_imu_config_t cfg;
    vp_imu_health_t health;
    uint32_t last_timestamp_us;
    uint32_t seq;
    bool has_last_timestamp;
    bool initialized;
} vp_imu_state_t;

/* Populate an identity mounting DCM, zero biases, and unit accel scales. */
vp_status_t vp_imu_calib_identity(vp_imu_calib_t *calib);

/* Validate calibration scales (> 0, finite), biases (finite), and proper SO(3) DCM. */
vp_status_t vp_imu_validate_calib(const vp_imu_calib_t *calib);

/* Initialize conditioning state with validated calibration and configuration. */
vp_status_t vp_imu_init(
    vp_imu_state_t *st,
    const vp_imu_calib_t *calib,
    const vp_imu_config_t *cfg
);

/* Reset timestamp tracking and health counters while retaining calibration/config. */
vp_status_t vp_imu_reset(vp_imu_state_t *st);

/*
 * Apply sensor-frame calibration and mounting DCM to produce Body FRD SI vectors.
 * Does not modify output arrays if validation fails.
 */
vp_status_t vp_imu_apply_calib_and_mount(
    const vp_imu_calib_t *calib,
    const float accel_sensor_mps2[3],
    const float gyro_sensor_rad_s[3],
    float accel_body_out[3],
    float gyro_body_out[3]
);

/*
 * Validate, calibrate, mount-rotate, and timestamp-check one sensor-frame SI sample.
 * On failure: returns error, sets out->sample.valid = false and out->dt_valid = false
 * (if out != NULL), preserves out->sample measurement arrays, and preserves internal
 * timestamp/seq state.
 */
vp_status_t vp_imu_process_sample(
    vp_imu_state_t *st,
    const vp_imu_sensor_si_sample_t *in,
    uint32_t now_us,
    vp_imu_conditioned_t *out
);

#endif /* VP_IMU_H */
