#ifndef VP_IMU_DRIVER_H
#define VP_IMU_DRIVER_H

#include <stdbool.h>
#include <stdint.h>
#include "vp_imu.h"
#include "vp_types.h"

/*
 * Generic hardware-independent IMU device driver contract.
 *
 * Layering:
 *   [Hardware or Simulated IMU Driver] -> vp_imu_sensor_si_sample_t (sensor frame SI)
 *                                      -> vp_imu_process_sample()   (Body FRD + calib)
 *
 * Timing / Timestamp Contract:
 *   - now_us passed to read_sample() is the caller's monotonic poll/request time.
 *   - out->timestamp_us is the measurement acquisition time (not automatically now_us).
 *   - Future physical drivers MUST document how acquisition time is captured or
 *     estimated and its timing uncertainty.
 *
 * Restrictions:
 *   - Caller-owned static context (void *ctx); zero dynamic allocation.
 *   - Non-blocking and bounded; suitable for scheduler polling.
 *   - Does not apply sensor_to_body_dcm (responsibility of vp_imu conditioning).
 */

typedef struct {
    bool initialized;
    bool configured;
    bool healthy;
    uint32_t actual_odr_hz; /* 0 if unconfigured or unknown */
    uint32_t comm_error_count;
    uint32_t recovery_count;
    vp_status_t last_error;
} vp_imu_driver_status_t;

typedef struct {
    uint32_t requested_odr_hz;
    uint32_t comm_timeout_us;
} vp_imu_driver_cfg_t;

typedef struct {
    vp_status_t (*init)(void *ctx);
    vp_status_t (*configure)(void *ctx, const vp_imu_driver_cfg_t *cfg);
    vp_status_t (*read_sample)(void *ctx, uint32_t now_us, vp_imu_sensor_si_sample_t *out);
    vp_status_t (*get_status)(const void *ctx, vp_imu_driver_status_t *out);
    vp_status_t (*recover)(void *ctx);
} vp_imu_driver_ops_t;

typedef struct {
    const vp_imu_driver_ops_t *ops;
    void *ctx;
} vp_imu_driver_t;

/* Wrapper functions validating handle, ops table, callbacks, and output pointers. */
vp_status_t vp_imu_driver_init(const vp_imu_driver_t *drv);
vp_status_t vp_imu_driver_configure(const vp_imu_driver_t *drv, const vp_imu_driver_cfg_t *cfg);
vp_status_t vp_imu_driver_read_sample(
    const vp_imu_driver_t *drv,
    uint32_t now_us,
    vp_imu_sensor_si_sample_t *out
);
vp_status_t vp_imu_driver_get_status(
    const vp_imu_driver_t *drv,
    vp_imu_driver_status_t *out
);
vp_status_t vp_imu_driver_recover(const vp_imu_driver_t *drv);

#endif /* VP_IMU_DRIVER_H */
