#ifndef VP_ESTIMATOR_PIPELINE_H
#define VP_ESTIMATOR_PIPELINE_H

#include <stdbool.h>
#include <stdint.h>
#include "vp_imu.h"
#include "vp_imu_driver.h"
#include "vp_mahony.h"
#include "vp_quat.h"
#include "vp_types.h"

/*
 * Isolated, allocation-free C99 attitude estimator pipeline:
 *   IMU Driver (vp_imu_driver_t)
 *     -> IMU Conditioning (vp_imu_state_t)
 *     -> Six-Axis Mahony AHRS (vp_mahony_state_t)
 *     -> Attitude Estimate (vp_attitude_estimate_t)
 *
 * Caller Lifecycle & Ownership Contract:
 *   - Caller owns and must initialize & configure the IMU driver
 *     (vp_imu_driver_init + vp_imu_driver_configure) BEFORE calling
 *     vp_estimator_pipeline_init().
 *   - The driver descriptor, ops table, and driver context MUST remain alive
 *     and valid for the entire lifetime of the pipeline.
 *   - q_init in vp_estimator_pipeline_config_t is borrowed only during
 *     vp_estimator_pipeline_init() and is not retained afterwards.
 *
 * Counter Semantics:
 *   - All statistics counters are uint32_t and wrap modulo 2^32 on overflow.
 */

#define VP_ESTIMATOR_PROVISIONAL_MAX_ACCEL_MPS2 160.0f
#define VP_ESTIMATOR_PROVISIONAL_MAX_GYRO_RAD_S 35.0f

typedef struct {
    const vp_imu_driver_t *imu_drv;
    vp_imu_calib_t imu_calib;
    vp_imu_config_t imu_cfg;
    vp_mahony_config_t mahony_cfg;
    const vp_quat_t *q_init; /* Borrowed during init only; NULL -> identity */
} vp_estimator_pipeline_config_t;

typedef struct {
    uint32_t step_count;
    uint32_t valid_count;
    uint32_t driver_error_count;
    uint32_t conditioning_error_count;
    uint32_t mahony_error_count;
} vp_estimator_pipeline_stats_t;

typedef struct {
    const vp_imu_driver_t *imu_drv;
    vp_imu_state_t imu_cond;
    vp_mahony_state_t mahony;
    vp_attitude_estimate_t latest_est;
    vp_estimator_pipeline_stats_t stats;
    bool initialized;
} vp_estimator_pipeline_t;

/*
 * Populate default SIL pipeline configuration using identity IMU calibration,
 * provisional conditioning limits, and default Mahony SIL parameters.
 */
vp_status_t vp_estimator_pipeline_default_config(
    vp_estimator_pipeline_config_t *cfg,
    const vp_imu_driver_t *imu_drv
);

/*
 * Initialize (or reinitialize) pipeline atomically.
 * Validates driver handle/read callback, IMU calibration/config, and Mahony config.
 * Preserves *pipe unchanged if initialization fails.
 */
vp_status_t vp_estimator_pipeline_init(
    vp_estimator_pipeline_t *pipe,
    const vp_estimator_pipeline_config_t *cfg
);

/*
 * Execute one bounded pipeline step at monotonic poll time now_us.
 * On any upstream failure: invalidates pipe->latest_est.valid and heading_valid,
 * copies cached numerical estimate with valid=false and heading_valid=false to
 * *est_out, skips downstream stages, and returns the original error code.
 */
vp_status_t vp_estimator_pipeline_step(
    vp_estimator_pipeline_t *pipe,
    uint32_t now_us,
    vp_attitude_estimate_t *est_out
);

/*
 * Retrieve cached latest estimate (including its valid and heading_valid flags).
 * Callers MUST inspect est_out->valid before consuming the estimate.
 */
vp_status_t vp_estimator_pipeline_get_latest(
    const vp_estimator_pipeline_t *pipe,
    vp_attitude_estimate_t *est_out
);

/*
 * Reset IMU conditioning and Mahony state while preserving calibration/config
 * and pipeline statistics. Invalidates cached latest_est; does NOT recover driver.
 */
vp_status_t vp_estimator_pipeline_reset(
    vp_estimator_pipeline_t *pipe,
    const vp_quat_t *q_init
);

/*
 * Explicitly invoke driver recovery without resetting conditioning or Mahony state.
 * Invalidates cached latest_est.
 * NOTE: If a physical driver resets its timestamp clock during recovery, timestamp
 * continuity must be re-established before normal processing.
 */
vp_status_t vp_estimator_pipeline_recover_driver(
    vp_estimator_pipeline_t *pipe
);

/* Reset only pipeline statistics counters without altering estimator or driver state. */
vp_status_t vp_estimator_pipeline_reset_stats(
    vp_estimator_pipeline_t *pipe
);

#endif /* VP_ESTIMATOR_PIPELINE_H */
