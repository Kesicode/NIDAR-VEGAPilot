#include "vp_estimator_pipeline.h"
#include <stddef.h>
#include <string.h>

static bool driver_descriptor_valid(const vp_imu_driver_t *drv) {
    return (drv != NULL &&
            drv->ops != NULL &&
            drv->ctx != NULL &&
            drv->ops->read_sample != NULL);
}

static void init_empty_estimate(vp_attitude_estimate_t *est) {
    memset(est, 0, sizeof(*est));
    (void)vp_quat_identity(&est->q_ned_from_body);
    est->valid = false;
    est->heading_valid = false;
}

static void invalidate_cached_and_output(
    vp_estimator_pipeline_t *pipe,
    vp_attitude_estimate_t *est_out
) {
    pipe->latest_est.valid = false;
    pipe->latest_est.heading_valid = false;
    *est_out = pipe->latest_est;
}

vp_status_t vp_estimator_pipeline_default_config(
    vp_estimator_pipeline_config_t *cfg,
    const vp_imu_driver_t *imu_drv
) {
    if (cfg == NULL) {
        return VP_ERR_INVALID_ARG;
    }

    vp_estimator_pipeline_config_t cand;
    memset(&cand, 0, sizeof(cand));
    cand.imu_drv = imu_drv;

    vp_status_t res = vp_imu_calib_identity(&cand.imu_calib);
    if (res != VP_OK) {
        return res;
    }
    cand.imu_cfg.max_sample_age_us = VP_IMU_PROVISIONAL_MAX_AGE_US;
    cand.imu_cfg.max_abs_accel_mps2 = VP_ESTIMATOR_PROVISIONAL_MAX_ACCEL_MPS2;
    cand.imu_cfg.max_abs_gyro_rad_s = VP_ESTIMATOR_PROVISIONAL_MAX_GYRO_RAD_S;

    res = vp_mahony_default_config(&cand.mahony_cfg);
    if (res != VP_OK) {
        return res;
    }
    cand.q_init = NULL;

    *cfg = cand;
    return VP_OK;
}

vp_status_t vp_estimator_pipeline_init(
    vp_estimator_pipeline_t *pipe,
    const vp_estimator_pipeline_config_t *cfg
) {
    if (pipe == NULL || cfg == NULL || !driver_descriptor_valid(cfg->imu_drv)) {
        return VP_ERR_INVALID_ARG;
    }

    vp_estimator_pipeline_t cand;
    memset(&cand, 0, sizeof(cand));
    cand.imu_drv = cfg->imu_drv;

    vp_status_t res = vp_imu_init(&cand.imu_cond, &cfg->imu_calib, &cfg->imu_cfg);
    if (res != VP_OK) {
        return res;
    }

    res = vp_mahony_init(&cand.mahony, &cfg->mahony_cfg, cfg->q_init);
    if (res != VP_OK) {
        return res;
    }

    init_empty_estimate(&cand.latest_est);
    cand.initialized = true;
    *pipe = cand;
    return VP_OK;
}

vp_status_t vp_estimator_pipeline_step(
    vp_estimator_pipeline_t *pipe,
    uint32_t now_us,
    vp_attitude_estimate_t *est_out
) {
    if (est_out == NULL) {
        return VP_ERR_INVALID_ARG;
    }
    if (pipe == NULL || !pipe->initialized) {
        est_out->valid = false;
        est_out->heading_valid = false;
        return VP_ERR_INVALID_ARG;
    }

    pipe->stats.step_count++;

    vp_imu_sensor_si_sample_t raw_si;
    memset(&raw_si, 0, sizeof(raw_si));
    vp_status_t res = vp_imu_driver_read_sample(pipe->imu_drv, now_us, &raw_si);
    if (res != VP_OK) {
        pipe->stats.driver_error_count++;
        invalidate_cached_and_output(pipe, est_out);
        return res;
    }

    vp_imu_conditioned_t cond_out;
    memset(&cond_out, 0, sizeof(cond_out));
    res = vp_imu_process_sample(&pipe->imu_cond, &raw_si, now_us, &cond_out);
    if (res != VP_OK) {
        pipe->stats.conditioning_error_count++;
        invalidate_cached_and_output(pipe, est_out);
        return res;
    }

    vp_attitude_estimate_t est_cand = pipe->latest_est;
    res = vp_mahony_update(&pipe->mahony, &cond_out.sample, &est_cand);
    if (res != VP_OK) {
        pipe->stats.mahony_error_count++;
        invalidate_cached_and_output(pipe, est_out);
        return res;
    }

    pipe->stats.valid_count++;
    pipe->latest_est = est_cand;
    *est_out = est_cand;
    return VP_OK;
}

vp_status_t vp_estimator_pipeline_get_latest(
    const vp_estimator_pipeline_t *pipe,
    vp_attitude_estimate_t *est_out
) {
    if (pipe == NULL || !pipe->initialized || est_out == NULL) {
        return VP_ERR_INVALID_ARG;
    }
    *est_out = pipe->latest_est;
    return VP_OK;
}

vp_status_t vp_estimator_pipeline_reset(
    vp_estimator_pipeline_t *pipe,
    const vp_quat_t *q_init
) {
    if (pipe == NULL || !pipe->initialized) {
        return VP_ERR_INVALID_ARG;
    }

    /* Validate q_init and reset Mahony first so invalid q_init leaves state intact */
    vp_status_t res = vp_mahony_reset(&pipe->mahony, q_init);
    if (res != VP_OK) {
        return res;
    }

    res = vp_imu_reset(&pipe->imu_cond);
    if (res != VP_OK) {
        return res;
    }

    pipe->latest_est.valid = false;
    pipe->latest_est.heading_valid = false;
    return VP_OK;
}

vp_status_t vp_estimator_pipeline_recover_driver(
    vp_estimator_pipeline_t *pipe
) {
    if (pipe == NULL || !pipe->initialized) {
        return VP_ERR_INVALID_ARG;
    }

    pipe->latest_est.valid = false;
    pipe->latest_est.heading_valid = false;
    return vp_imu_driver_recover(pipe->imu_drv);
}

vp_status_t vp_estimator_pipeline_reset_stats(
    vp_estimator_pipeline_t *pipe
) {
    if (pipe == NULL || !pipe->initialized) {
        return VP_ERR_INVALID_ARG;
    }

    memset(&pipe->stats, 0, sizeof(pipe->stats));
    return VP_OK;
}
