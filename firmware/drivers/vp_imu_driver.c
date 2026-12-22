#include "vp_imu_driver.h"
#include <stddef.h>
#include <string.h>

static bool driver_handle_valid(const vp_imu_driver_t *drv) {
    return (drv != NULL && drv->ops != NULL && drv->ctx != NULL);
}

vp_status_t vp_imu_driver_init(const vp_imu_driver_t *drv) {
    if (!driver_handle_valid(drv) || drv->ops->init == NULL) {
        return VP_ERR_INVALID_ARG;
    }
    return drv->ops->init(drv->ctx);
}

vp_status_t vp_imu_driver_configure(const vp_imu_driver_t *drv, const vp_imu_driver_cfg_t *cfg) {
    if (!driver_handle_valid(drv) || drv->ops->configure == NULL || cfg == NULL) {
        return VP_ERR_INVALID_ARG;
    }
    return drv->ops->configure(drv->ctx, cfg);
}

vp_status_t vp_imu_driver_read_sample(
    const vp_imu_driver_t *drv,
    uint32_t now_us,
    vp_imu_sensor_si_sample_t *out
) {
    if (out != NULL) {
        out->valid = false;
        out->temp_valid = false;
    }
    if (!driver_handle_valid(drv) || drv->ops->read_sample == NULL || out == NULL) {
        return VP_ERR_INVALID_ARG;
    }

    vp_imu_sensor_si_sample_t cand;
    memset(&cand, 0, sizeof(cand));
    cand.valid = false;
    cand.temp_valid = false;

    vp_status_t res = drv->ops->read_sample(drv->ctx, now_us, &cand);
    if (res == VP_OK) {
        *out = cand;
    } else {
        out->valid = false;
        out->temp_valid = false;
    }
    return res;
}

vp_status_t vp_imu_driver_get_status(
    const vp_imu_driver_t *drv,
    vp_imu_driver_status_t *out
) {
    if (!driver_handle_valid(drv) || drv->ops->get_status == NULL || out == NULL) {
        return VP_ERR_INVALID_ARG;
    }

    vp_imu_driver_status_t cand;
    memset(&cand, 0, sizeof(cand));

    vp_status_t res = drv->ops->get_status(drv->ctx, &cand);
    if (res == VP_OK) {
        *out = cand;
    }
    return res;
}

vp_status_t vp_imu_driver_recover(const vp_imu_driver_t *drv) {
    if (!driver_handle_valid(drv) || drv->ops->recover == NULL) {
        return VP_ERR_INVALID_ARG;
    }
    return drv->ops->recover(drv->ctx);
}
