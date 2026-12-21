#ifndef VP_CORE_H
#define VP_CORE_H

#include <stdint.h>
#include "vp_arming.h"
#include "vp_scheduler.h"
#include "vp_types.h"

typedef struct {
    vp_scheduler_t scheduler;
    vp_safety_ctx_t safety;
    vp_imu_sample_t imu;
    vp_battery_sample_t battery;
    vp_rc_input_t rc;
    vp_gnss_sample_t gnss;
    vp_attitude_t attitude;
    vp_motor_output_t motors;
    uint32_t fast_loop_ticks;
    uint32_t supervisor_ticks;
    uint32_t heartbeat_ticks;
    bool initialized;
} vp_core_state_t;

vp_status_t vp_core_init(vp_core_state_t *core);
void vp_core_step(vp_core_state_t *core, uint32_t now_us);

#endif /* VP_CORE_H */
