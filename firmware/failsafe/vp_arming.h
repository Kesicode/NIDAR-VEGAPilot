#ifndef VP_ARMING_H
#define VP_ARMING_H

#include <stdbool.h>
#include <stdint.h>
#include "vp_types.h"

typedef struct {
    vp_arm_state_t arm_state;
    vp_flight_mode_t flight_mode;
    uint32_t prearm_mask;
    uint32_t failsafe_flags;
    uint32_t latched_failsafes;
    uint32_t last_gcs_heartbeat_ms;
    bool gcs_link_seen;
    bool landed;
} vp_safety_ctx_t;

void vp_safety_init(vp_safety_ctx_t *ctx);

/* Evaluates pre-arm checks & active failsafes; updates arm_state and flight_mode safely. */
void vp_safety_update(
    vp_safety_ctx_t *ctx,
    uint32_t now_ms,
    const vp_imu_sample_t *imu,
    const vp_battery_sample_t *batt,
    const vp_rc_input_t *rc,
    const vp_gnss_sample_t *gnss,
    const vp_attitude_t *att,
    bool watchdog_tripped
);

/* Explicit operator/GCS commands */
vp_status_t vp_safety_request_arm(vp_safety_ctx_t *ctx);
vp_status_t vp_safety_request_disarm(vp_safety_ctx_t *ctx, bool force_emergency);
vp_status_t vp_safety_request_mode(vp_safety_ctx_t *ctx, vp_flight_mode_t requested_mode);
void vp_safety_trigger_emergency_stop(vp_safety_ctx_t *ctx, uint32_t reason_flag);
vp_status_t vp_safety_clear_emergency_stop(vp_safety_ctx_t *ctx);
void vp_safety_notify_gcs_heartbeat(vp_safety_ctx_t *ctx, uint32_t now_ms);
void vp_safety_set_landed(vp_safety_ctx_t *ctx, bool landed);

bool vp_safety_motors_allowed(const vp_safety_ctx_t *ctx);

#endif /* VP_ARMING_H */
