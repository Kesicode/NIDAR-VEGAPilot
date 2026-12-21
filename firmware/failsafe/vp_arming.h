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
    uint32_t last_gcs_heartbeat_us;
    bool gcs_link_seen;
    bool landed;
} vp_safety_ctx_t;

void vp_safety_init(vp_safety_ctx_t *ctx);

/*
 * Fast-path critical safety check (intended for 250 Hz fast loop prior to PWM write).
 * Evaluates IMU, RC, attitude, and watchdog immediately so control-loss faults cut
 * motors within <= 1 fast loop period (4 ms at 250 Hz).
 */
void vp_safety_fast_check(
    vp_safety_ctx_t *ctx,
    uint32_t now_us,
    const vp_imu_sample_t *imu,
    const vp_rc_input_t *rc,
    const vp_attitude_t *att,
    bool watchdog_tripped
);

/* Full 50 Hz safety supervisor: evaluates all sensors, battery, GNSS, GCS, and modes. */
void vp_safety_update(
    vp_safety_ctx_t *ctx,
    uint32_t now_us,
    const vp_imu_sample_t *imu,
    const vp_battery_sample_t *batt,
    const vp_rc_input_t *rc,
    const vp_gnss_sample_t *gnss,
    const vp_attitude_t *att,
    bool watchdog_tripped
);

/* Wraparound-safe timestamp freshness check (exposed for direct unit testing). */
bool vp_safety_timestamp_fresh(uint32_t now_us, uint32_t sample_us, uint32_t max_age_ms);

/* Explicit operator/GCS commands */
vp_status_t vp_safety_request_arm(vp_safety_ctx_t *ctx);
vp_status_t vp_safety_request_disarm(vp_safety_ctx_t *ctx, bool force_emergency);
vp_status_t vp_safety_request_mode(vp_safety_ctx_t *ctx, vp_flight_mode_t requested_mode);
void vp_safety_trigger_emergency_stop(vp_safety_ctx_t *ctx, uint32_t reason_flag);
vp_status_t vp_safety_clear_emergency_stop(vp_safety_ctx_t *ctx);
void vp_safety_notify_gcs_heartbeat(vp_safety_ctx_t *ctx, uint32_t now_us);
void vp_safety_set_landed(vp_safety_ctx_t *ctx, bool landed);

bool vp_safety_motors_allowed(const vp_safety_ctx_t *ctx);

#endif /* VP_ARMING_H */
