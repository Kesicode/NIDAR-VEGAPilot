#include "vp_sil_api.h"
#include "vp_core.h"
#include "vp_hal.h"
#include "vp_hal_sim.h"
#include "vp_mixer.h"
#include <string.h>

static vp_core_state_t g_sil_core;

VP_SIL_API int32_t vp_sil_init(void) {
    return (int32_t)vp_core_init(&g_sil_core);
}

VP_SIL_API void vp_sil_step(uint32_t dt_us) {
    vp_hal_sim_advance_time_us(dt_us);
    vp_core_step(&g_sil_core, vp_hal_micros());
}

VP_SIL_API void vp_sil_set_imu(uint32_t timestamp_us, float ax, float ay, float az,
                               float gx, float gy, float gz, bool valid) {
    vp_imu_sample_t s;
    s.timestamp_us = timestamp_us;
    s.accel_mps2[0] = ax;
    s.accel_mps2[1] = ay;
    s.accel_mps2[2] = az;
    s.gyro_rps[0] = gx;
    s.gyro_rps[1] = gy;
    s.gyro_rps[2] = gz;
    s.valid = valid;
    vp_hal_sim_set_imu(&s);
}

VP_SIL_API void vp_sil_set_battery(uint32_t timestamp_us, float voltage_v, float current_a,
                                   float remaining_pct, bool valid) {
    vp_battery_sample_t b;
    b.timestamp_us = timestamp_us;
    b.voltage_v = voltage_v;
    b.current_a = current_a;
    b.remaining_pct = remaining_pct;
    b.valid = valid;
    vp_hal_sim_set_battery(&b);
}

VP_SIL_API void vp_sil_set_rc(uint32_t timestamp_us, float roll, float pitch, float yaw,
                              float throttle, bool link_ok) {
    vp_rc_input_t rc;
    rc.timestamp_us = timestamp_us;
    rc.roll = roll;
    rc.pitch = pitch;
    rc.yaw = yaw;
    rc.throttle = throttle;
    rc.link_ok = link_ok;
    vp_hal_sim_set_rc(&rc);
}

VP_SIL_API void vp_sil_set_gnss(uint32_t timestamp_us, double lat_deg, double lon_deg,
                                float alt_m, uint8_t fix_type, uint8_t sats,
                                float hdop, bool valid) {
    vp_gnss_sample_t g;
    g.timestamp_us = timestamp_us;
    g.lat_deg = lat_deg;
    g.lon_deg = lon_deg;
    g.alt_m = alt_m;
    g.fix_type = fix_type;
    g.satellites = sats;
    g.hdop = hdop;
    g.valid = valid;
    vp_hal_sim_set_gnss(&g);
}

VP_SIL_API void vp_sil_set_attitude(uint32_t timestamp_us, float roll_deg, float pitch_deg,
                                    float yaw_deg, bool valid) {
    g_sil_core.attitude.timestamp_us = timestamp_us;
    g_sil_core.attitude.roll_deg = roll_deg;
    g_sil_core.attitude.pitch_deg = pitch_deg;
    g_sil_core.attitude.yaw_deg = yaw_deg;
    g_sil_core.attitude.valid = valid;
}

VP_SIL_API void vp_sil_set_attitude_hint(float roll_deg, float pitch_deg, float yaw_deg) {
    vp_sil_set_attitude(vp_hal_micros(), roll_deg, pitch_deg, yaw_deg, true);
}

VP_SIL_API void vp_sil_set_landed(bool landed) {
    vp_safety_set_landed(&g_sil_core.safety, landed);
}

VP_SIL_API void vp_sil_notify_gcs_heartbeat(void) {
    vp_safety_notify_gcs_heartbeat(&g_sil_core.safety, vp_hal_millis());
}

VP_SIL_API void vp_sil_force_watchdog_trip(bool tripped) {
    vp_hal_sim_force_watchdog_trip(tripped);
}

VP_SIL_API int32_t vp_sil_command_arm(void) {
    return (int32_t)vp_safety_request_arm(&g_sil_core.safety);
}

VP_SIL_API int32_t vp_sil_command_disarm(bool force_emergency) {
    return (int32_t)vp_safety_request_disarm(&g_sil_core.safety, force_emergency);
}

VP_SIL_API int32_t vp_sil_command_mode(uint8_t mode) {
    return (int32_t)vp_safety_request_mode(&g_sil_core.safety, (vp_flight_mode_t)mode);
}

VP_SIL_API void vp_sil_command_emergency_stop(void) {
    vp_safety_trigger_emergency_stop(&g_sil_core.safety, VP_FS_MISSION_ABORT);
    vp_mixer_output_disarmed(&g_sil_core.motors);
    vp_hal_pwm_disarm_all();
}

VP_SIL_API int32_t vp_sil_clear_emergency_stop(void) {
    return (int32_t)vp_safety_clear_emergency_stop(&g_sil_core.safety);
}

VP_SIL_API int32_t vp_sil_test_write_raw_pwm(uint16_t m0, uint16_t m1, uint16_t m2, uint16_t m3) {
    const uint16_t raw[VP_MOTOR_COUNT] = { m0, m1, m2, m3 };
    return (int32_t)vp_hal_pwm_write_us(raw);
}

VP_SIL_API void vp_sil_get_status(vp_sil_status_t *out) {
    if (out == NULL) {
        return;
    }
    memset(out, 0, sizeof(*out));
    out->now_us = vp_hal_micros();
    out->arm_state = (uint8_t)g_sil_core.safety.arm_state;
    out->flight_mode = (uint8_t)g_sil_core.safety.flight_mode;
    out->motors_allowed = vp_safety_motors_allowed(&g_sil_core.safety) ? 1U : 0U;
    out->saturated = g_sil_core.motors.saturated ? 1U : 0U;
    out->prearm_mask = g_sil_core.safety.prearm_mask;
    out->failsafe_flags = g_sil_core.safety.failsafe_flags;
    out->latched_failsafes = g_sil_core.safety.latched_failsafes;
    out->fast_loop_ticks = g_sil_core.fast_loop_ticks;
    out->supervisor_ticks = g_sil_core.supervisor_ticks;
    out->heartbeat_ticks = g_sil_core.heartbeat_ticks;
    vp_hal_sim_get_motors_us(out->pwm_us);
    for (uint32_t i = 0U; i < VP_MOTOR_COUNT; ++i) {
        out->motor_norm[i] = g_sil_core.motors.norm[i];
    }
    out->pwm_rejected_count = vp_hal_sim_get_pwm_rejected_count();
}
