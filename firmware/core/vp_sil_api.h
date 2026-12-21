#ifndef VP_SIL_API_H
#define VP_SIL_API_H

#include <stdbool.h>
#include <stdint.h>
#include "vp_types.h"

#ifdef _WIN32
  #ifdef VEGAPILOT_SIL_BUILD_DLL
    #define VP_SIL_API __declspec(dllexport)
  #else
    #define VP_SIL_API __declspec(dllimport)
  #endif
#else
  #define VP_SIL_API
#endif

typedef struct {
    uint32_t now_us;
    uint8_t arm_state;
    uint8_t flight_mode;
    uint8_t motors_allowed;
    uint8_t saturated;
    uint32_t prearm_mask;
    uint32_t failsafe_flags;
    uint32_t latched_failsafes;
    uint32_t fast_loop_ticks;
    uint32_t supervisor_ticks;
    uint32_t heartbeat_ticks;
    uint16_t pwm_us[VP_MOTOR_COUNT];
    float motor_norm[VP_MOTOR_COUNT];
    uint32_t pwm_rejected_count;
} vp_sil_status_t;

VP_SIL_API int32_t vp_sil_init(void);
VP_SIL_API void vp_sil_step(uint32_t dt_us);

VP_SIL_API void vp_sil_set_imu(uint32_t timestamp_us, float ax, float ay, float az, float gx, float gy, float gz, bool valid);
VP_SIL_API void vp_sil_set_battery(uint32_t timestamp_us, float voltage_v, float current_a, float remaining_pct, bool valid);
VP_SIL_API void vp_sil_set_rc(uint32_t timestamp_us, float roll, float pitch, float yaw, float throttle, bool link_ok);
VP_SIL_API void vp_sil_set_gnss(uint32_t timestamp_us, double lat_deg, double lon_deg, float alt_m, uint8_t fix_type, uint8_t sats, float hdop, bool valid);
/* Explicit simulation attitude source in radians (M1/B4.0 only; replaced by B4.1 AHRS estimator) */
VP_SIL_API void vp_sil_set_attitude(uint32_t timestamp_us, float roll_rad, float pitch_rad, float yaw_rad, bool valid);
VP_SIL_API void vp_sil_set_landed(bool landed);
VP_SIL_API void vp_sil_notify_gcs_heartbeat(void);
VP_SIL_API void vp_sil_force_watchdog_trip(bool tripped);

VP_SIL_API int32_t vp_sil_command_arm(void);
VP_SIL_API int32_t vp_sil_command_disarm(bool force_emergency);
VP_SIL_API int32_t vp_sil_command_mode(uint8_t mode);
VP_SIL_API void vp_sil_command_emergency_stop(void);
VP_SIL_API int32_t vp_sil_clear_emergency_stop(void);
VP_SIL_API int32_t vp_sil_test_write_raw_pwm(uint16_t m0, uint16_t m1, uint16_t m2, uint16_t m3);

VP_SIL_API void vp_sil_get_status(vp_sil_status_t *out);

#endif /* VP_SIL_API_H */
