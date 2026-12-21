#ifndef VP_HAL_H
#define VP_HAL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "vp_types.h"

/* Initialize HAL backend. Must be called once at startup before scheduler. */
vp_status_t vp_hal_init(void);

/* Monotonic time queries */
uint32_t vp_hal_micros(void);
uint32_t vp_hal_millis(void);

/* Watchdog control */
void vp_hal_watchdog_kick(void);
bool vp_hal_watchdog_tripped(void);

/* Motor PWM outputs (safety-gated in firmware core & mixer) */
vp_status_t vp_hal_pwm_init(void);
vp_status_t vp_hal_pwm_write_us(const uint16_t pwm_us[VP_MOTOR_COUNT]);
void vp_hal_pwm_disarm_all(void);

/* Sensor & RC acquisition */
vp_status_t vp_hal_read_imu(vp_imu_sample_t *out);
vp_status_t vp_hal_read_battery(vp_battery_sample_t *out);
vp_status_t vp_hal_read_rc(vp_rc_input_t *out);
vp_status_t vp_hal_read_gnss(vp_gnss_sample_t *out);

/* Transport-independent telemetry stream */
size_t vp_hal_telem_write(const uint8_t *data, size_t len);
size_t vp_hal_telem_read(uint8_t *buf, size_t max_len);

/* Diagnostic log output */
void vp_hal_log(const char *msg);

#endif /* VP_HAL_H */
