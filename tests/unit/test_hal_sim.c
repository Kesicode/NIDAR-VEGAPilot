#include "vp_test.h"
#include "vp_hal.h"
#include "vp_hal_sim.h"
#include <string.h>

static bool test_auth_cb(const void *ctx) {
    const bool *allowed = (const bool *)ctx;
    return (*allowed);
}

int main(void) {
    VP_ASSERT_EQ_INT(VP_OK, vp_hal_init());
    VP_ASSERT_EQ_INT(VP_OK, vp_hal_pwm_init());

    uint16_t pwm_out[VP_MOTOR_COUNT];
    vp_hal_sim_get_motors_us(pwm_out);
    for (uint32_t i = 0U; i < VP_MOTOR_COUNT; ++i) {
        VP_ASSERT_EQ_INT(VP_PWM_DISARMED_US, pwm_out[i]);
    }

    /* 1. Fail-closed: no auth callback registered -> write rejected and outputs forced 1000 us */
    uint16_t over[VP_MOTOR_COUNT] = { 900U, 1500U, 2100U, 2500U };
    VP_ASSERT_TRUE(!vp_hal_pwm_is_authorized());
    VP_ASSERT_EQ_INT(VP_ERR_SAFETY_LOCK, vp_hal_pwm_write_us(over));
    VP_ASSERT_EQ_INT(1, vp_hal_sim_get_pwm_rejected_count());
    VP_ASSERT_EQ_INT(0, vp_hal_sim_get_pwm_write_count());
    vp_hal_sim_get_motors_us(pwm_out);
    for (uint32_t i = 0U; i < VP_MOTOR_COUNT; ++i) {
        VP_ASSERT_EQ_INT(VP_PWM_DISARMED_US, pwm_out[i]);
    }

    /* 2. Fail-closed: auth callback returns false -> write rejected */
    bool allow = false;
    vp_hal_pwm_set_auth_callback(test_auth_cb, &allow);
    VP_ASSERT_TRUE(!vp_hal_pwm_is_authorized());
    VP_ASSERT_EQ_INT(VP_ERR_SAFETY_LOCK, vp_hal_pwm_write_us(over));
    VP_ASSERT_EQ_INT(2, vp_hal_sim_get_pwm_rejected_count());

    /* 3. Authorized: PWM clamping [1000, 2000] succeeds */
    allow = true;
    VP_ASSERT_TRUE(vp_hal_pwm_is_authorized());
    VP_ASSERT_EQ_INT(VP_OK, vp_hal_pwm_write_us(over));
    VP_ASSERT_EQ_INT(1, vp_hal_sim_get_pwm_write_count());
    vp_hal_sim_get_motors_us(pwm_out);
    VP_ASSERT_EQ_INT(1000, pwm_out[0]);
    VP_ASSERT_EQ_INT(1500, pwm_out[1]);
    VP_ASSERT_EQ_INT(2000, pwm_out[2]);
    VP_ASSERT_EQ_INT(2000, pwm_out[3]);

    /* 4. Revoking authorization forces motors back to 1000 us on write attempt */
    allow = false;
    VP_ASSERT_EQ_INT(VP_ERR_SAFETY_LOCK, vp_hal_pwm_write_us(over));
    vp_hal_sim_get_motors_us(pwm_out);
    for (uint32_t i = 0U; i < VP_MOTOR_COUNT; ++i) {
        VP_ASSERT_EQ_INT(1000, pwm_out[i]);
    }

    vp_hal_pwm_disarm_all();
    vp_hal_sim_get_motors_us(pwm_out);
    for (uint32_t i = 0U; i < VP_MOTOR_COUNT; ++i) {
        VP_ASSERT_EQ_INT(1000, pwm_out[i]);
    }

    /* Time advancement */
    vp_hal_sim_advance_time_us(25000U);
    VP_ASSERT_EQ_INT(25000, vp_hal_micros());
    VP_ASSERT_EQ_INT(25, vp_hal_millis());

    /* Telemetry ring buffer write */
    const uint8_t msg[5] = { 0xFD, 0x01, 0x02, 0x03, 0x04 };
    VP_ASSERT_EQ_INT(5, vp_hal_telem_write(msg, sizeof(msg)));

    /* Watchdog kick & force trip */
    vp_hal_watchdog_kick();
    VP_ASSERT_EQ_INT(1, vp_hal_sim_get_watchdog_kicks());
    VP_ASSERT_TRUE(!vp_hal_watchdog_tripped());
    vp_hal_sim_force_watchdog_trip(true);
    VP_ASSERT_TRUE(vp_hal_watchdog_tripped());

    VP_TEST_SUMMARY("test_hal_sim");
}
