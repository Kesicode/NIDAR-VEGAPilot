#include "vp_test.h"
#include "vp_mixer.h"
#include <math.h>

int main(void) {
    vp_motor_output_t out;

    /* 1. Disarmed must lock all motors to 0.0 / 1000 us regardless of throttle/torque */
    VP_ASSERT_EQ_INT(VP_OK, vp_mixer_quad_x(false, 0.9f, 0.5f, -0.5f, 0.5f, &out));
    for (uint32_t i = 0U; i < VP_MOTOR_COUNT; ++i) {
        VP_ASSERT_NEAR(0.0f, out.norm[i], 1e-6);
        VP_ASSERT_EQ_INT(VP_PWM_DISARMED_US, out.pwm_us[i]);
    }

    /* 2. NaN input must force disarmed safe state and return VP_ERR_NAN */
    VP_ASSERT_EQ_INT(VP_ERR_NAN, vp_mixer_quad_x(true, NAN, 0.0f, 0.0f, 0.0f, &out));
    for (uint32_t i = 0U; i < VP_MOTOR_COUNT; ++i) {
        VP_ASSERT_EQ_INT(VP_PWM_DISARMED_US, out.pwm_us[i]);
    }

    /* 3. Armed hover baseline (equal thrust) */
    VP_ASSERT_EQ_INT(VP_OK, vp_mixer_quad_x(true, 0.5f, 0.0f, 0.0f, 0.0f, &out));
    VP_ASSERT_TRUE(!out.saturated);
    for (uint32_t i = 0U; i < VP_MOTOR_COUNT; ++i) {
        VP_ASSERT_NEAR(0.5f, out.norm[i], 1e-5);
        VP_ASSERT_EQ_INT(1500, out.pwm_us[i]);
    }

    /* 4. Roll right (+roll): left motors (1,2) > right motors (0,3) */
    VP_ASSERT_EQ_INT(VP_OK, vp_mixer_quad_x(true, 0.5f, 0.1f, 0.0f, 0.0f, &out));
    VP_ASSERT_TRUE(out.pwm_us[1] > out.pwm_us[0]);
    VP_ASSERT_TRUE(out.pwm_us[2] > out.pwm_us[3]);

    /* 5. Pitch nose up (+pitch): front motors (0,2) > rear motors (1,3) */
    VP_ASSERT_EQ_INT(VP_OK, vp_mixer_quad_x(true, 0.5f, 0.0f, 0.1f, 0.0f, &out));
    VP_ASSERT_TRUE(out.pwm_us[0] > out.pwm_us[1]);
    VP_ASSERT_TRUE(out.pwm_us[2] > out.pwm_us[3]);

    /* 6. Yaw CW (+yaw): CCW motors (0,1) > CW motors (2,3) */
    VP_ASSERT_EQ_INT(VP_OK, vp_mixer_quad_x(true, 0.5f, 0.0f, 0.0f, 0.1f, &out));
    VP_ASSERT_TRUE(out.pwm_us[0] > out.pwm_us[2]);
    VP_ASSERT_TRUE(out.pwm_us[1] > out.pwm_us[3]);

    /* 7. Desaturation near full thrust preserves roll differential */
    VP_ASSERT_EQ_INT(VP_OK, vp_mixer_quad_x(true, 0.95f, 0.2f, 0.0f, 0.0f, &out));
    VP_ASSERT_TRUE(out.saturated);
    VP_ASSERT_EQ_INT(2000, out.pwm_us[1]);
    VP_ASSERT_EQ_INT(2000, out.pwm_us[2]);
    VP_ASSERT_TRUE(out.pwm_us[1] > out.pwm_us[0]);
    for (uint32_t i = 0U; i < VP_MOTOR_COUNT; ++i) {
        VP_ASSERT_TRUE(out.pwm_us[i] >= VP_PWM_IDLE_ARMED_US && out.pwm_us[i] <= VP_PWM_MAX_US);
    }

    VP_TEST_SUMMARY("test_mixer");
}
