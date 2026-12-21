#include "vp_mixer.h"
#include <math.h>
#include <stddef.h>

static float clamp_f32(float v, float lo, float hi) {
    if (v < lo) {
        return lo;
    }
    if (v > hi) {
        return hi;
    }
    return v;
}

void vp_mixer_output_disarmed(vp_motor_output_t *out) {
    if (out == NULL) {
        return;
    }
    for (uint32_t i = 0U; i < VP_MOTOR_COUNT; ++i) {
        out->norm[i] = 0.0f;
        out->pwm_us[i] = VP_PWM_DISARMED_US;
    }
    out->saturated = false;
}

vp_status_t vp_mixer_quad_x(
    bool armed,
    float thrust,
    float roll,
    float pitch,
    float yaw,
    vp_motor_output_t *out
) {
    if (out == NULL) {
        return VP_ERR_INVALID_ARG;
    }

    /* Fail-safe default: any non-armed state forces strict disarmed PWM */
    if (!armed) {
        vp_mixer_output_disarmed(out);
        return VP_OK;
    }

    if (!isfinite(thrust) || !isfinite(roll) || !isfinite(pitch) || !isfinite(yaw)) {
        vp_mixer_output_disarmed(out);
        return VP_ERR_NAN;
    }

    float t = clamp_f32(thrust, 0.0f, 1.0f);
    float r = clamp_f32(roll, -1.0f, 1.0f);
    float p = clamp_f32(pitch, -1.0f, 1.0f);
    float y = clamp_f32(yaw, -1.0f, 1.0f);

    float m[VP_MOTOR_COUNT];
    m[0] = t - r + p + y; /* Front-Right (CCW) */
    m[1] = t + r - p + y; /* Rear-Left   (CCW) */
    m[2] = t + r + p - y; /* Front-Left  (CW)  */
    m[3] = t - r - p - y; /* Rear-Right  (CW)  */

    float min_m = m[0];
    float max_m = m[0];
    for (uint32_t i = 1U; i < VP_MOTOR_COUNT; ++i) {
        if (m[i] < min_m) {
            min_m = m[i];
        }
        if (m[i] > max_m) {
            max_m = m[i];
        }
    }

    bool saturated = false;
    /* Collective thrust desaturation shift preserves differential roll/pitch authority */
    if (max_m > 1.0f) {
        float shift = max_m - 1.0f;
        for (uint32_t i = 0U; i < VP_MOTOR_COUNT; ++i) {
            m[i] -= shift;
        }
        saturated = true;
    }
    if (min_m < 0.0f && max_m <= 1.0f) {
        float boost = -min_m;
        float headroom = 1.0f - max_m;
        if (boost > headroom) {
            boost = headroom;
        }
        for (uint32_t i = 0U; i < VP_MOTOR_COUNT; ++i) {
            m[i] += boost;
        }
        saturated = true;
    }

    for (uint32_t i = 0U; i < VP_MOTOR_COUNT; ++i) {
        if (m[i] < 0.0f || m[i] > 1.0f) {
            saturated = true;
        }
        float norm = clamp_f32(m[i], VP_ARMED_IDLE_NORM, 1.0f);
        out->norm[i] = norm;
        float pwm_f = (float)VP_PWM_MIN_US + norm * (float)(VP_PWM_MAX_US - VP_PWM_MIN_US);
        uint32_t pwm_u = (uint32_t)(pwm_f + 0.5f);
        if (pwm_u < VP_PWM_IDLE_ARMED_US) {
            pwm_u = VP_PWM_IDLE_ARMED_US;
        } else if (pwm_u > VP_PWM_MAX_US) {
            pwm_u = VP_PWM_MAX_US;
        }
        out->pwm_us[i] = (uint16_t)pwm_u;
    }

    out->saturated = saturated;
    return VP_OK;
}
