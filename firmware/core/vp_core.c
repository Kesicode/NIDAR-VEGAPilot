#include "vp_core.h"
#include "vp_hal.h"
#include "vp_mixer.h"
#include <string.h>

static bool core_motor_auth_cb(const void *ctx) {
    const vp_safety_ctx_t *safety = (const vp_safety_ctx_t *)ctx;
    return vp_safety_motors_allowed(safety) && !vp_hal_watchdog_tripped();
}

static void task_safety_supervisor(uint32_t now_us, void *ctx) {
    vp_core_state_t *core = (vp_core_state_t *)ctx;
    if (core == NULL) {
        return;
    }

    (void)vp_hal_read_imu(&core->imu);
    (void)vp_hal_read_rc(&core->rc);
    (void)vp_hal_read_battery(&core->battery);
    (void)vp_hal_read_gnss(&core->gnss);

    vp_safety_update(
        &core->safety,
        now_us,
        &core->imu,
        &core->battery,
        &core->rc,
        &core->gnss,
        &core->attitude,
        vp_hal_watchdog_tripped()
    );

    if (!vp_safety_motors_allowed(&core->safety)) {
        vp_mixer_output_disarmed(&core->motors);
        vp_hal_pwm_disarm_all();
    }
    core->supervisor_ticks++;
}

static void task_fast_control_loop(uint32_t now_us, void *ctx) {
    vp_core_state_t *core = (vp_core_state_t *)ctx;
    if (core == NULL) {
        return;
    }

    (void)vp_hal_read_imu(&core->imu);
    (void)vp_hal_read_rc(&core->rc);

    /*
     * Fast-path safety gate (250 Hz / <= 4 ms detection latency for IMU, RC,
     * attitude, and watchdog faults) executed immediately before motor mixing/PWM.
     */
    vp_safety_fast_check(
        &core->safety,
        now_us,
        &core->imu,
        &core->rc,
        &core->attitude,
        vp_hal_watchdog_tripped()
    );

    /*
     * M1 foundation policy:
     * - Only VP_ARM_ARMED authorizes motor commands (bounded manual RC pass-through).
     * - VP_ARM_FAILSAFE_ACTIVE, VP_ARM_EMERGENCY_STOP, DISARMED, PREARM_FAIL, and
     *   BOOT_INIT strictly command disarmed outputs (1000 us / 0.0).
     * - Active closed-loop failsafe descent / RTL is deferred to M2; open-loop
     *   fixed-throttle descent is intentionally prohibited.
     */
    bool motors_allowed = vp_safety_motors_allowed(&core->safety) && !vp_hal_watchdog_tripped();
    if (!motors_allowed) {
        vp_mixer_output_disarmed(&core->motors);
        vp_hal_pwm_disarm_all();
    } else {
        float thrust = core->rc.throttle;
        float roll = core->rc.roll * 0.25f;
        float pitch = core->rc.pitch * 0.25f;
        float yaw = core->rc.yaw * 0.25f;

        vp_status_t mix_rc = vp_mixer_quad_x(true, thrust, roll, pitch, yaw, &core->motors);
        if (mix_rc != VP_OK || vp_hal_pwm_write_us(core->motors.pwm_us) != VP_OK) {
            vp_mixer_output_disarmed(&core->motors);
            vp_hal_pwm_disarm_all();
        }
    }

    if (!vp_hal_watchdog_tripped()) {
        vp_hal_watchdog_kick();
    }
    core->fast_loop_ticks++;
}

static void task_heartbeat(uint32_t now_us, void *ctx) {
    vp_core_state_t *core = (vp_core_state_t *)ctx;
    if (core == NULL) {
        return;
    }
    (void)now_us;
    core->heartbeat_ticks++;
}

vp_status_t vp_core_init(vp_core_state_t *core) {
    if (core == NULL) {
        return VP_ERR_INVALID_ARG;
    }

    memset(core, 0, sizeof(*core));
    vp_status_t st = vp_hal_init();
    if (st != VP_OK) {
        return st;
    }
    st = vp_hal_pwm_init();
    if (st != VP_OK) {
        return st;
    }

    vp_safety_init(&core->safety);
    vp_hal_pwm_set_auth_callback(core_motor_auth_cb, &core->safety);
    vp_mixer_output_disarmed(&core->motors);
    vp_scheduler_init(&core->scheduler);

    uint32_t now_us = vp_hal_micros();
    /*
     * Registration order invariant: safety_sup (index 0) MUST run before fast_ctl
     * (index 1) whenever both tasks are due on the same scheduler step, preventing
     * stale fast-loop PWM writes after a supervisor-detected fault.
     */
    st = vp_scheduler_register(&core->scheduler, "safety_sup", task_safety_supervisor, core,
                               VP_SUPERVISOR_PERIOD_US, now_us);
    if (st != VP_OK) {
        return st;
    }
    st = vp_scheduler_register(&core->scheduler, "fast_ctl", task_fast_control_loop, core,
                               VP_FAST_LOOP_PERIOD_US, now_us);
    if (st != VP_OK) {
        return st;
    }
    st = vp_scheduler_register(&core->scheduler, "heartbeat", task_heartbeat, core,
                               VP_HEARTBEAT_PERIOD_US, now_us);
    if (st != VP_OK) {
        return st;
    }

    core->initialized = true;
    return VP_OK;
}

void vp_core_step(vp_core_state_t *core, uint32_t now_us) {
    if (core == NULL || !core->initialized) {
        return;
    }
    (void)vp_scheduler_step(&core->scheduler, now_us);
}
