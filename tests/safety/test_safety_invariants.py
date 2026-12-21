import ctypes
import math
from tests.integration.test_sil_dll import VpSilStatus, feed_nominal_sensors, load_sil


def test_disarmed_motor_lockout_under_full_throttle():
    lib = load_sil()
    assert lib.vp_sil_init() == 0
    st = VpSilStatus()

    for i in range(1, 30):
        feed_nominal_sensors(lib, i * 4000, throttle=1.0)
        lib.vp_sil_step(4000)

    lib.vp_sil_get_status(ctypes.byref(st))
    assert st.arm_state == 1  # VP_ARM_PREARM_FAIL (throttle high)
    assert lib.vp_sil_command_arm() != 0
    assert st.motors_allowed == 0
    assert list(st.pwm_us) == [1000, 1000, 1000, 1000]


def test_nan_imu_blocks_arming_and_cuts_motors_in_flight():
    lib = load_sil()
    assert lib.vp_sil_init() == 0
    st = VpSilStatus()

    for i in range(1, 15):
        lib.vp_sil_set_imu(i * 4000, math.nan, 0.0, -9.81, 0.0, 0.0, 0.0, True)
        lib.vp_sil_set_battery(i * 4000, 16.0, 1.0, 95.0, True)
        lib.vp_sil_set_rc(i * 4000, 0.0, 0.0, 0.0, 0.0, True)
        lib.vp_sil_set_attitude(i * 4000, 0.0, 0.0, 0.0, True)
        lib.vp_sil_step(4000)

    lib.vp_sil_get_status(ctypes.byref(st))
    assert st.arm_state == 1
    assert (st.failsafe_flags & (1 << 5)) != 0  # VP_FS_IMU_FAULT
    assert lib.vp_sil_command_arm() != 0

    # Arm cleanly, fly at 50% throttle, then inject IMU failure -> immediate EMERGENCY_STOP & 1000 us
    assert lib.vp_sil_init() == 0
    t = 0
    for _ in range(10):
        t += 4000
        feed_nominal_sensors(lib, t, throttle=0.0)
        lib.vp_sil_step(4000)
    assert lib.vp_sil_command_arm() == 0
    lib.vp_sil_set_landed(False)
    for _ in range(6):
        t += 4000
        feed_nominal_sensors(lib, t, throttle=0.5)
        lib.vp_sil_step(4000)
    lib.vp_sil_get_status(ctypes.byref(st))
    assert list(st.pwm_us) == [1500, 1500, 1500, 1500]

    for _ in range(6):
        t += 4000
        lib.vp_sil_set_imu(t, math.nan, 0.0, -9.81, 0.0, 0.0, 0.0, False)
        lib.vp_sil_set_battery(t, 16.0, 5.0, 90.0, True)
        lib.vp_sil_set_rc(t, 0.0, 0.0, 0.0, 0.5, True)
        lib.vp_sil_set_attitude(t, 0.0, 0.0, 0.0, True)
        lib.vp_sil_step(4000)

    lib.vp_sil_get_status(ctypes.byref(st))
    assert st.arm_state == 5  # VP_ARM_EMERGENCY_STOP (no open-loop descent after IMU fault)
    assert st.motors_allowed == 0
    assert list(st.pwm_us) == [1000, 1000, 1000, 1000]


def test_invalid_stale_and_nonfinite_battery_and_attitude():
    lib = load_sil()
    assert lib.vp_sil_init() == 0
    st = VpSilStatus()

    # Invalid battery blocks arming
    t = 0
    for _ in range(8):
        t += 4000
        feed_nominal_sensors(lib, t, throttle=0.0)
        lib.vp_sil_set_battery(t, 16.0, 1.0, 90.0, False)
        lib.vp_sil_step(4000)
    lib.vp_sil_get_status(ctypes.byref(st))
    assert st.arm_state == 1
    assert (st.failsafe_flags & (1 << 9)) != 0  # VP_FS_BATT_FAULT
    assert lib.vp_sil_command_arm() != 0

    # Non-finite battery current blocks arming
    for _ in range(8):
        t += 4000
        feed_nominal_sensors(lib, t, throttle=0.0)
        lib.vp_sil_set_battery(t, 16.0, math.nan, 90.0, True)
        lib.vp_sil_step(4000)
    assert lib.vp_sil_command_arm() != 0

    # Arm cleanly, fly, then freeze battery timestamp -> stale battery triggers FAILSAFE_ACTIVE (1000 us in M1)
    for _ in range(8):
        t += 4000
        feed_nominal_sensors(lib, t, throttle=0.0)
        lib.vp_sil_step(4000)
    assert lib.vp_sil_command_arm() == 0
    lib.vp_sil_set_landed(False)
    stale_batt_ts = t
    for _ in range(120):  # 2.4 s > 2.0 s battery timeout
        t += 20000
        lib.vp_sil_set_imu(t, 0.0, 0.0, -9.81, 0.0, 0.0, 0.0, True)
        lib.vp_sil_set_battery(stale_batt_ts, 16.0, 5.0, 85.0, True)
        lib.vp_sil_set_rc(t, 0.0, 0.0, 0.0, 0.5, True)
        lib.vp_sil_set_gnss(t, 28.6139, 77.2090, 215.0, 3, 12, 0.9, True)
        lib.vp_sil_set_attitude(t, 0.0, 0.0, 0.0, True)
        lib.vp_sil_step(20000)

    lib.vp_sil_get_status(ctypes.byref(st))
    assert st.arm_state == 4   # VP_ARM_FAILSAFE_ACTIVE
    assert (st.failsafe_flags & (1 << 9)) != 0  # VP_FS_BATT_FAULT
    assert st.motors_allowed == 0
    assert list(st.pwm_us) == [1000, 1000, 1000, 1000]

    # Non-finite attitude during flight triggers immediate EMERGENCY_STOP
    assert lib.vp_sil_init() == 0
    t = 0
    for _ in range(10):
        t += 4000
        feed_nominal_sensors(lib, t, throttle=0.0)
        lib.vp_sil_step(4000)
    assert lib.vp_sil_command_arm() == 0
    lib.vp_sil_set_landed(False)
    for _ in range(6):
        t += 4000
        feed_nominal_sensors(lib, t, throttle=0.5)
        lib.vp_sil_set_attitude(t, 0.0, math.inf, 0.0, True)
        lib.vp_sil_step(4000)

    lib.vp_sil_get_status(ctypes.byref(st))
    assert st.arm_state == 5
    assert (st.failsafe_flags & (1 << 10)) != 0  # VP_FS_ATTITUDE_FAULT
    assert list(st.pwm_us) == [1000, 1000, 1000, 1000]


def test_low_battery_and_attitude_limit_enforce_disarmed_output_in_m1():
    lib = load_sil()
    assert lib.vp_sil_init() == 0
    st = VpSilStatus()

    t = 0
    for _ in range(10):
        t += 4000
        feed_nominal_sensors(lib, t, throttle=0.0)
        lib.vp_sil_step(4000)

    assert lib.vp_sil_command_mode(2) == 0  # POS_HOLD
    assert lib.vp_sil_command_arm() == 0
    lib.vp_sil_set_landed(False)
    lib.vp_sil_notify_gcs_heartbeat()

    # Critical low battery transitions to FAILSAFE_ACTIVE (RTL supervisory intent, 1000 us in M1)
    for _ in range(10):
        t += 4000
        lib.vp_sil_set_imu(t, 0.0, 0.0, -9.81, 0.0, 0.0, 0.0, True)
        lib.vp_sil_set_battery(t, 13.2, 12.0, 5.0, True)
        lib.vp_sil_set_rc(t, 0.0, 0.0, 0.0, 0.4, True)
        lib.vp_sil_set_gnss(t, 28.6139, 77.2090, 215.0, 3, 12, 0.9, True)
        lib.vp_sil_set_attitude(t, 0.0, 0.0, 0.0, True)
        lib.vp_sil_step(4000)

    lib.vp_sil_get_status(ctypes.byref(st))
    assert st.arm_state == 4   # VP_ARM_FAILSAFE_ACTIVE
    assert st.flight_mode == 4 # VP_MODE_RTL
    assert (st.failsafe_flags & (1 << 1)) != 0  # VP_FS_LOW_BATT_CRIT
    assert st.motors_allowed == 0
    assert list(st.pwm_us) == [1000, 1000, 1000, 1000]

    # Attitude limit > 65 deg (~1.1345 rad) triggers EMERGENCY_STOP (arm_state=5)
    for _ in range(6):
        t += 4000
        feed_nominal_sensors(lib, t, throttle=0.5)
        lib.vp_sil_set_attitude(t, math.radians(70.0), 0.0, 0.0, True)
        lib.vp_sil_step(4000)

    lib.vp_sil_get_status(ctypes.byref(st))
    assert st.arm_state == 5
    assert st.motors_allowed == 0
    assert list(st.pwm_us) == [1000, 1000, 1000, 1000]


def test_attitude_tilt_limit_radian_boundaries():
    # Positive & negative roll/pitch within 64.9 deg and 1.0 rad stay ARMED
    for angle_rad in (
        math.radians(64.9),
        math.radians(-64.9),
        1.0,
        -1.0,
    ):
        for axis in ("roll", "pitch"):
            lib = load_sil()
            assert lib.vp_sil_init() == 0
            st = VpSilStatus()
            t = 0
            for _ in range(10):
                t += 4000
                feed_nominal_sensors(lib, t, throttle=0.0)
                lib.vp_sil_step(4000)
            assert lib.vp_sil_command_arm() == 0
            lib.vp_sil_set_landed(False)

            for _ in range(4):
                t += 4000
                feed_nominal_sensors(lib, t, throttle=0.5)
                r = angle_rad if axis == "roll" else 0.0
                p = angle_rad if axis == "pitch" else 0.0
                lib.vp_sil_set_attitude(t, r, p, 0.0, True)
                lib.vp_sil_step(4000)

            lib.vp_sil_get_status(ctypes.byref(st))
            assert st.arm_state == 3  # VP_ARM_ARMED
            assert (st.failsafe_flags & (1 << 6)) == 0  # VP_FS_ATTITUDE_LIMIT clear
            assert st.motors_allowed == 1

    # Positive & negative roll/pitch at 65.1 deg and 1.2 rad trigger EMERGENCY_STOP
    for angle_rad in (
        math.radians(65.1),
        math.radians(-65.1),
        1.2,
        -1.2,
    ):
        for axis in ("roll", "pitch"):
            lib = load_sil()
            assert lib.vp_sil_init() == 0
            st = VpSilStatus()
            t = 0
            for _ in range(10):
                t += 4000
                feed_nominal_sensors(lib, t, throttle=0.0)
                lib.vp_sil_step(4000)
            assert lib.vp_sil_command_arm() == 0
            lib.vp_sil_set_landed(False)

            t += 4000
            feed_nominal_sensors(lib, t, throttle=0.5)
            r = angle_rad if axis == "roll" else 0.0
            p = angle_rad if axis == "pitch" else 0.0
            lib.vp_sil_set_attitude(t, r, p, 0.0, True)
            lib.vp_sil_step(4000)

            lib.vp_sil_get_status(ctypes.byref(st))
            assert st.arm_state == 5  # VP_ARM_EMERGENCY_STOP
            assert (st.failsafe_flags & (1 << 6)) != 0  # VP_FS_ATTITUDE_LIMIT
            assert st.motors_allowed == 0
            assert list(st.pwm_us) == [1000, 1000, 1000, 1000]


def test_watchdog_and_operator_emergency_abort():
    lib = load_sil()
    assert lib.vp_sil_init() == 0
    st = VpSilStatus()

    t = 0
    for _ in range(10):
        t += 4000
        feed_nominal_sensors(lib, t, throttle=0.0)
        lib.vp_sil_step(4000)

    assert lib.vp_sil_command_arm() == 0
    lib.vp_sil_set_landed(False)
    for _ in range(5):
        t += 4000
        feed_nominal_sensors(lib, t, throttle=0.6)
        lib.vp_sil_step(4000)

    lib.vp_sil_command_emergency_stop()
    lib.vp_sil_get_status(ctypes.byref(st))
    assert st.arm_state == 5
    assert list(st.pwm_us) == [1000, 1000, 1000, 1000]

    assert lib.vp_sil_init() == 0
    t = 0
    for _ in range(10):
        t += 4000
        feed_nominal_sensors(lib, t, throttle=0.0)
        lib.vp_sil_step(4000)
    assert lib.vp_sil_command_arm() == 0
    lib.vp_sil_force_watchdog_trip(True)
    for _ in range(6):
        t += 4000
        feed_nominal_sensors(lib, t, throttle=0.5)
        lib.vp_sil_step(4000)

    lib.vp_sil_get_status(ctypes.byref(st))
    assert st.arm_state == 5
    assert (st.failsafe_flags & (1 << 7)) != 0  # VP_FS_WATCHDOG
    assert list(st.pwm_us) == [1000, 1000, 1000, 1000]


def test_rc_and_gcs_link_loss_trigger_rtl_with_m1_safe_cut():
    lib = load_sil()
    assert lib.vp_sil_init() == 0
    st = VpSilStatus()

    t = 0
    for _ in range(10):
        t += 4000
        feed_nominal_sensors(lib, t, throttle=0.0)
        lib.vp_sil_step(4000)

    assert lib.vp_sil_command_arm() == 0
    lib.vp_sil_set_landed(False)

    # RC link drop triggers RTL supervisory target and forces M1 motors to 1000 us
    for _ in range(8):
        t += 4000
        feed_nominal_sensors(lib, t, throttle=0.5)
        lib.vp_sil_set_rc(t, 0.0, 0.0, 0.0, 0.5, False)
        lib.vp_sil_step(4000)

    lib.vp_sil_get_status(ctypes.byref(st))
    assert st.arm_state == 4   # VP_ARM_FAILSAFE_ACTIVE
    assert st.flight_mode == 4 # VP_MODE_RTL
    assert (st.failsafe_flags & (1 << 2)) != 0  # VP_FS_RC_LOSS
    assert st.motors_allowed == 0
    assert list(st.pwm_us) == [1000, 1000, 1000, 1000]

    # GCS heartbeat timeout (> 3000 ms)
    assert lib.vp_sil_init() == 0
    t = 0
    for _ in range(10):
        t += 4000
        feed_nominal_sensors(lib, t, throttle=0.0)
        lib.vp_sil_step(4000)
    assert lib.vp_sil_command_arm() == 0
    lib.vp_sil_set_landed(False)
    lib.vp_sil_notify_gcs_heartbeat()

    for _ in range(160):  # 3.2 s
        t += 20000
        feed_nominal_sensors(lib, t, throttle=0.5)
        lib.vp_sil_step(20000)

    lib.vp_sil_get_status(ctypes.byref(st))
    assert st.arm_state == 4
    assert st.flight_mode == 4
    assert (st.failsafe_flags & (1 << 3)) != 0  # VP_FS_GCS_LOSS
    assert list(st.pwm_us) == [1000, 1000, 1000, 1000]


def test_gnss_loss_blocks_and_degrades_auto_modes():
    lib = load_sil()
    assert lib.vp_sil_init() == 0
    st = VpSilStatus()

    t = 0
    for _ in range(10):
        t += 4000
        feed_nominal_sensors(lib, t, throttle=0.0)
        lib.vp_sil_set_gnss(t, 0.0, 0.0, 0.0, 0, 0, 99.0, False)
        lib.vp_sil_step(4000)

    assert lib.vp_sil_command_mode(3) != 0

    t += 4000
    feed_nominal_sensors(lib, t, throttle=0.0)
    lib.vp_sil_step(20000)
    assert lib.vp_sil_command_mode(3) == 0
    assert lib.vp_sil_command_arm() == 0
    lib.vp_sil_set_landed(False)

    for _ in range(6):
        t += 20000
        feed_nominal_sensors(lib, t, throttle=0.5)
        lib.vp_sil_set_gnss(t, 0.0, 0.0, 0.0, 0, 2, 12.0, False)
        lib.vp_sil_step(20000)

    lib.vp_sil_get_status(ctypes.byref(st))
    assert st.arm_state == 4
    assert st.flight_mode == 5  # VP_MODE_LAND
    assert (st.failsafe_flags & (1 << 4)) != 0  # VP_FS_GNSS_LOSS
    assert list(st.pwm_us) == [1000, 1000, 1000, 1000]


def test_hal_motor_output_authorization_blocks_prohibited_states():
    lib = load_sil()
    assert lib.vp_sil_init() == 0
    st = VpSilStatus()

    # 1. BOOT_INIT: direct HAL PWM write must be rejected
    assert lib.vp_sil_test_write_raw_pwm(1600, 1600, 1600, 1600) == -5  # VP_ERR_SAFETY_LOCK
    lib.vp_sil_get_status(ctypes.byref(st))
    assert st.arm_state == 0
    assert st.pwm_rejected_count == 1
    assert list(st.pwm_us) == [1000, 1000, 1000, 1000]

    # 2. PREARM_FAIL (high throttle): direct HAL PWM write rejected
    feed_nominal_sensors(lib, 20000, throttle=0.5)
    lib.vp_sil_step(20000)
    assert lib.vp_sil_test_write_raw_pwm(1600, 1600, 1600, 1600) == -5
    lib.vp_sil_get_status(ctypes.byref(st))
    assert st.arm_state == 1
    assert st.pwm_rejected_count == 2
    assert list(st.pwm_us) == [1000, 1000, 1000, 1000]

    # 3. DISARMED: direct HAL PWM write rejected
    feed_nominal_sensors(lib, 40000, throttle=0.0)
    lib.vp_sil_step(20000)
    assert lib.vp_sil_test_write_raw_pwm(1600, 1600, 1600, 1600) == -5
    lib.vp_sil_get_status(ctypes.byref(st))
    assert st.arm_state == 2
    assert st.pwm_rejected_count == 3
    assert list(st.pwm_us) == [1000, 1000, 1000, 1000]

    # 4. ARMED: authorized write succeeds
    assert lib.vp_sil_command_arm() == 0
    lib.vp_sil_set_landed(False)
    assert lib.vp_sil_test_write_raw_pwm(1450, 1450, 1450, 1450) == 0
    lib.vp_sil_get_status(ctypes.byref(st))
    assert list(st.pwm_us) == [1450, 1450, 1450, 1450]

    # 5. FAILSAFE_ACTIVE (critical battery): raw HAL PWM write rejected and forced to 1000 us
    feed_nominal_sensors(lib, 60000, throttle=0.4)
    lib.vp_sil_set_battery(60000, 13.0, 10.0, 5.0, True)
    lib.vp_sil_step(20000)
    assert lib.vp_sil_test_write_raw_pwm(1600, 1600, 1600, 1600) == -5
    lib.vp_sil_get_status(ctypes.byref(st))
    assert st.arm_state == 4
    assert st.pwm_rejected_count == 4
    assert list(st.pwm_us) == [1000, 1000, 1000, 1000]

    # 6. EMERGENCY_STOP: raw HAL PWM write rejected and forced to 1000 us
    lib.vp_sil_command_emergency_stop()
    assert lib.vp_sil_test_write_raw_pwm(1700, 1700, 1700, 1700) == -5
    lib.vp_sil_get_status(ctypes.byref(st))
    assert st.arm_state == 5
    assert st.pwm_rejected_count == 5
    assert list(st.pwm_us) == [1000, 1000, 1000, 1000]


def test_missing_attitude_source_cannot_arm():
    lib = load_sil()
    assert lib.vp_sil_init() == 0
    lib.vp_sil_set_landed(True)
    st = VpSilStatus()

    # Feed all sensors EXCEPT explicit attitude source (stays zero-initialized valid=False)
    t = 0
    for _ in range(10):
        t += 4000
        lib.vp_sil_set_imu(t, 0.0, 0.0, -9.81, 0.0, 0.0, 0.0, True)
        lib.vp_sil_set_battery(t, 16.0, 2.0, 95.0, True)
        lib.vp_sil_set_rc(t, 0.0, 0.0, 0.0, 0.0, True)
        lib.vp_sil_set_gnss(t, 28.6139, 77.2090, 215.0, 3, 12, 0.9, True)
        lib.vp_sil_step(4000)

    lib.vp_sil_get_status(ctypes.byref(st))
    assert st.arm_state == 1  # VP_ARM_PREARM_FAIL
    assert (st.prearm_mask & (1 << 6)) == 0  # VP_PREARM_ATT_OK clear
    assert (st.failsafe_flags & (1 << 10)) != 0  # VP_FS_ATTITUDE_FAULT
    assert lib.vp_sil_command_arm() == -5
    assert list(st.pwm_us) == [1000, 1000, 1000, 1000]


def test_excessive_future_timestamp_rejected_in_sil():
    lib = load_sil()
    assert lib.vp_sil_init() == 0
    st = VpSilStatus()

    t = 20000
    # Slight future timestamp (+2000 us <= 4000 us) is tolerated
    feed_nominal_sensors(lib, t, throttle=0.0)
    lib.vp_sil_set_imu(t + 2000, 0.0, 0.0, -9.81, 0.0, 0.0, 0.0, True)
    lib.vp_sil_step(20000)
    lib.vp_sil_get_status(ctypes.byref(st))
    assert st.arm_state == 2  # VP_ARM_DISARMED

    # Excessive future timestamp (+10000 us > 4000 us) is rejected
    t += 20000
    feed_nominal_sensors(lib, t, throttle=0.0)
    lib.vp_sil_set_imu(t + 10000, 0.0, 0.0, -9.81, 0.0, 0.0, 0.0, True)
    lib.vp_sil_step(20000)
    lib.vp_sil_get_status(ctypes.byref(st))
    assert st.arm_state == 1  # VP_ARM_PREARM_FAIL
    assert (st.failsafe_flags & (1 << 5)) != 0  # VP_FS_IMU_FAULT
    assert lib.vp_sil_command_arm() == -5


def test_supervisor_ordering_and_fast_fault_latency_between_steps():
    # 1. 50 Hz supervisor fault (low battery) detected at 40 ms boundary BEFORE fast_ctl runs
    lib = load_sil()
    assert lib.vp_sil_init() == 0
    st = VpSilStatus()

    t = 0
    for _ in range(5):  # Advance to 20,000 us (supervisor tick 1)
        t += 4000
        feed_nominal_sensors(lib, t, throttle=0.0)
        lib.vp_sil_step(4000)

    assert lib.vp_sil_command_arm() == 0
    lib.vp_sil_set_landed(False)
    for _ in range(4):  # 24, 28, 32, 36 ms: armed flight at 50% throttle
        t += 4000
        feed_nominal_sensors(lib, t, throttle=0.5)
        lib.vp_sil_step(4000)
    lib.vp_sil_get_status(ctypes.byref(st))
    assert list(st.pwm_us) == [1500, 1500, 1500, 1500]

    # Inject critical battery right before 40 ms boundary; safety_sup MUST run before fast_ctl
    t += 4000  # 40,000 us
    feed_nominal_sensors(lib, t, throttle=0.5)
    lib.vp_sil_set_battery(t, 13.0, 10.0, 5.0, True)
    lib.vp_sil_step(4000)
    lib.vp_sil_get_status(ctypes.byref(st))
    assert st.arm_state == 4   # VP_ARM_FAILSAFE_ACTIVE
    assert st.motors_allowed == 0
    assert list(st.pwm_us) == [1000, 1000, 1000, 1000]  # Zero stale fast-loop write at 40 ms!

    # 2. Fast-path fault between 50 Hz supervisor invocations (e.g., at 24 ms, well before 40 ms)
    assert lib.vp_sil_init() == 0
    t = 0
    for _ in range(5):  # 20,000 us
        t += 4000
        feed_nominal_sensors(lib, t, throttle=0.0)
        lib.vp_sil_step(4000)
    assert lib.vp_sil_command_arm() == 0
    lib.vp_sil_set_landed(False)

    # At 24,000 us (between 20 ms and 40 ms supervisor ticks), inject IMU fault
    t += 4000  # 24,000 us
    feed_nominal_sensors(lib, t, throttle=0.6)
    lib.vp_sil_set_imu(t, 0.0, 0.0, -9.81, 0.0, 0.0, 0.0, False)
    lib.vp_sil_step(4000)
    lib.vp_sil_get_status(ctypes.byref(st))
    assert st.supervisor_ticks == 1  # 50 Hz supervisor has NOT run again yet!
    assert st.arm_state == 5         # Fast-loop gate caught IMU fault in <= 4 ms!
    assert st.motors_allowed == 0
    assert list(st.pwm_us) == [1000, 1000, 1000, 1000]

    # 3. Watchdog trip between scheduler steps immediately revokes HAL authorization
    assert lib.vp_sil_init() == 0
    t = 0
    for _ in range(5):
        t += 4000
        feed_nominal_sensors(lib, t, throttle=0.0)
        lib.vp_sil_step(4000)
    assert lib.vp_sil_command_arm() == 0
    lib.vp_sil_set_landed(False)
    lib.vp_sil_force_watchdog_trip(True)
    # Without even calling vp_sil_step(), raw PWM write is rejected immediately
    assert lib.vp_sil_test_write_raw_pwm(1600, 1600, 1600, 1600) == -5
    lib.vp_sil_get_status(ctypes.byref(st))
    assert list(st.pwm_us) == [1000, 1000, 1000, 1000]


