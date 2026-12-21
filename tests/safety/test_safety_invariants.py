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
    assert list(st.pwm_us) == [1000, 1000, 1000, 1000]


def test_nan_imu_blocks_arming_and_fails_safe():
    lib = load_sil()
    assert lib.vp_sil_init() == 0
    st = VpSilStatus()

    for i in range(1, 15):
        lib.vp_sil_set_imu(i * 4000, math.nan, 0.0, -9.81, 0.0, 0.0, 0.0, True)
        lib.vp_sil_set_battery(i * 4000, 16.0, 1.0, 95.0, True)
        lib.vp_sil_set_rc(i * 4000, 0.0, 0.0, 0.0, 0.0, True)
        lib.vp_sil_step(4000)

    lib.vp_sil_get_status(ctypes.byref(st))
    assert st.arm_state == 1
    assert (st.failsafe_flags & (1 << 5)) != 0  # VP_FS_IMU_FAULT
    assert lib.vp_sil_command_arm() != 0


def test_low_battery_rc_loss_gcs_loss_and_gnss_failsafes():
    lib = load_sil()
    assert lib.vp_sil_init() == 0
    st = VpSilStatus()

    # Bring system to ARMED airborne in POS_HOLD
    t = 0
    for _ in range(10):
        t += 4000
        feed_nominal_sensors(lib, t, throttle=0.0)
        lib.vp_sil_step(4000)

    assert lib.vp_sil_command_mode(2) == 0  # POS_HOLD
    assert lib.vp_sil_command_arm() == 0
    lib.vp_sil_set_landed(False)
    lib.vp_sil_notify_gcs_heartbeat()

    # 1. Critical low battery triggers RTL (mode=4)
    for _ in range(10):
        t += 4000
        lib.vp_sil_set_imu(t, 0.0, 0.0, -9.81, 0.0, 0.0, 0.0, True)
        lib.vp_sil_set_battery(t, 13.2, 12.0, 5.0, True)
        lib.vp_sil_set_rc(t, 0.0, 0.0, 0.0, 0.4, True)
        lib.vp_sil_set_gnss(t, 28.6139, 77.2090, 215.0, 3, 12, 0.9, True)
        lib.vp_sil_step(4000)

    lib.vp_sil_get_status(ctypes.byref(st))
    assert st.arm_state == 4   # VP_ARM_FAILSAFE_ACTIVE
    assert st.flight_mode == 4 # VP_MODE_RTL
    assert (st.failsafe_flags & (1 << 1)) != 0  # VP_FS_LOW_BATT_CRIT

    # 2. Attitude limit > 65 deg triggers EMERGENCY_STOP (arm_state=5) and cuts motors
    lib.vp_sil_set_attitude_hint(70.0, 0.0, 0.0)
    for _ in range(6):
        t += 4000
        feed_nominal_sensors(lib, t, throttle=0.5)
        lib.vp_sil_step(4000)

    lib.vp_sil_get_status(ctypes.byref(st))
    assert st.arm_state == 5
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

    # Operator emergency stop must immediately zero PWM outputs
    lib.vp_sil_command_emergency_stop()
    lib.vp_sil_get_status(ctypes.byref(st))
    assert st.arm_state == 5
    assert list(st.pwm_us) == [1000, 1000, 1000, 1000]

    # Watchdog trip while armed also locks EMERGENCY_STOP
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


def test_rc_and_gcs_link_loss_trigger_rtl():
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

    # RC link drop triggers RTL with valid GNSS
    for _ in range(8):
        t += 4000
        lib.vp_sil_set_imu(t, 0.0, 0.0, -9.81, 0.0, 0.0, 0.0, True)
        lib.vp_sil_set_battery(t, 16.0, 5.0, 80.0, True)
        lib.vp_sil_set_rc(t, 0.0, 0.0, 0.0, 0.5, False)
        lib.vp_sil_set_gnss(t, 28.6139, 77.2090, 215.0, 3, 12, 0.9, True)
        lib.vp_sil_step(4000)

    lib.vp_sil_get_status(ctypes.byref(st))
    assert st.arm_state == 4   # VP_ARM_FAILSAFE_ACTIVE
    assert st.flight_mode == 4 # VP_MODE_RTL
    assert (st.failsafe_flags & (1 << 2)) != 0  # VP_FS_RC_LOSS

    # GCS heartbeat timeout (> 3000 ms) triggers GCS loss failsafe
    assert lib.vp_sil_init() == 0
    t = 0
    for _ in range(10):
        t += 4000
        feed_nominal_sensors(lib, t, throttle=0.0)
        lib.vp_sil_step(4000)
    assert lib.vp_sil_command_arm() == 0
    lib.vp_sil_set_landed(False)
    lib.vp_sil_notify_gcs_heartbeat()

    for _ in range(160):  # 3.2 s at 20 ms step
        t += 20000
        feed_nominal_sensors(lib, t, throttle=0.5)
        lib.vp_sil_step(20000)

    lib.vp_sil_get_status(ctypes.byref(st))
    assert st.arm_state == 4
    assert st.flight_mode == 4
    assert (st.failsafe_flags & (1 << 3)) != 0  # VP_FS_GCS_LOSS


def test_gnss_loss_blocks_and_degrades_auto_modes():
    lib = load_sil()
    assert lib.vp_sil_init() == 0
    st = VpSilStatus()

    t = 0
    for _ in range(10):
        t += 4000
        lib.vp_sil_set_imu(t, 0.0, 0.0, -9.81, 0.0, 0.0, 0.0, True)
        lib.vp_sil_set_battery(t, 16.0, 1.0, 90.0, True)
        lib.vp_sil_set_rc(t, 0.0, 0.0, 0.0, 0.0, True)
        lib.vp_sil_set_gnss(t, 0.0, 0.0, 0.0, 0, 0, 99.0, False)
        lib.vp_sil_step(4000)

    # Cannot switch to AUTO_MISSION without valid GNSS
    assert lib.vp_sil_command_mode(3) != 0

    # With valid GNSS, arm in AUTO_MISSION then lose GNSS -> degrade to LAND (5)
    t += 4000
    feed_nominal_sensors(lib, t, throttle=0.0)
    lib.vp_sil_step(20000)
    assert lib.vp_sil_command_mode(3) == 0
    assert lib.vp_sil_command_arm() == 0
    lib.vp_sil_set_landed(False)

    for _ in range(6):
        t += 20000
        lib.vp_sil_set_imu(t, 0.0, 0.0, -9.81, 0.0, 0.0, 0.0, True)
        lib.vp_sil_set_battery(t, 16.0, 5.0, 80.0, True)
        lib.vp_sil_set_rc(t, 0.0, 0.0, 0.0, 0.5, True)
        lib.vp_sil_set_gnss(t, 0.0, 0.0, 0.0, 0, 2, 12.0, False)
        lib.vp_sil_step(20000)

    lib.vp_sil_get_status(ctypes.byref(st))
    assert st.arm_state == 4
    assert st.flight_mode == 5  # VP_MODE_LAND
    assert (st.failsafe_flags & (1 << 4)) != 0  # VP_FS_GNSS_LOSS

