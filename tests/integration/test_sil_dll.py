import ctypes
from pathlib import Path

DLL_PATH = Path(__file__).resolve().parents[2] / "build-sim" / "vegapilot_sil.dll"


class VpSilStatus(ctypes.Structure):
    _fields_ = [
        ("now_us", ctypes.c_uint32),
        ("arm_state", ctypes.c_uint8),
        ("flight_mode", ctypes.c_uint8),
        ("motors_allowed", ctypes.c_uint8),
        ("saturated", ctypes.c_uint8),
        ("prearm_mask", ctypes.c_uint32),
        ("failsafe_flags", ctypes.c_uint32),
        ("latched_failsafes", ctypes.c_uint32),
        ("fast_loop_ticks", ctypes.c_uint32),
        ("supervisor_ticks", ctypes.c_uint32),
        ("heartbeat_ticks", ctypes.c_uint32),
        ("pwm_us", ctypes.c_uint16 * 4),
        ("motor_norm", ctypes.c_float * 4),
        ("pwm_rejected_count", ctypes.c_uint32),
    ]


def load_sil():
    assert DLL_PATH.exists(), f"Missing SIL DLL at {DLL_PATH}. Run CMake build first."
    lib = ctypes.CDLL(str(DLL_PATH))
    lib.vp_sil_init.restype = ctypes.c_int32
    lib.vp_sil_step.argtypes = [ctypes.c_uint32]
    lib.vp_sil_set_imu.argtypes = [
        ctypes.c_uint32, ctypes.c_float, ctypes.c_float, ctypes.c_float,
        ctypes.c_float, ctypes.c_float, ctypes.c_float, ctypes.c_bool,
    ]
    lib.vp_sil_set_battery.argtypes = [
        ctypes.c_uint32, ctypes.c_float, ctypes.c_float, ctypes.c_float, ctypes.c_bool,
    ]
    lib.vp_sil_set_rc.argtypes = [
        ctypes.c_uint32, ctypes.c_float, ctypes.c_float, ctypes.c_float, ctypes.c_float, ctypes.c_bool,
    ]
    lib.vp_sil_set_gnss.argtypes = [
        ctypes.c_uint32, ctypes.c_double, ctypes.c_double, ctypes.c_float,
        ctypes.c_uint8, ctypes.c_uint8, ctypes.c_float, ctypes.c_bool,
    ]
    lib.vp_sil_set_attitude.argtypes = [
        ctypes.c_uint32, ctypes.c_float, ctypes.c_float, ctypes.c_float, ctypes.c_bool,
    ]
    lib.vp_sil_set_attitude_hint.argtypes = [ctypes.c_float, ctypes.c_float, ctypes.c_float]
    lib.vp_sil_set_landed.argtypes = [ctypes.c_bool]
    lib.vp_sil_force_watchdog_trip.argtypes = [ctypes.c_bool]
    lib.vp_sil_command_arm.restype = ctypes.c_int32
    lib.vp_sil_command_disarm.argtypes = [ctypes.c_bool]
    lib.vp_sil_command_disarm.restype = ctypes.c_int32
    lib.vp_sil_command_mode.argtypes = [ctypes.c_uint8]
    lib.vp_sil_command_mode.restype = ctypes.c_int32
    lib.vp_sil_clear_emergency_stop.restype = ctypes.c_int32
    lib.vp_sil_test_write_raw_pwm.argtypes = [
        ctypes.c_uint16, ctypes.c_uint16, ctypes.c_uint16, ctypes.c_uint16,
    ]
    lib.vp_sil_test_write_raw_pwm.restype = ctypes.c_int32
    lib.vp_sil_get_status.argtypes = [ctypes.POINTER(VpSilStatus)]
    return lib


def feed_nominal_sensors(lib, now_us, throttle=0.0):
    lib.vp_sil_set_imu(now_us, 0.0, 0.0, -9.81, 0.0, 0.0, 0.0, True)
    lib.vp_sil_set_battery(now_us, 16.0, 2.0, 95.0, True)
    lib.vp_sil_set_rc(now_us, 0.0, 0.0, 0.0, throttle, True)
    lib.vp_sil_set_gnss(now_us, 28.6139, 77.2090, 215.0, 3, 12, 0.9, True)
    lib.vp_sil_set_attitude(now_us, 0.0, 0.0, 0.0, True)


def test_sil_scheduler_rates_and_arm_cycle():
    lib = load_sil()
    assert lib.vp_sil_init() == 0
    lib.vp_sil_set_landed(True)

    st = VpSilStatus()
    # Run 1.0 second in 2 ms steps (500 steps)
    for i in range(1, 501):
        feed_nominal_sensors(lib, i * 2000, throttle=0.0)
        lib.vp_sil_step(2000)

    lib.vp_sil_get_status(ctypes.byref(st))
    assert st.fast_loop_ticks == 250   # 250 Hz over 1 s
    assert st.supervisor_ticks == 50   # 50 Hz over 1 s
    assert st.heartbeat_ticks == 10    # 10 Hz over 1 s
    assert st.arm_state == 2           # VP_ARM_DISARMED
    assert list(st.pwm_us) == [1000, 1000, 1000, 1000]

    # Arm and apply 50% throttle
    assert lib.vp_sil_command_arm() == 0
    lib.vp_sil_set_landed(False)
    for i in range(501, 1001):
        feed_nominal_sensors(lib, i * 2000, throttle=0.5)
        lib.vp_sil_step(2000)

    lib.vp_sil_get_status(ctypes.byref(st))
    assert st.arm_state == 3           # VP_ARM_ARMED
    assert st.motors_allowed == 1
    assert list(st.pwm_us) == [1500, 1500, 1500, 1500]

    # Land, lower throttle, and disarm
    lib.vp_sil_set_landed(True)
    feed_nominal_sensors(lib, 2002000, throttle=0.0)
    lib.vp_sil_step(2000)
    assert lib.vp_sil_command_disarm(False) == 0
    lib.vp_sil_step(4000)
    lib.vp_sil_get_status(ctypes.byref(st))
    assert st.motors_allowed == 0
    assert list(st.pwm_us) == [1000, 1000, 1000, 1000]
