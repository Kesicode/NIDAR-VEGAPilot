# VEGAPILOT Safety Case & Failsafe Architecture

**Scope:** Flight-critical safety invariants for desktop SIL, bench testing, and NIDAR PS3 flight operations.

---

## 1. Fundamental Safety Rules

1. **Zero Real Motor Actuation on Desktop:** Desktop SIL builds compile with `VEGAPILOT_DESKTOP_SIL=1`. No serial/PWM hardware motor drivers are linked.
2. **Propeller-Free Bench Rule:** When ARIES v3 hardware arrives, all ESC/PWM bench tests must occur with **propellers removed**, power-limited supply, and explicit bench test mode.
3. **Explicit Arming State Machine & Fail-Closed HAL Boundary:** Motors stay strictly at `VP_PWM_DISARMED_US` (`1000 us` / normalized `0.0`) whenever not authorized. In M1 (prior to M2 closed-loop stabilization/descent controllers), only `VP_ARM_ARMED` authorizes motor writes at the HAL boundary (`vp_hal_pwm_write_us()`); `VP_ARM_FAILSAFE_ACTIVE` (recoverable failsafes) records supervisory target `RTL`/`LAND` while forcing `1000 us` disarmed output until M2 controllers are validated. Loss of essential flight-control capability (`VP_FS_IMU_FAULT`, `VP_FS_ATTITUDE_FAULT`, `VP_FS_ATTITUDE_LIMIT`, `VP_FS_WATCHDOG`, `VP_FS_MISSION_ABORT`) transitions immediately to `VP_ARM_EMERGENCY_STOP` and cuts motors.

```mermaid
stateDiagram-v2
    [*] --> BOOT_INIT
    BOOT_INIT --> PREARM_FAIL : Self-test / Calibration Invalid
    BOOT_INIT --> DISARMED : Sensors & Limits Nominal
    PREARM_FAIL --> DISARMED : All Pre-Arm Checks Pass
    DISARMED --> ARMED : Arm Cmd + Throttle Low + Pre-Arm OK + No Critical Failsafe
    ARMED --> DISARMED : Disarm Cmd + Landed / Idle
    ARMED --> FAILSAFE_ACTIVE : Battery / Link / GNSS / Attitude / Watchdog / Abort
    FAILSAFE_ACTIVE --> DISARMED : Safe Landing Complete + Throttle Idle
    FAILSAFE_ACTIVE --> EMERGENCY_STOP : Unrecoverable Fault / Ground Impact
    EMERGENCY_STOP --> DISARMED : Explicit Clear & Reset
```

---

## 2. Mandatory NIDAR PS3 Failsafes (Rule 8.44)

| Failsafe Condition | Detection Trigger (Configurable Params) | Immediate Action | Recovery / Exit |
| :--- | :--- | :--- | :--- |
| **1. Low Battery** | `WARN`: cell `< 3.55 V` (`14.2 V` 4S) for `2 s`; `CRIT`: `< 3.35 V` (`13.4 V` 4S) for `2 s` | `WARN`: Telemetry alert + LED; `CRIT`: Trigger `RTL` (or `LAND` if close/no GNSS) | Disarm after safe landing; block re-arm |
| **2. Communication Loss** | RC frame timeout `> 1.0 s` AND/OR GCS heartbeat timeout `> 3.0 s` (configurable per mode) | Trigger `RTL` if GNSS valid, else controlled `LAND` | Operator regains link and explicitly switches mode |
| **3. GNSS Failure** | Fix `< 3D`, `sats < 6`, `HDOP > 3.0`, or packet timeout `> 2.0 s` | Reject `POS_HOLD`/`AUTO`/`RTL`; if in GNSS mode, degrade immediately to `ALT_HOLD` then `LAND` | Restore GNSS modes only after sustained valid fix (`> 3 s`) |
| **4. Sensor / Unstable Flight** | IMU timeout `> 20 ms`, `NaN`/`Inf`, stuck sample, or `|roll|/|pitch| > 65 deg` beyond command | On ground: instant disarm; in flight: switch to emergency `LAND` or `EMERGENCY_STOP` on crash/flip | Requires disarm & pre-arm pass |
| **5. Mission Abort** | Operator GCS `ABORT` command or RC abort switch | Halt autonomous waypoint loop immediately -> hover `POS_HOLD` (or `RTL`/`LAND` per abort level) | Operator regains control or lands |
| **6. Emergency Landing & Watchdog** | Hardware watchdog timer (`WDT` ~50 ms) or explicit `EMERGENCY_LAND` command | Controlled vertical descent (`-0.7 m/s`) until touchdown detection -> auto-disarm | Disarm & post-flight log inspection |

---

## 3. Actuator Output Limits & Mixer Safety

- **Normalized Motor Output:** Clamped strictly to `[0.0f, 1.0f]` (`[1000, 2000] us` PWM when armed, `1000 us` locked when disarmed).
- **Idle Spin:** Armed idle floor `0.05` (`1050 us`) only when `ARMED` and flight-ready; `0.0` (`1000 us`) when `DISARMED` or `EMERGENCY_STOP`.
- **Anti-Saturation Mixing:** Preserve roll/pitch control authority before yaw/collective clipping if any motor hits `[0.0, 1.0]`.
