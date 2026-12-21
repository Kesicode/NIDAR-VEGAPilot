# VEGAPILOT Safety Case & Failsafe Architecture

**Scope:** Flight-critical safety invariants for desktop SIL, future bench testing, and NIDAR PS3 flight architecture.  
**Current Verification Status (M1):** Desktop `x86_64` Software-in-the-Loop (SIL) only. **Passing desktop SIL tests does NOT establish flight readiness, ARIES v3 hardware compliance, or NIDAR competition compliance.**

---

## 1. Fundamental Safety Rules

1. **Zero Real Motor Actuation on Desktop:** Desktop SIL builds compile with `VEGAPILOT_DESKTOP_SIL=1`. No serial/PWM hardware motor drivers are linked (`vp_hal_aries_v3_stub.c` fails compilation if targeted prematurely).
2. **Propeller-Free Bench Rule (Phase 7):** When ARIES v3 hardware arrives, all ESC/PWM bench tests must occur with **propellers removed**, power-limited supply, and explicit bench test mode.
3. **Explicit Arming State Machine & Fail-Closed HAL Boundary:**
   - Motors stay strictly at `VP_PWM_DISARMED_US` (`1000 us` / normalized `0.0`) whenever not authorized.
   - `vp_hal_pwm_write_us()` is fail-closed: if no authorization callback (`vp_hal_pwm_set_auth_callback`) is registered or if `vp_hal_pwm_is_authorized()` returns `false`, the HAL rejects the write with `VP_ERR_SAFETY_LOCK` and forces all channels to `1000 us`.
   - **M1 Authorization Policy:** Only `VP_ARM_ARMED` (with `!vp_hal_watchdog_tripped()`) authorizes non-disarmed PWM writes. `VP_ARM_FAILSAFE_ACTIVE`, `VP_ARM_EMERGENCY_STOP`, `VP_ARM_DISARMED`, `VP_ARM_PREARM_FAIL`, and `VP_ARM_BOOT_INIT` strictly force `1000 us` disarmed outputs.
   - **Attitude Authority:** Arming requires a valid, finite, non-stale (`<= 50 ms`) `vp_attitude_t` (`valid == true`), with internal angles (`roll_rad`, `pitch_rad`, `yaw_rad`) and tilt thresholds (`VP_MAX_SAFE_TILT_RAD`, equivalent to `65 deg` / `1.13446401 rad`) expressed in radians. Zero-initialized attitude structs cannot satisfy pre-arm checks; in M1/B4.0 (prior to B4.1's AHRS estimator), an explicit simulation attitude source (`vp_sil_set_attitude`, accepting radians) must be supplied or arming remains blocked.
   - **Timestamp Validation:** Sample timestamps use wraparound-safe `uint32_t` modular arithmetic with bounded future tolerance (`<= 4000 us` = 1 fast-loop tick) and reject excessively future or stale samples.

```mermaid
stateDiagram-v2
    [*] --> BOOT_INIT
    BOOT_INIT --> PREARM_FAIL : Pre-arm / Sensor / Attitude Invalid
    BOOT_INIT --> DISARMED : All Pre-Arm Checks Pass
    PREARM_FAIL --> DISARMED : All Pre-Arm Checks Pass
    DISARMED --> ARMED : Arm Cmd + Throttle Low + Pre-Arm OK + Valid Attitude
    ARMED --> DISARMED : Disarm Cmd (Landed or Forced)
    ARMED --> FAILSAFE_ACTIVE : Recoverable Fault (Batt / RC / GCS / GNSS in Auto)
    ARMED --> EMERGENCY_STOP : Control Loss (IMU / Att / Tilt >65deg / WDT / Abort)
    FAILSAFE_ACTIVE --> EMERGENCY_STOP : Control Loss (IMU / Att / Tilt / WDT / Abort)
    FAILSAFE_ACTIVE --> DISARMED : Landed in RTL/LAND
    EMERGENCY_STOP --> DISARMED : Landed + Explicit Clear
```

---

## 2. Implementation Status Matrix (Implemented vs. Placeholder vs. Deferred vs. Unverified)

| Capability | M1 Implemented Behavior (Verified in Desktop SIL) | M1 Supervisory Placeholder (Pending M2) | Deferred / Hardware-Unverified |
| :--- | :--- | :--- | :--- |
| **Pre-Arm Gating** | Blocks arming on missing/stale/non-finite IMU, Battery, RC, Attitude, high throttle (`> 0.05`), or tripped watchdog | — | Hardware sensor self-tests & compass calibration (M2 / Phase 7) |
| **1. Low Battery** | `WARN` (`< 14.2 V`), `CRIT` (`< 13.4 V`), and `BATT_FAULT` (invalid/stale `> 2 s`/non-finite) block arming and transition `ARMED` -> `FAILSAFE_ACTIVE` | Sets supervisory target `VP_MODE_RTL` (if GNSS ok) or `VP_MODE_LAND`; forces `1000 us` disarmed PWM in M1 | Controlled autonomous `RTL` / vertical-velocity `LAND` (M2); physical ADC/power-module calibration (Phase 7) |
| **2. Comm Loss** | RC invalid/stale (`> 1 s`) or GCS heartbeat timeout (`> 3 s`) triggers `FAILSAFE_ACTIVE` | Sets supervisory target `VP_MODE_RTL` / `VP_MODE_LAND`; forces `1000 us` disarmed PWM in M1 | Actual RC failsafe integration (`TARANG-RC`/`REC BT-101`) & RF link testing (Phase 6 / 7) |
| **3. GNSS Failure** | Invalid/stale (`> 2 s`), fix `< 3D`, sats `< 6`, or invalid/high HDOP (`> 3.0`) blocks `POS_HOLD`/`AUTO_MISSION`/`RTL` and transitions airborne GNSS modes to `FAILSAFE_ACTIVE` | Sets supervisory target `VP_MODE_LAND`; forces `1000 us` disarmed PWM in M1 | `ALT_HOLD` fallback controller & GNSS driver integration (M2 / Phase 7) |
| **4. Sensor / Control Loss** | IMU invalid/stale/NaN, Attitude invalid/stale/NaN, or tilt `> VP_MAX_SAFE_TILT_RAD` (`65 deg` equiv.) immediately transitions to `EMERGENCY_STOP` and cuts motors (`1000 us`) | None — immediate motor cut | AHRS attitude estimator & sensor health filtering (B4.1) |
| **5. Mission Abort** | `vp_safety_trigger_emergency_stop` / `VP_MODE_EMERGENCY_STOP` immediately forces `EMERGENCY_STOP` and `1000 us` PWM | None — immediate motor cut | Graceful in-flight mission abort to `POS_HOLD`/`RTL` hover (M2) |
| **6. Watchdog & Landing** | HAL watchdog trip revokes PWM authorization immediately (`0`-tick at HAL boundary) and latches `EMERGENCY_STOP` | `VP_MODE_LAND` supervisory state only; **M1 does NOT perform controlled descent, hover, or landing** | Hardware WDT peripheral, `1000 Hz` timer ISR, and closed-loop descent `-0.7 m/s` (M2 / Phase 7) |

---

## 3. Fault Detection Latency & Timing Scope

- **Task Ordering Invariant ([vp_core.c](../firmware/core/vp_core.c)):** `safety_sup` (`50 Hz`, `20,000 us`) is registered **before** `fast_ctl` (`250 Hz`, `4,000 us`), guaranteeing that whenever both tasks run on the same scheduler step, supervisor fault evaluation and motor authorization revocation precede any fast-loop PWM write.
- **Worst-Case Fault Detection Latency (Nominal Polled M1 Schedule):**
  - **HAL Watchdog Trip:** Immediate (`0`-tick latency) inside `core_motor_auth_cb` / `vp_hal_pwm_is_authorized()`.
  - **Fast-Path Critical Faults (IMU, RC, Attitude, Watchdog via `vp_safety_fast_check`):** **1 fast-loop period = `4 ms` (`4,000 us` at `250 Hz`)** plus task execution time.
  - **`50 Hz` Supervisor-Only Faults (Battery, GNSS, GCS timeout via `vp_safety_update`):** **1 supervisor period = `20 ms` (`20,000 us` at `50 Hz`)** plus task execution time (assuming caller invokes `vp_core_step` at `<= 4 ms` intervals).
- **Simulation Timing vs. Hardware WCET:** Desktop SIL advances a deterministic virtual microsecond clock (`vp_sil_step(dt_us)`) on an `x86_64` host. Desktop tests verify logical ordering and period math only; they do **NOT** measure or validate `RV32IM` soft-float execution times, hardware interrupt jitter, or Worst-Case Execution Time (WCET) on ARIES v3 silicon (deferred to Phase 7).

---

## 4. Actuator Output Limits & Mixer Safety

- **Normalized Motor Output:** Clamped strictly to `[0.0f, 1.0f]` (`[1000, 2000] us` PWM when authorized and `ARMED`, `1000 us` locked whenever not authorized).
- **Idle Spin:** Armed idle floor `0.05` (`1050 us`) only when `ARMED`; `0.0` (`1000 us`) in all non-armed states (`BOOT_INIT`, `PREARM_FAIL`, `DISARMED`, `FAILSAFE_ACTIVE` in M1, `EMERGENCY_STOP`).
- **Anti-Saturation Mixing:** Collective thrust desaturation preserves roll/pitch differential authority before `[VP_ARMED_IDLE_NORM, 1.0f]` clamping; `NaN`/`Inf` inputs immediately force disarmed `1000 us` output.
