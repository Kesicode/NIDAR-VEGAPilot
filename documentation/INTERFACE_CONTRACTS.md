# VEGAPILOT Firmware Interface Contracts (B4.0 Baseline)

- **Status:** B4.0 Interface Freeze (Revised per B4.0 Engineering Review)
- **Target Branch:** `feature/b4-preflight`
- **Blueprint:** `VEGAPILOT_Engineering_Architecture_B4_Spec_v1.md`
**Rule:** This document freezes coordinate frames, units, data contracts, timing rules, and safety boundaries before B4 algorithm implementation. Existing M1 verified behavior is explicitly distinguished from proposed B4 contracts.

---

## 1. Coordinate Frames, Body Origin & Gravity Sign Convention

### 1.1 Body Frame — FRD (Forward-Right-Down)
- **Frame Origin & IMU Lever-Arm Rule:**
  - The **Body FRD frame** has its origin at the **vehicle Center of Mass (CoM)** with axes aligned to the airframe principal forward (+X), right (+Y), and down (+Z) directions for rigid-body dynamics, control laws, and motor allocation.
  - The **IMU sensor** is physically mounted at an **IMU sensor origin** offset by lever arm $\mathbf{r}_{imu} = [r_x, r_y, r_z]^T$ from the CoM in Body FRD.
  - **Sensor Mounting Alignment:** Raw IMU measurements MUST be rotated by a fixed mounting alignment matrix/mapping into Body FRD axes before any estimator consumes them.
  - **Lever-Arm Consideration:** A non-zero $\mathbf{r}_{imu}$ introduces rotational specific-force coupling $\boldsymbol{\omega} \times (\boldsymbol{\omega} \times \mathbf{r}_{imu}) + \dot{\boldsymbol{\omega}} \times \mathbf{r}_{imu}$ at the accelerometer. If $\mathbf{r}_{imu}$ is significant on the final airframe, lever-arm compensation (or verified placement within tolerance) MUST be accounted for prior to flight.
- **Axes:**
  - **+X:** Forward (nose) | **-X:** Backward (tail)
  - **+Y:** Right (starboard) | **-Y:** Left (port)
  - **+Z:** Down (belly) | **-Z:** Up (roof)
- **Right-Hand Rule Rotations:**
  - **+Roll ($\phi$, around +X):** Right wing down (clockwise looking forward along +X).
  - **+Pitch ($\theta$, around +Y):** Nose up (clockwise looking right along +Y).
  - **+Yaw ($\psi$, around +Z):** Nose right (clockwise looking down from above along +Z).
- **Status:** **Existing (M1)** in [vp_mixer.h](../firmware/mixer/vp_mixer.h) and [test_sil_dll.py](../tests/integration/test_sil_dll.py). **Frozen for B4.**

### 1.2 World Frame — NED (North-East-Down)
- **Origin:** Validated local tangent-plane home origin $(lat_0, lon_0, alt_0)$ established before GNSS-dependent flight.
- **Axes:**
  - **+X:** North | **-X:** South
  - **+Y:** East | **-Y:** West
  - **+Z:** Down (into ground) | **-Z:** Up
- **Altitude Interface Convention (B4):**
  - Internal NED vertical position `z_ned_m` and velocity `vz_ned_mps` are **positive DOWN**.
  - Mode/setpoint altitude-above-home `alt_m` (e.g., `ALT_HOLD`, `POS_HOLD`, `LAND`) is **positive UP**, where `alt_m = -z_ned_m` and climb rate `climb_mps = -vz_ned_mps`.
  - Every vertical variable name MUST carry its sign/frame (`_ned_m` vs `alt_m` / `climb_mps`).
- **Status:** **Proposed (B4)** — not yet implemented in M1 firmware.

### 1.3 Gravity & Accelerometer Specific-Force Sign Convention (**Frozen for B4**)
- **World NED Gravity Vector:** $\mathbf{g}_{NED} = [0,\; 0,\; +g]^T$ where $g \approx 9.80665\text{ m/s}^2$ (+Z Down).
- **Accelerometer Measurement Model:** An ideal accelerometer measures **specific force** $\mathbf{f}_B = \mathbf{a}_{kinematic,B} - \mathbf{g}_B$.
- **Stationary Level Vehicle (Body FRD aligned with World NED, $\mathbf{a}_{kinematic} = \mathbf{0}$):**
  - `accel_mps2 = [0.0f, 0.0f, -9.80665f]` m/s² (negative Z in Body FRD, consistent with existing M1 SIL input `az = -9.81` in [test_sil_dll.py](../tests/integration/test_sil_dll.py)).

---

## 2. Standard Units & B4.0 Radian Migration Schedule

- **Frozen Decision:** All internal firmware state, estimator outputs, safety tilt checks, and controller interfaces MUST use **radians (`rad`)** and **radians/second (`rad/s`)** (`roll_rad`, `pitch_rad`, `yaw_rad`, `rate_rad_s`). No mixed internal degree/radian interfaces are permitted.
- **Scheduled B4.0 Migration (Mandatory Before Mahony AHRS Implementation):**
  - `vp_attitude_t` in [vp_types.h](../firmware/core/vp_types.h) currently exposes `roll_deg`/`pitch_deg`/`yaw_deg` and [vp_arming.c](../firmware/failsafe/vp_arming.c) compares against `VP_MAX_SAFE_TILT_DEG`.
  - **B4.0 Migration Scope:** Before any Mahony AHRS code is written in B4.1, migrate `vp_attitude_t` to `roll_rad`, `pitch_rad`, `yaw_rad`, replace `VP_MAX_SAFE_TILT_DEG` with `VP_MAX_SAFE_TILT_RAD`, and update all internal consumers and existing tests in lockstep ([vp_arming.c](../firmware/failsafe/vp_arming.c), [vp_sil_api.c](../firmware/core/vp_sil_api.c), [test_arming.c](../tests/unit/test_arming.c), [test_sil_dll.py](../tests/integration/test_sil_dll.py), [test_safety_invariants.py](../tests/safety/test_safety_invariants.py)).

| Quantity | Internal Firmware Unit | Suffix Convention | Boundary Exceptions |
| :--- | :--- | :--- | :--- |
| Angles (Euler, tilt, heading) | **Radians (`rad`)** | `_rad` | Degrees (`_deg`) ONLY at MAVLink/GCS UI boundaries |
| Angular rates (gyro, rate SP) | **Radians/sec (`rad/s`)** | `_rad_s` (M1 IMU uses `gyro_rps`) | — |
| Linear acceleration / specific force | **m/s²** | `_mps2` | — |
| Linear position / altitude | **Metres (`m`)** | `_m` | GNSS geodetic `lat_deg`, `lon_deg` (`double`) at GNSS boundary only |
| Linear velocity | **Metres/sec (`m/s`)** | `_mps` | — |
| Controller `dt` | **Seconds (`float`)** | `dt_s` | — |
| Timestamps & periods | **Monotonic microseconds (`uint32_t`)** | `_us` | Timeout constants in ms (`_MS`) converted to `us` |
| Normalized axis effort / thrust | **Dimensionless `[0.0f, 1.0f]` / `[-1.0f, 1.0f]`** | `_norm` | — |
| ESC actuator command | **Microseconds (`uint16_t`)** | `_us` (`[1000, 2000]`) | — |
| Pressure (barometer) | **Pascals (`Pa`)** | `_pa` | — |
| Magnetic field (optional mag) | **Microtesla (`uT`)** | `_ut` | — |
| Battery voltage / current | **Volts (`V`), Amperes (`A`), Percent (`%`)** | `_v`, `_a`, `_pct` | — |

---

## 3. Attitude, Quaternion Integration & Mahony AHRS Contract

### 3.1 Quaternion Representation & Multiplication (**Proposed B4**)
- **Storage Ordering:** Scalar-first **`(w, x, y, z)`** stored as `float q[4]` (`q[0]=w, q[1]=x, q[2]=y, q[3]=z`).
- **Name & Transformation Direction:** **`q_ned_from_body`** maps vectors from **Body FRD** into **World NED**:
  $$\mathbf{v}_{NED} = q_{ned\_from\_body} \otimes \begin{bmatrix}0 \\ \mathbf{v}_{body}\end{bmatrix} \otimes q_{ned\_from\_body}^*$$
  where the conjugate is $q^* = (w, -x, -y, -z)$.
- **Hamilton Product ($c = a \otimes b$):**
  - $c_w = a_w b_w - a_x b_x - a_y b_y - a_z b_z$
  - $c_x = a_w b_x + a_x b_w + a_y b_z - a_z b_y$
  - $c_y = a_w b_y - a_x b_z + a_y b_w + a_z b_x$
  - $c_z = a_w b_z + a_x b_y - a_y b_x + a_z b_w$
- **Identity Quaternion:** `(1.0f, 0.0f, 0.0f, 0.0f)` represents Body FRD aligned with World NED (level, nose North).
- **Normalization & Divergence Guard:**
  - Normalize after every integration step.
  - If $\|q\| < 10^{-6}$ or any component is non-finite (`NaN`/`Inf`), **do not fabricate a level quaternion**; set `valid = false`, `heading_valid = false`, and raise an attitude fault.

### 3.2 Quaternion Integration, Bias Correction & Mahony Feedback (**Proposed B4**)
- **Kinematics Propagation Equation:** For `q_ned_from_body` and Body FRD corrected angular velocity $\boldsymbol{\omega}_{corr}$ (`rad/s`):
  $$\dot{q} = \frac{1}{2}\, q_{ned\_from\_body} \otimes \begin{bmatrix}0 \\ \boldsymbol{\omega}_{corr}\end{bmatrix}$$
- **Body FRD Error Convention & Mahony Update Equations:**
  1. **Accelerometer Gravity Error (Body FRD):** When accelerometer magnitude $\|\mathbf{a}_{meas}\|$ and motion conditions indicate gravity is a reliable reference (attenuated/inhibited under strong translational acceleration or vibration), define normalized unit vectors in Body FRD ($\mathbf{g}_{ned} = [0, 0, +1]^T$):
     $$\mathbf{g}_{meas\_body} = \operatorname{normalize}(-\mathbf{a}_{meas\_body})$$
     $$\mathbf{g}_{pred\_body} = q^* \otimes [0,\; \mathbf{g}_{ned}] \otimes q$$
     $$\mathbf{e}_{acc} = \mathbf{g}_{meas\_body} \times \mathbf{g}_{pred\_body}$$
  2. **Optional Magnetometer Error (Body FRD):** Only if a calibrated, healthy magnetometer is present, compute the heading cross-product error in Body FRD using the same convention ($\mathbf{e}_{mag} = \mathbf{m}_{meas\_body} \times \mathbf{m}_{pred\_body}$, where $\mathbf{m}_{pred\_body} = q^* \otimes [0,\; \mathbf{m}_{ned}] \otimes q$), and sum $\mathbf{e} = \mathbf{e}_{acc} + \mathbf{e}_{mag}$ (otherwise $\mathbf{e} = \mathbf{e}_{acc}$).
  3. **Corrected Gyro Rate & Bias Update:**
     $$\boldsymbol{\omega}_{corr} = \boldsymbol{\omega}_{measured} - \hat{\mathbf{b}}_g + K_p\,\mathbf{e}$$
     $$\dot{\hat{\mathbf{b}}}_g = -K_i\,\mathbf{e}$$
     Apply anti-windup clamping to $\hat{\mathbf{b}}_g$, integrate $\dot{q}$ over validated `dt_s`, and renormalize `q_ned_from_body`.

### 3.3 Euler Extraction & Wrapping (**Proposed B4**)
- **Sequence:** Intrinsic aerospace **ZYX** (yaw $\psi$, pitch $\theta$, roll $\phi$) extracted from `q_ned_from_body`:
  - `roll_rad` $\phi \in (-\pi, \pi]$
  - `pitch_rad` $\theta \in [-\pi/2, \pi/2]$ (argument to `asinf` clamped strictly to `[-1.0f, 1.0f]` to prevent `NaN` at gimbal lock)
  - `yaw_rad` $\psi \in (-\pi, \pi]$ (wrapped via `atan2f` / `[-pi, pi]`)

### 3.4 Mahony AHRS Input/Output & Heading Limitations (**Proposed B4 — Absent in M1**)
- **Inputs:**
  - `const vp_imu_sample_t *imu`: Calibrated, FRD-aligned `accel_mps2[3]` and `gyro_rps[3]` (`rad/s`), monotonic `timestamp_us`, `valid`.
  - `const vp_mag_sample_t *mag`: Optional (`NULL` if no magnetometer is fitted/selected). Consumed ONLY when `mag->valid == true`, calibrated, axis-aligned to FRD, and passing health checks.
  - `dt_s`: Computed from consecutive valid IMU timestamps; reject duplicate, zero, negative, or invalid `dt_s` without integrating.
- **6-Axis Heading Limitation & `heading_valid`:**
  - A **six-axis IMU (gyro + accelerometer)** can observe gravity to stabilize roll and pitch, but **cannot independently establish or observe absolute heading (yaw)**; yaw will drift over time.
  - **GNSS course aiding** can constrain yaw only while moving horizontally above a validated ground-speed threshold with healthy 3D GNSS fix quality; it is **not** a reliable heading source while stationary or hovering.
  - Therefore, `vp_attitude_estimate_t` MUST expose an explicit `bool heading_valid` flag. When no validated magnetometer or active GNSS course aid is available, `heading_valid = false`, and heading-dependent modes (`POS_HOLD`, `AUTO_MISSION`, `RTL`) MUST be blocked or degraded per safety policy.
- **Outputs (`vp_attitude_estimate_t`):**
  - `uint32_t timestamp_us` (latest valid IMU timestamp)
  - `float q_ned_from_body[4]` (`w, x, y, z`)
  - `float roll_rad`, `pitch_rad`, `yaw_rad`
  - `float rate_rad_s[3]` (bias-corrected, filtered Body FRD angular rates)
  - `bool valid` (finite, normalized, fresh IMU update)
  - `bool heading_valid` (true only with validated heading reference)

---

## 4. Sensor Interfaces

### 4.1 Existing M1 Sensor Structs ([vp_types.h](../firmware/core/vp_types.h))
- **IMU (`vp_imu_sample_t`):** `uint32_t timestamp_us`, `float accel_mps2[3]`, `float gyro_rps[3]`, `bool valid`. Timeout: `VP_IMU_TIMEOUT_MS = 20U`.
- **Battery (`vp_battery_sample_t`):** `uint32_t timestamp_us`, `float voltage_v`, `float current_a`, `float remaining_pct`, `bool valid`. Timeout: `VP_BATTERY_TIMEOUT_MS = 2000U`.
- **GNSS (`vp_gnss_sample_t`):** `uint32_t timestamp_us`, `double lat_deg`, `double lon_deg`, `float alt_m`, `uint8_t fix_type`, `uint8_t satellites`, `float hdop`, `bool valid`. Timeout: `VP_GNSS_TIMEOUT_MS = 2000U`. Health requires `fix_type >= 3`, `satellites >= 6`, `0 < hdop <= 3.0f`.

### 4.2 Proposed B4 Hardware-Agnostic Sensor Contracts (`firmware/sensors/`)
No hardware-specific register maps or unverified sensor models are assumed here:
- **Barometer (`vp_baro_sample_t`, Proposed B4):**
  ```c
  typedef struct {
      uint32_t timestamp_us;
      float pressure_pa;     /* Pascals (> 0, finite) */
      float temperature_c;   /* Degrees C (finite) */
      float alt_rel_m;       /* Relative barometric altitude above ground ref, positive UP (m) */
      float ref_pressure_pa; /* Ground reference pressure captured at init/pre-arm (Pa) */
      bool valid;
  } vp_baro_sample_t;
  ```
  - **Relative Altitude Rule:** Default barometer altitude output is `alt_rel_m` computed relative to `ref_pressure_pa` captured during stationary ground initialization. **Do not claim MSL (`alt_msl_m`) accuracy without a validated altitude datum** (such as surveyed elevation or validated GNSS datum).
  - Stale, non-finite, non-positive pressure, and rapid discontinuity/spike readings MUST set `valid = false`.
- **Magnetometer (`vp_mag_sample_t`, Proposed B4, Optional):**
  ```c
  typedef struct {
      uint32_t timestamp_us;
      float field_ut[3];     /* Body FRD calibrated magnetic field (uT) */
      bool valid;
  } vp_mag_sample_t;
  ```
  - Must pass calibration, FRD axis alignment, finite, non-zero norm, and disturbance/freeze checks before Mahony yaw aiding.
- **GNSS Velocity Extension (Proposed B4):** Add `float vel_ned_mps[3]` and `bool vel_valid` for `POS_HOLD` horizontal velocity and GNSS course-aiding checks.
- **Sensor Pipeline Rule:** `firmware/sensors/` performs axis remapping to FRD, bias/scale calibration, low-pass filtering, NaN/Inf/range validation, and freeze/stuck detection before estimators consume any sample. Invalid or stale samples MUST NEVER be treated as `0.0f` healthy values.

---

## 5. RC Input Interface

### 5.1 Contract ([vp_types.h](../firmware/core/vp_types.h) — Existing M1)
```c
typedef struct {
    uint32_t timestamp_us;
    float roll;       /* [-1, 1] */
    float pitch;      /* [-1, 1] */
    float yaw;        /* [-1, 1] */
    float throttle;   /* [0, 1]  */
    bool link_ok;
} vp_rc_input_t;
```
- **Freshness & Validity:** `VP_RC_TIMEOUT_MS = 1000U` (**provisional**, see §9.3); `link_ok == true`; all channels finite; `throttle` in `[-0.05f, 1.05f]` for health, and `<= VP_THROTTLE_ARM_MAX` (`0.05f`) to arm.
- **Positive Command Polarity (Body FRD):**
  - `roll > 0`: right roll (+X, right wing down)
  - `pitch > 0`: pitch nose up (+Y)
  - `yaw > 0`: right yaw (+Z, clockwise from above)
  - `throttle`: `0.0f` = idle/minimum collective thrust, `1.0f` = maximum collective thrust

---

## 6. Motor Interfaces & Normalized Control Effort Feedback

### 6.1 Software Quad-X Convention ([vp_mixer.h](../firmware/mixer/vp_mixer.h), [vp_mixer.c](../firmware/mixer/vp_mixer.c) — Existing M1)
- **Channel Count:** `VP_MOTOR_COUNT = 4U` (`0..3`)
- **Software Motor Order & Rotation Convention (Body FRD):**
  - `Motor 0`: Front-Right (CCW) $\rightarrow t - r + p + y$
  - `Motor 1`: Rear-Left (CCW) $\rightarrow t + r - p + y$
  - `Motor 2`: Front-Left (CW) $\rightarrow t + r + p - y$
  - `Motor 3`: Rear-Right (CW) $\rightarrow t - r - p - y$
- **Normalized Output & PWM Conversion:**
  - **Disarmed / Unauthorized:** `norm[i] = 0.0f`, `pwm_us[i] = 1000U` (`VP_PWM_DISARMED_US`).
  - **Armed:** `norm[i]` clamped to `[0.05f, 1.0f]` (`VP_ARMED_IDLE_NORM = 0.05f`), `pwm_us[i] = round(1000 + norm[i] * 1000)` clamped to `[1050U, 2000U]`.
  - **NaN/Inf Input:** Forces `vp_mixer_output_disarmed()` and returns `VP_ERR_NAN`.

> [!WARNING]
> **Pending Hardware Verification:** The Quad-X motor numbering (`0..3`), rotation directions (`CW`/`CCW`), propeller orientation, and ESC signal protocol (`1000–2000 us` PWM) are software conventions only. Physical wiring, ESC mapping, propeller orientation, and motor spin directions remain **unverified** until propeller-free bench testing on ARIES v3 hardware (Phase 7).

### 6.2 Normalized Axis-Control Effort & Allocator Feedback (**Proposed B4.1**)
- **No Physical Torque Claim:** Normalized controller outputs (`roll_norm`, `pitch_norm`, `yaw_norm` in `[-1.0f, 1.0f]` and `thrust_norm` in `[0.0f, 1.0f]`) represent **normalized dimensionless axis-control effort** (`vp_axis_effort_t`), **NOT** physical torque in $\text{N}\cdot\text{m}$ or thrust in $\text{N}$. Physical torque units require an experimentally calibrated motor/propeller/inertia model.
- **Why M1 `bool saturated` is Insufficient:** A single boolean cannot tell the rate/attitude/altitude PIDs which axis hit a motor limit, risking integrator windup on wrong or unsaturated axes.
- **Proposed `vp_allocation_feedback_t`:**
  - `bool thrust_saturated_high`, `thrust_saturated_low`
  - `bool roll_saturated`, `pitch_saturated`, `yaw_saturated`
  - `float allocated_effort_norm[4]` (`[thrust, roll, pitch, yaw]` normalized effort realized by the software allocator after clamping/desaturation) and/or per-axis authority headroom `[0.0f, 1.0f]`
  - **Distinction:** `allocated_effort_norm` is strictly **allocator-reported normalized effort/headroom** for PID anti-windup—not physically measured or calibrated achieved torque.
  - Allocator preserves roll/pitch authority preferentially via collective thrust shift and yaw-priority reduction before clamping.

---

## 7. Controller Interfaces & Position-to-Attitude Mapping (**Proposed B4 — Absent in M1**)

All controllers are allocation-free C99, accept validated `dt_s > 0.0f`, and support deterministic reset and bumpless mode entry:

1. **Body-Rate PID (`250 Hz`):**
   - **Inputs:** `vp_rate_setpoint_t` (`roll_rad_s`, `pitch_rad_s`, `yaw_rad_s`), measured `rate_rad_s[3]`, `dt_s`, `vp_allocation_feedback_t` (for per-axis conditional integration / back-calculation anti-windup).
   - **Output:** `vp_axis_effort_t` (`roll_norm`, `pitch_norm`, `yaw_norm` in `[-1.0f, 1.0f]`).
   - **Rules:** Derivative on measured rate (avoids setpoint kick), documented LPF on gyro derivative, clamped integrators and outputs.
2. **Attitude Controller (`250 Hz`):**
   - **Inputs:** `vp_attitude_setpoint_t` (`roll_rad`, `pitch_rad`, `yaw_rate_rad_s` or `yaw_rad` when `heading_valid`, `thrust_norm`), `vp_attitude_estimate_t`, `dt_s`.
   - **Output:** `vp_rate_setpoint_t` (`roll_rad_s`, `pitch_rad_s`, `yaw_rad_s`).
3. **Altitude Hold Controller (`50 Hz`):**
   - **Inputs:** `vp_altitude_setpoint_t` (`alt_m` positive UP, or `climb_mps`), `vp_vertical_state_t` (`alt_m`, `climb_mps`, `valid`), `dt_s`, thrust saturation feedback.
   - **Output:** `vp_thrust_command_t` (`thrust_norm` in `[0.0f, 1.0f]` around hover thrust).
4. **Position Hold Controller (`20–50 Hz`) & Position-to-Attitude Transformation:**
   - **Inputs:** `vp_local_position_setpoint_t` (`pos_ned_m[2]`), `vp_local_state_t` (`pos_ned_m[2]`, `vel_ned_mps[2]`, `valid`), `yaw_rad` (requires `heading_valid == true`), `dt_s`.
   - **Output:** `vp_attitude_setpoint_t` (`roll_rad`, `pitch_rad` clamped to configured max tilt limit).
   - **Small-Angle NED-to-FRD Tilt Mapping:** Given desired horizontal acceleration $(a_{north}, a_{east})$ in World NED ($\text{m/s}^2$) and valid heading $\psi = \text{yaw\_rad}$:
     $$\text{roll}_{sp} = \frac{-a_{north}\sin(\psi) + a_{east}\cos(\psi)}{g}$$
     $$\text{pitch}_{sp} = -\frac{a_{north}\cos(\psi) + a_{east}\sin(\psi)}{g}$$
   - **Assumptions & Limits:** Validated `heading_valid == true`, small tilt angles ($\sin\theta \approx \theta$, $\cos\theta \approx 1$), near-hover thrust ($\approx mg$), and strict clamping of $\text{roll}_{sp}, \text{pitch}_{sp}$ to `[-\text{max\_tilt\_rad}, +\text{max\_tilt\_rad}]`.

---

## 8. Timing & Scheduler Contract

### 8.1 Frozen B4 Execution Rates vs. Simulation Substeps
- **Firmware Controller Rates (Frozen for B4):**
  - `fast_ctl` (sensor checks + Mahony AHRS + attitude/rate PID + mixer + safety gate): **250 Hz (`4,000 us`)**.
  - `safety_sup` (supervisor checks, mode eligibility, recovery/latching): **50 Hz (`20,000 us`)**, registered **before** `fast_ctl`.
  - `altitude_outer`: **50 Hz (`20,000 us`)**.
  - `position_outer`: **20–50 Hz (`20,000–50,000 us`)**.
  - `telemetry`: **10–20 Hz** | `logger`: **25–50 Hz** | `heartbeat`: **10 Hz (`100,000 us`)**.
- **Physics Simulation Substeps vs. Firmware Frequency:**
  - The Python 6-DOF physics simulator may integrate rigid-body dynamics at a finer substep rate (e.g., `400 Hz`, `500 Hz`, or `1000 Hz`) for numerical accuracy, while stepping the C firmware core `vp_sil_step(dt_us)` at the frozen **250 Hz (`4,000 us`)** firmware cadence (or advancing virtual time in substeps where the scheduler only fires `fast_ctl` every `4,000 us`).

### 8.2 Wraparound, `dt_s` Bounds & Missed-Sample Handling
- **Wraparound-Safe Arithmetic:** `uint32_t elapsed = now_us - last_us;` using `VP_HALF_U32_RANGE` (`0x80000000U`). Future sample timestamps are rejected beyond `VP_MAX_FUTURE_TIMESTAMP_US` (`4000U`).
- **No Catch-Up Replay ([vp_scheduler.c](../firmware/core/vp_scheduler.c)):** If `elapsed >= 2 * period_us`, increment `overrun_count` and resync `last_run_us = now_us`; never replay missed control ticks.
- **How B4 Controllers Determine Acceptable `dt_s` Limits & Handle Missed Samples:**
  - Each periodic controller/estimator validates measured `dt_s` against a bounded window `[dt_min_s, dt_max_s]` anchored to its configured nominal task period $T_{nom} = 1 / f_{task}$ (e.g., $4\text{ ms}$ for `fast_ctl`, $20\text{ ms}$ for `altitude_outer`). Exact `dt_min_s` / `dt_max_s` tolerance bounds remain **Pending SIL & Target Timing Verification** (do not invent unverified constants).
  - If `dt_s <= 0.0f`, `!isfinite(dt_s)`, or `dt_s > dt_max_s` (missed sample / stall):
    1. **Do NOT integrate** PIDs, filters, or Mahony quaternion/bias states with the invalid `dt_s`.
    2. Increment a missed/invalid-`dt` diagnostic counter and flag the timing fault.
    3. Hold or safely invalidate the affected outer-loop output; if fast-loop timing exceeds safety freshness limits, escalate via the safety supervisor.

---

## 9. Safety, Fault-Response Decision Table & Provisional Thresholds

### 9.1 Fail-Closed Safety & NaN/Inf Rejection ([vp_arming.c](../firmware/failsafe/vp_arming.c), [vp_hal_sim.c](../firmware/hal/vp_hal_sim.c) — Existing M1)
- `vp_hal_pwm_write_us()` is fail-closed: if unauthorized, it forces `1000 us` and returns `VP_ERR_SAFETY_LOCK`.
- Invalid, stale, or `NaN`/`Inf` sensor values never evaluate as `0.0f` healthy measurements.

### 9.2 Fault-Response Decision Table & `MISSION_ABORT` Separation
- **Existing M1 Implementation:** `VP_ARM_FAILSAFE_ACTIVE` and `VP_ARM_EMERGENCY_STOP` both revoke motor authorization, resulting in `1000 us` disarmed PWM (`VP_PWM_DISARMED_US`), and `vp_sil_command_emergency_stop()` conflates `VP_FS_MISSION_ABORT` with `EMERGENCY_STOP`.
- **Proposed B4 / B4.3 Safety Policy:** Airborne fault-response decisions remain **subject to hazard analysis and safety review**. Do **not** claim that immediate motor cutoff is a validated safe airborne response, and do **not** weaken watchdog or critical fault protections:

| Fault / Condition | Context | Existing M1 Behavior vs. Proposed B4.3 Policy | Motor Authority |
| :--- | :--- | :--- | :--- |
| **Any pre-arm or sensor fault** | On ground (`DISARMED` / `PREARM_FAIL` / `BOOT_INIT` / landed) | Block arming (`VP_ARM_PREARM_FAIL`), latch/report reason | Strictly disarmed (`1000 us`) |
| **Mission Abort (`MISSION_ABORT`)** | Airborne, estimator & inner loop healthy | **B4.3:** Stop mission progression; transition to safe controlled mode (`POS_HOLD` / B5 `RTL` / `LAND`) — **distinct from `EMERGENCY_STOP`** | Authorized via normal/recovery closed-loop path |
| **Recoverable fault (RC loss, GCS loss, GNSS loss in GNSS mode, low battery)** | Airborne, **Mahony AHRS & inner attitude/rate loop healthy** | **M1:** Revokes motor auth (`1000 us`). **B4.3:** Enter `VP_ARM_FAILSAFE_ACTIVE` with validated closed-loop recovery (`LAND`, `ALT_HOLD` on GNSS loss, or B5 `RTL` when proven) | Restricted closed-loop recovery authority ONLY while estimator & inner controller remain healthy |
| **IMU or attitude-estimation failure (`IMU_FAULT`, `ATTITUDE_FAULT`, `ATTITUDE_LIMIT`)** | Airborne | **M1:** Motor auth revoked (`1000 us` disarmed PWM) in `VP_ARM_EMERGENCY_STOP`. **B4.3:** Non-bypassable critical fault; airborne fault-response action remains **Pending Safety Review / Hazard Analysis** | Critical fault — never bypassed or weakened |
| **Inner-loop control failure / divergence** | Airborne | **B4.3:** Non-bypassable critical fault; latch fault and execute hazard-reviewed emergency action (**Pending Safety Review / Hazard Analysis**) | Critical fault — never bypassed or weakened |
| **Hardware watchdog failure (`VP_FS_WATCHDOG`)** | Ground or Airborne | **M1:** HAL/watchdog revokes motor auth (`1000 us`). **B4.3:** Non-bypassable hardware/HAL protection preserved; airborne response remains **Pending Safety Review / Hazard Analysis** | Immediately revoked (`1000 us` at HAL boundary) |

### 9.3 Provisional Thresholds (**Not Approved for Flight**)
- `VP_BATT_ARM_MIN_V = 14.0f`, `VP_BATT_WARN_V = 14.2f`, `VP_BATT_CRIT_V = 13.4f`, `VP_RC_TIMEOUT_MS = 1000U`, `VP_GCS_TIMEOUT_MS = 3000U`, `VP_GNSS_TIMEOUT_MS = 2000U`, and `VP_WATCHDOG_TIMEOUT_MS = 50U` in [vp_config.h](../firmware/core/vp_config.h) are **provisional SIL constants**. They are **NOT** approved flight-safety thresholds until the actual battery chemistry/cell-count/under-load voltage sag, RC receiver failsafe behavior, and ESC/hardware watchdog timing are verified.

---

## 10. B4.0 Contract Test Specification

Before implementing B4.1–B4.3 algorithms, add unit tests covering all frozen contracts:
1. **Quaternion Rotation, Integration & Sign Tests:**
   - `q_ned_from_body` identity `(1,0,0,0)` preserves Body FRD vectors; +90° yaw rotates Body `+X` to World `+Y` (East).
   - Propagating $\dot{q} = \frac{1}{2} q \otimes [0, \boldsymbol{\omega}_{body}]$ with $+\omega_x > 0$ produces $+\text{roll\_rad}$ (right wing down), $+\omega_y > 0$ produces $+\text{pitch\_rad}$ (nose up), and $+\omega_z > 0$ produces $+\text{yaw\_rad}$ (nose right).
   - Near-zero (`< 1e-6`) or `NaN`/`Inf` quaternions set `valid = false`.
2. **Gravity, Specific-Force & Mahony Convergence Sign Test:**
   - Stationary level FRD accelerometer `[0, 0, -9.80665]` m/s² produces zero tilt error ($\mathbf{e}_{acc} = \mathbf{0}$) when `q_ned_from_body = (1,0,0,0)`.
   - **Positive Roll Estimation Error Convergence Test:** With level stationary accelerometer `[0, 0, -9.80665]` m/s² and zero gyro rate, initialize `q_ned_from_body` with a negative roll estimate error (e.g., estimated roll $< 0$ while true roll $= 0$, so true minus estimated roll error $> 0$); verify $\mathbf{e}_{acc,x} > 0$, producing a positive roll rate correction $\omega_{corr,x} > 0$ that converges `roll_rad` toward $0$ rather than diverging.
3. **Position-to-Attitude Sign Tests:** At $\psi = 0$ (facing North), $+a_{north} > 0$ produces $\text{pitch}_{sp} < 0$ (nose down), and $+a_{east} > 0$ produces $\text{roll}_{sp} > 0$ (right wing down); at $\psi = +\pi/2$ (facing East), $+a_{east} > 0$ produces $\text{pitch}_{sp} < 0$; outputs clamp to max tilt.
4. **Sensor Timestamps & Freshness:** `UINT32_MAX` rollover continuity, `VP_MAX_FUTURE_TIMESTAMP_US` (`4000 us`) future-skew boundary, stale sample rejection, and invalid/non-finite sample rejection (never treated as `0.0f`).
5. **Controller `dt_s` Guards:** Rejection of `dt_s <= 0.0f`, `NaN`/`Inf`, and `dt_s > dt_max_s` without integrator or filter corruption.
6. **RC Polarity & Bounds:** Positive `roll`, `pitch`, `yaw` in `[-1, +1]` and `throttle` in `[0, 1]` map to expected FRD sign directions; out-of-range/NaN RC inputs fail health checks.
7. **Mixer Signs & Output Bounds:** Independent `+roll`, `+pitch`, `+yaw` commands produce the exact §6.1 motor differentials; armed outputs stay in `[0.05, 1.0]` (`[1050, 2000] us`); disarmed and `NaN` inputs force `0.0f` (`1000 us`).
8. **Fail-Closed Safety & Authority:** Unauthorized `vp_hal_pwm_write_us()` returns `VP_ERR_SAFETY_LOCK` and forces `1000 us`; watchdog and critical control-loss faults cannot be bypassed.
