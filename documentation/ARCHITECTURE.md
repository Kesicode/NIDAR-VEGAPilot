# VEGAPILOT System Architecture Specification

**Version:** 0.1.0 (Phase 0 Baseline)  
**Target MCU:** C-DAC ARIES v3 (THEJAS32 SoC, VEGA ET1031 RV32IM @ 100 MHz, 256 KB SRAM, 2 MB SPI Flash)  
**Host SIL:** Windows 10 x64 (3.8 GB RAM, Python 3.11 + C99 Shared Library)  

---

## 1. Architectural Principles

1. **Single-Source Flight Core:** All flight-critical algorithms (`sensors`, `estimator`, `control`, `navigation`, `mixer`, `flight_modes`, `failsafe`, `telemetry`) are written in **portable C99** with **zero dynamic heap allocation** (`malloc`/`free` forbidden in flight path) and compiled identically for both **Desktop SIL** and **ARIES v3 RISC-V**.
2. **Strict HAL Isolation:** Hardware specifics live strictly under `firmware/hal/` and `firmware/startup/`. Upper layers interact solely through opaque C HAL interfaces (`hal_time`, `hal_uart`, `hal_spi`, `hal_i2c`, `hal_pwm`, `hal_adc`, `hal_gpio`, `hal_watchdog`).
3. **Deterministic Bare-Metal Scheduling:**
   - **Implemented & Tested (M1):** Cooperative polled deterministic scheduler (`vp_scheduler_step(sched, now_us)`) driven by caller-supplied microsecond time, scheduling `fast_ctl` at **250 Hz** (`4000 us`), `safety_sup` at **50 Hz** (`20000 us`), and `heartbeat` at **10 Hz** (`100000 us`).
   - **Deferred Target (M2 / Phase 7):** Target **1000 Hz** hardware timer interrupt tick on ARIES v3 and optional promotion of the fast IMU/PID/PWM loop up to **400 Hz** (`2500 us`) pending soft-float `RV32IM` WCET timing validation.
4. **Transport-Independent Communication:** `firmware/telemetry` encodes/decodes **MAVLink v2** frames into a byte-stream ring buffer (`comm_link_t`), independent of whether transport is `TARANG TELE 86520` / `FxMesh V1.2` UART on hardware or UDP/pipe in simulation.
5. **Safety by Construction:** Motor outputs remain strictly locked at safe idle (`1000 us` / `0.0`) unless the HAL authorization callback reports an authorized flight state (`VP_ARM_ARMED` in M1; closed-loop failsafe descent/RTL controllers are deferred to M2). Desktop builds compile with `VEGAPILOT_DESKTOP_SIL=1`, enforcing virtual-only actuation.

---

## 2. High-Level System Diagram

```mermaid
flowchart LR
    subgraph SIM["Simulation / Hardware Layer"]
        PHY["Python 6-DOF Physics & Fault Injector"]
        HW["ARIES v3 (ET1031) + IMU/Baro/GNSS/RC/ESCs"]
    end

    subgraph FW["VEGAPILOT Firmware (Portable C99 Core)"]
        HAL["HAL (hal_sim.c | hal_aries_v3.c)"]
        SENS["Sensors & Calibration"]
        EST["Estimator (Mahony + Alt/Pos Fusion)"]
        CTRL["Cascaded PID + Mixer"]
        NAV["Mission & RTL Engine"]
        FS["Failsafe & Arming State Machine"]
        TLM["MAVLink v2 Telemetry & Logger"]
        HAL --> SENS --> EST --> CTRL --> HAL
        FS --> CTRL
        NAV --> CTRL
        EST --> TLM
        FS --> TLM
    end

    subgraph GCS["VEGAPILOT GCS"]
        BE["FastAPI + WebSocket + SQLite + pymavlink"]
        FE["React + TS + Tailwind + MapLibre GL JS"]
        BE <--> FE
    end

    PHY <-->|"C-DLL / ctypes @ 400 Hz"| HAL
    HW <-->|"MMIO / PLIC / UART / SPI / PWM"| HAL
    TLM <-->|"UDP/Pipe (SIL) or RF UART (Hardware)"| BE
```

---

## 3. Firmware Module Breakdown (`firmware/`)

| Directory | Responsibility | Update Rate |
| :--- | :--- | :--- |
| `core/` | Master state struct `vp_core_state_t`, polled scheduler (`250/50/10 Hz` in M1; `1000 Hz` HW timer tick deferred to Phase 7), boot init | `250 Hz` fast / `50 Hz` sup / `10 Hz` hb (M1) |
| `startup/` | `entry.S`, `link.lds` / `link1.lds` adapters (ARIES v3), desktop DLL entrypoints | Boot |
| `hal/` | Unified C99 interfaces + fail-closed PWM authorization + `hal_sim` (M1) + `hal_aries_v3` (Phase 7) | On-demand / ISR |
| `drivers/` | Device drivers: IMU (SPI/I2C), Baro, Mag, GNSS (UBX/NMEA), RC (SBUS/CRSF/PPM), PWM ESCs | `50–250 Hz` (target up to `400 Hz` deferred) |
| `sensors/` | Bias/scale calibration, 2nd-order Butterworth LPF, health & stuck-sensor detection | `250 Hz` (M2) |
| `estimator/` | Quaternion Mahony AHRS + Baro/Accel Z-estimator + GNSS/Accel N-E velocity/position fusion | `250 Hz` att / `50 Hz` pos (M2) |
| `control/` | Cascaded P-PID: Angle -> Rate (`roll`, `pitch`, `yaw`), Alt -> Climb-rate, Pos -> Vel -> Tilt | `250 Hz` inner / `50 Hz` outer (M2) |
| `mixer/` | Quad-X motor allocation, desaturation, hard `[0.0, 1.0]` limits (`1000–2000 us`) | `250 Hz` (M1; `400 Hz` deferred) |
| `flight_modes/` | `DISARMED`, `STABILIZE`, `ALT_HOLD`, `POS_HOLD`, `AUTO_MISSION`, `RTL`, `LAND`, `EMERGENCY_STOP` | `50 Hz` (M1/M2) |
| `navigation/` | 5+ waypoint mission table, acceptance radius, 5 s dwell timer, home point & RTL path | `20 Hz` (M2) |
| `failsafe/` | Pre-arm checks, battery monitor, RC/GCS link watchdog, GNSS health, attitude limit/fault | `50 Hz` (M1) |
| `telemetry/` | Minimal MAVLink v2 framing (`HEARTBEAT`, `SYS_STATUS`, `ATTITUDE`, `GLOBAL_POSITION_INT`, `MISSION_*`, `COMMAND_ACK`) | `10–20 Hz` (M5) |
| `logger/` | Fixed-size RAM ring buffer + UART/flash/SIL binary telemetry dump | `25–50 Hz` (M2/M5) |

---

## 4. ARIES v3 Memory & CPU Budget (256 KB SRAM Envelope)

Because `thejas32/link.lds` maps all code and data into **256 KB SRAM** (`250 KB` usable via XMODEM):

| Budget Item | Allocated Limit | Notes |
| :--- | :--- | :--- |
| `.text` + `.rodata` (Code & Constants) | `<= 128 KB` | `-Os`, `-ffunction-sections`, `--gc-sections`, subset MAVLink |
| `.data` + `.bss` (Static State & Ring Buffers) | `<= 48 KB` | Static telemetry/RX/log buffers, waypoint array (max 32 WPs) |
| Stack (`__stack_size`) | `16 KB` | Single bare-metal call stack + ISR trap frame (272 B/frame) |
| Heap (`__heap_size`) | `0–4 KB` | Unused in flight path |
| **Safety Headroom** | `>= 54 KB` | Unallocated margin within 250–256 KB SRAM |

**Soft-Float CPU Budget (`RV32IM @ 100 MHz`, `4000 us` per `250 Hz` frame):**
- Single-precision `float` software add/mul is estimated at ~30–80 cycles (~0.3–0.8 us) as an **unmeasured engineering hypothesis** (not yet benchmarked on ARIES v3 silicon).
- Design target inner-loop budget: `< 1,200 us` (`< 30%` CPU load at `250 Hz`), with `> 70%` **planned headroom** (not measured or demonstrated available execution time) for UART/SPI I/O, GNSS parsing, MAVLink framing, and logging. QEMU `RV32IM` is suitable only for functional testing and instruction-count analysis—QEMU instruction counts do **not** establish actual ARIES v3 processor cycles or WCET. Actual execution timing must be measured on ARIES v3 hardware (or using a validated cycle-accurate processor model) before Phase 7 flight, and the `250 Hz` timing target remains provisional until that validation.

---

## 5. Communication & Telemetry Budget (`communication/`)

**Supported MAVLink v2 Messages (Core Subset):**
- **Downlink (Drone -> GCS):** `HEARTBEAT` (1 Hz), `SYS_STATUS` (2 Hz), `BATTERY_STATUS` (2 Hz), `ATTITUDE` (10–20 Hz), `LOCAL_POSITION_NED` / `GLOBAL_POSITION_INT` (5–10 Hz), `GPS_RAW_INT` (2 Hz), `SERVO_OUTPUT_RAW` (5 Hz), `MISSION_CURRENT` (2 Hz), `STATUSTEXT` (event-driven), `COMMAND_ACK` (event-driven).
- **Uplink (GCS -> Drone):** `HEARTBEAT` (1 Hz), `COMMAND_LONG` (Arm/Disarm, Set Mode, RTL, Abort, Land), `MISSION_COUNT` / `MISSION_ITEM_INT` / `MISSION_REQUEST_LIST`, `PARAM_REQUEST_LIST` / `PARAM_SET`.
- **Bandwidth Estimate:** ~1.8–3.2 KB/s (~18–32 kbps), comfortably fitting inside standard **57,600 bps or 115,200 bps** RF telemetry links (`TARANG TELE 86520` / `FxMesh V1.2`).

---

## 6. Simulation Architecture (`simulation/`)

- **Physics (`simulation/models/`):** 6-DOF rigid-body quadrotor equations (mass, inertia tensor $I_{xx}, I_{yy}, I_{zz}$, motor thrust/drag quadratic model, first-order ESC/motor lag, wind gusts, ground contact plane).
- **Sensors & Faults (`simulation/models/`):** Configurable IMU bias/drift/noise, barometer noise/drift, magnetometer disturbance, GNSS CEP noise + delay + 1-Hz/5-Hz update rate, 4S battery discharge curve, and deterministic fault injectors (link drop, battery sag, GNSS loss, IMU freeze/spike).
- **C-SIL Adapter (`simulation/adapters/`):** Loads `vegapilot_sil.dll` via Python `ctypes`; steps `vp_sil_step(dt_us)` synchronously (`250 Hz` / `4000 us` nominal firmware cadence, or `400 Hz` physics sub-stepping in Phase 4), feeding telemetry frames over local UDP/WebSocket to `VEGAPILOT GCS`.

---

## 7. Ground Control Station Architecture (`gcs/`)

- **Backend (`gcs/backend/`):** FastAPI (`uvicorn`), async MAVLink/SIL transport adapter (`pymavlink` + JSON/WebSocket bridge), SQLite flight-log persistence (`flights`, `telemetry_samples`, `missions`, `alerts`).
- **Frontend (`gcs/frontend/`):** React + TypeScript + Vite + Tailwind CSS + MapLibre GL JS (bundled with offline canvas/grid fallback when map tiles are unavailable in competition arena).
- **12 Required Screens/Modules:**
  1. Main Dashboard (mission command center + quick status)
  2. Live Flight Monitoring (HUD + telemetry strip)
  3. Artificial Horizon (SVG/Canvas pitch/roll/heading/VSI/altitude tape)
  4. Map & GPS Tracking (MapLibre GL JS + offline grid fallback, track trail, home/WP markers)
  5. Mission Planner (interactive 5+ waypoint sequence builder & upload/download)
  6. Waypoint Editor (lat/lon/alt/hold-time/action table)
  7. Flight-Mode Selection (guarded mode switches + Arm/Disarm confirmation)
  8. Battery & System Monitoring (4S pack voltage, per-cell est., current, CPU/RAM/loop rate)
  9. Telemetry Dashboard (live charts for attitude, altitude, motors, link RSSI/packet loss)
  10. Flight Logs (SQLite mission replay & CSV/JSON export)
  11. System Diagnostics (sensor health flags, pre-arm checklist, param viewer)
  12. Failsafe Monitoring (active/latched alarms, trigger thresholds, emergency abort button)

---

## 8. Specialist Agent Ownership & Interface Governance

| Role | Owned Directories | Interface Boundary |
| :--- | :--- | :--- |
| **Systems Architect** | `documentation/ARCHITECTURE.md`, `firmware/core/` | Owns shared structs & HAL contracts |
| **Embedded Firmware & VEGA Researcher** | `firmware/hal/`, `firmware/startup/`, `firmware/drivers/` | Implements HAL contracts without altering core math |
| **Flight-Control Engineer** | `firmware/sensors/`, `estimator/`, `control/`, `mixer/`, `navigation/`, `flight_modes/` | Pure C99 consuming `hal_*` only |
| **Safety Reviewer** | `firmware/failsafe/`, `tests/safety/`, `documentation/SAFETY_CASE.md` | Enforces arming, limits, failsafe invariants |
| **Simulation Engineer** | `simulation/`, `tests/simulation/` | Interacts via `vp_sil_*` C ABI only |
| **Communication Engineer** | `communication/`, `firmware/telemetry/`, `gcs/communication/` | Owns MAVLink dialect & link framing |
| **GCS Developer** | `gcs/frontend/`, `gcs/backend/` | Consumes backend WebSocket/REST APIs |
| **QA Engineer** | `tests/unit/`, `tests/integration/`, `scripts/` | Verifies all builds, coverage, and scenario reports |
