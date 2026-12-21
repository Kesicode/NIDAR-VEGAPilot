# VEGAPILOT Testing & Validation Guide

---

## 1. Test Pyramid

1. **C Unit Tests (`tests/unit/`):** Pure C tests validating math helpers, quaternion/Mahony convergence, PID anti-windup, Quad-X mixer saturation, MAVLink packet encoding/decoding, and mission state transitions.
2. **Integration Tests (`tests/integration/`):** Firmware SIL DLL + Python transport bridge + FastAPI backend + SQLite log verification.
3. **12-Scenario 6-DOF Simulation Suite (`tests/simulation/` & `simulation/scenarios/`):** Automated closed-loop physics tests evaluating original VEGAPILOT C firmware against NIDAR PS3 tolerances.
4. **Safety & Fault-Injection Tests (`tests/safety/`):** Boundary, NaN, arming lockout, watchdog timeout, and all 6 mandatory failsafe assertions.

---

## 2. Mandatory 12 Simulation Scenarios & Pass Criteria

| # | Scenario | Pass Criterion (Derived from NIDAR PS3 Rulebook) |
| :--- | :--- | :--- |
| 1 | **Basic Stabilization** | Roll/pitch settle within `±2.0 deg` from `15 deg` disturbance in `< 2.0 s`; stable hover `>= 30 s` |
| 2 | **Attitude Response** | Step response tracks roll/pitch/yaw setpoints with `< 15%` overshoot, zero steady-state divergence |
| 3 | **Altitude Control** | Altitude Hold maintains target within **`±1.0 m`** (target `< ±0.4 m`) for **`>= 30 s`** |
| 4 | **Position Control** | Position Hold maintains horizontal position within **`±3.0 m`** (target `< ±1.2 m`) for **`>= 30 s`** |
| 5 | **GPS Navigation** | Navigates cleanly between two outdoor coordinates, compensating mild wind |
| 6 | **5-Waypoint Mission** | Sequentially reaches all 5 waypoints, holds **`>= 5.0 s`** per WP, zero manual intervention |
| 7 | **Return-to-Home (RTL)** | Returns to launch `(0, 0)` within `< 2.0 m` and executes autonomous soft landing (`vz < 0.8 m/s`) -> auto-disarm |
| 8 | **Communication Loss** | Link drop triggers `RTL` within timeout (`<= 3.0 s`) and lands safely |
| 9 | **Low Battery** | Critical voltage sag triggers warning then `RTL`/`LAND` and safe disarm |
| 10 | **Sensor Failure** | Simulated IMU freeze/NaN detected within `< 50 ms`; triggers safe emergency response, never uncontrolled spin |
| 11 | **GNSS Failure** | GNSS loss rejects autonomous/PosHold and degrades safely to `ALT_HOLD` / `LAND` |
| 12 | **Emergency Mission Abort** | Abort command halts 5-WP mission within `< 100 ms`, transitions safely to hover/RTL/land |

---

## 3. Reporting Discipline
- Automated simulation runs produce structured JSON/Markdown test reports under `tests/simulation/reports/`.
- Every report explicitly tags **VEGAPILOT Original Firmware SIL** (never conflating PX4 SITL with VEGAPILOT firmware).
- Hardware-in-the-loop or flight claims are strictly forbidden until physical ARIES v3 tests are executed.
