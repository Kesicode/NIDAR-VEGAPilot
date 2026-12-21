# VEGAPILOT Requirements & Traceability Matrix

**Source Authority:** [NIDAR-26-27-Rulebook-Ver_2_2.pdf](file:///c:/Users/HP/Desktop/drone/research/nidar_official/NIDAR-26-27-Rulebook-Ver_2_2.pdf) (downloaded from `https://www.nidar.org.in/fallback/NIDAR-26-27-Rulebook-Ver_2_2.pdf`).

---

## 1. Functional, Safety & Competition Requirements

### A. Hardware & Indigenous Compliance Requirements
- **REQ-HW-01 (Rule 8.32, PS3 §1/§5):** ARIES v3 (VEGA ET1031 / THEJAS32) shall be the sole flight-control processing unit. No secondary MCU, companion computer, or external flight controller may assist stabilization, estimation, navigation, control, motor mixing, communication, or failsafe logic.
- **REQ-HW-02 (Rule 8.42–8.43, Annexure 7):** Zero Chinese-origin components shall be used in the autopilot. Full BOM with manufacturer, model, origin, supplier, and invoices shall be maintained.
- **REQ-HW-03 (Verified ARIES v3 Spec):** Total firmware image (`.text` + `.rodata` + `.data` + `.bss` + stack + heap) shall fit within **256 KB SRAM** (target budget: `<= 180 KB` compiled static footprint + stack/buffers).
- **REQ-HW-04 (Rule 8.36):** Autopilot shall interface with prescribed IMU, barometer/magnetometer (if separate), GNSS (`BotNavigator GNSS V1` or `Orbit Sam`), RC receiver (`TARANG-RC` or `REC BT-101`), ESCs (`RD S-Series 25A`), battery monitor, and telemetry radio (`TARANG TELE 86520` or `FxMesh V1.2`).

### B. Flight Modes & Control Performance Requirements
- **REQ-FM-01 (Rule 8.35):** Firmware shall implement explicit `DISARMED` and `ARMED` states gated by pre-arm health checks (IMU valid, RC/GCS link healthy, throttle low, no active critical failsafe).
- **REQ-FM-02 (Rule 8.35, Phase 4D #1):** Firmware shall support Manual / Assisted **Stabilize** mode with controlled roll, pitch, yaw, throttle response and stable hover for `>= 30 s`.
- **REQ-FM-03 (Rule 8.35, Annexure 6, Phase 4D #2):** Firmware shall support **Altitude Hold** maintaining altitude within **`±1.0 m` for `>= 30 s`**.
- **REQ-FM-04 (Rule 8.35, Annexure 6, Phase 4D #2):** Firmware shall support **Position Hold** maintaining horizontal position within **`±3.0 m` for `>= 30 s`**.
- **REQ-FM-05 (Rule 8.41, Annexure 6, Phase 4D #3):** Firmware shall support **Autonomous Waypoint Mission** executing at least **5 waypoints** sequentially, holding each waypoint for **`>= 5 s`** before advancing, with zero manual intervention.
- **REQ-FM-06 (Rule 8.41, Annexure 6, Phase 4D #4):** Firmware shall support **Return-to-Launch (RTL)** returning to home coordinates and executing **autonomous Safe Landing**.
- **REQ-FM-07 (Rule 8.35):** Firmware shall support **Safe Landing** mode from any airborne state.

### C. Failsafe & Safety Requirements
- **REQ-FS-01 (Rule 8.44):** **Low-Battery Failsafe** — Detect warning and critical 4S battery voltage/capacity thresholds; alert GCS on warning, trigger `RTL` or controlled `LAND` on critical.
- **REQ-FS-02 (Rule 8.44):** **Communication-Loss Failsafe** — Detect RC/GCS heartbeat timeout; trigger `RTL` (or `LAND` if GNSS unavailable).
- **REQ-FS-03 (Rule 8.44):** **GNSS-Failure Failsafe** — Detect GNSS fix loss / excessive HDOP / timeout; block GNSS-dependent modes (`POS_HOLD`, `AUTO`, `RTL`) and gracefully degrade to `ALT_HOLD` / `LAND`.
- **REQ-FS-04 (Rule 8.44):** **Sensor-Failure & Unstable-Flight Failsafe** — Detect IMU freeze/NaN/excessive innovation/attitude divergence; trigger emergency disarm on ground or stabilized `LAND`/abort in flight.
- **REQ-FS-05 (Rule 8.44):** **Mission-Abort & Emergency-Landing** — Immediate operator-commanded abort transitioning safely out of autonomous mission to `POS_HOLD`/`RTL`/`LAND`.
- **REQ-FS-06 (Safety Engineering):** **Hardware Watchdog & Output Clamping** — Disarm motors safely if control loop stalls; enforce strict `[0, 1]` / `[1000, 2000] us` PWM limits; never spin motors while `DISARMED` or in desktop SIL.

### D. Communication, GCS & Logging Requirements
- **REQ-COM-01 (Rules 8.4–8.5):** Telemetry and C2 shall run strictly over local RF links (no GSM/LTE/5G/public Wi-Fi/internet/cloud/tethers).
- **REQ-COM-02 (Rule 8.37–8.38, PS3 §8):** Autopilot shall transmit location, altitude, flight mode, battery status, mission status, failsafe status, and link status via a transport-independent MAVLink-compatible interface.
- **REQ-GCS-01 (Rule 8.37–8.38, Phase 4D #5):** `VEGAPILOT GCS` shall support vehicle connection, mission upload & waypoint editing, live telemetry & artificial horizon, offline-capable map & GPS tracking, mode selection, battery/health monitoring, failsafe alerts, and RTH/abort controls.
- **REQ-LOG-01 (Rule 8.39, PS3 §7):** System shall record sensor inputs, operator commands, flight mode, failsafes, and motor outputs for post-flight analysis (on-board ring buffer + GCS SQLite flight logs).

---

## 2. Requirements Traceability Matrix (RTM)

| Req ID | Rulebook Reference | Firmware Module(s) | GCS / Comm Module | Verification Scenario / Test | Target Phase |
| :--- | :--- | :--- | :--- | :--- | :--- |
| `REQ-HW-01` | Rule 8.32, PS3 §3 | All `firmware/*` | `communication/` | BOM audit + single-MCU architecture review | Phase 0 / 7 |
| `REQ-HW-02` | Rule 8.42–8.43, Ann. 7 | Hardware BOM | — | BOM country-of-origin checklist | Phase 7 |
| `REQ-HW-03` | ARIES v3 `link.lds` | All `firmware/*` | — | `riscv32-vega-elf-size` check (`< 180 KB`) | Phase 2 / 7 |
| `REQ-FM-01` | Rule 8.35 | `core`, `flight_modes`, `mixer` | GCS Dashboard | `tests/safety/test_arming.py` | Phase 2 / 4 |
| `REQ-FM-02` | Rule 8.35, 4D #1 | `estimator`, `control`, `mixer` | Live Monitor, Horizon | Scenarios 1 & 2 (Stabilize, Attitude) | Phase 3 / 4 |
| `REQ-FM-03` | Rule 8.35, Ann. 6 | `estimator`, `control` | Live Monitor | Scenario 3 (AltHold `±1 m` / 30 s) | Phase 3 / 4 |
| `REQ-FM-04` | Rule 8.35, Ann. 6 | `estimator`, `control`, `navigation` | Map & Tracking | Scenario 4 (PosHold `±3 m` / 30 s) | Phase 3 / 4 |
| `REQ-FM-05` | Rule 8.41, Ann. 6 | `navigation`, `flight_modes` | Mission Planner, Map | Scenarios 5 & 6 (GPS Nav, 5-WP Mission) | Phase 3 / 4 |
| `REQ-FM-06` | Rule 8.41, Ann. 6 | `navigation`, `flight_modes` | Dashboard / Abort | Scenario 7 (RTL + Autonomous Land) | Phase 3 / 4 |
| `REQ-FS-01` | Rule 8.44 | `failsafe`, `sensors` | Battery & Failsafe | Scenario 9 (Low Battery) | Phase 4 / 6 |
| `REQ-FS-02` | Rule 8.44 | `failsafe`, `telemetry` | Link & Failsafe | Scenario 8 (Comm Loss) | Phase 4 / 6 |
| `REQ-FS-03` | Rule 8.44 | `failsafe`, `sensors`, `navigation` | Diagnostics & Failsafe | Scenario 11 (GNSS Failure) | Phase 4 / 6 |
| `REQ-FS-04` | Rule 8.44 | `failsafe`, `sensors`, `estimator` | Diagnostics & Failsafe | Scenario 10 (Sensor Failure) | Phase 4 / 6 |
| `REQ-FS-05` | Rule 8.44 | `failsafe`, `flight_modes` | Abort Control | Scenario 12 (Emergency Abort) | Phase 4 / 6 |
| `REQ-FS-06` | Safety Policy | `hal`, `mixer`, `failsafe` | — | `tests/safety/test_limits_watchdog.py` | Phase 2 / 4 |
| `REQ-COM-02` | Rule 8.37–8.38 | `telemetry` | `communication/`, `backend/` | MAVLink packet round-trip tests | Phase 6 |
| `REQ-GCS-01` | Rule 8.37–8.38, 4D #5 | `telemetry`, `navigation` | `gcs/frontend/`, `gcs/backend/` | E2E SIL + GCS integration test | Phase 5 / 6 |
| `REQ-LOG-01` | Rule 8.39 | `logger` | `gcs/backend/` (SQLite) | Post-flight log replay check | Phase 5 / 6 |
