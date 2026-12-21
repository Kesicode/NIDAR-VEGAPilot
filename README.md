# VEGAPILOT

**Indigenous Flight Controller Firmware, Simulation & Ground Control Ecosystem**  
**NIDAR 2026–27 | Problem Statement 3 (VEGAPilot) | Team VAZA**

> [!IMPORTANT]
> **Current Project Status:** Phase 0 (Research & Feasibility) complete. Awaiting Project Lead approval before starting Phase 1/2 implementation.  
> **Safety Notice:** Desktop and simulation builds never actuate physical motors. Hardware deployment is strictly gated on ARIES v3 board availability and supervised bench/propeller-free validation.

---

## Project Objective

VEGAPILOT is an indigenous multirotor flight-control ecosystem engineered for the **ARIES v3** development board (**C-DAC THEJAS32 SoC / VEGA ET1031 32-bit RISC-V RV32IM processor**) in compliance with the **NIDAR 2026–27 Problem Statement 3 (VEGAPilot)** rulebook.

Because physical ARIES v3 hardware is not yet in hand, VEGAPILOT separates **platform-independent flight firmware (pure C99)** from a **Hardware Abstraction Layer (HAL)**, enabling full desktop Software-in-the-Loop (SIL) simulation, automated safety verification, and Ground Control Station (GCS) integration before hardware porting.

---

## Repository Structure

```text
VEGAPILOT/
├── firmware/                  # Indigenous flight-controller firmware (C99)
│   ├── core/                  # Main loop, scheduler, state machine, parameters
│   ├── startup/               # Target startup & linker adapters (ARIES v3 vs desktop)
│   ├── hal/                   # Hardware Abstraction Layer (time, UART, SPI, I2C, PWM, ADC, GPIO)
│   ├── drivers/               # Board/peripheral drivers (IMU, Baro, Mag, GNSS, RC, ESC)
│   ├── sensors/               # Sensor calibration, filtering, and health monitoring
│   ├── estimator/             # Attitude & altitude/position state estimation (Mahony/EKF)
│   ├── control/               # Cascaded rate, attitude, altitude, and position PID controllers
│   ├── navigation/            # Waypoint mission engine, geofence, RTL guidance
│   ├── mixer/                 # Quad-X motor mixing with hard safety limits
│   ├── flight_modes/          # Arm/Disarm, Manual/Stabilize, AltHold, PosHold, Auto, RTL, Land
│   ├── failsafe/              # Battery, RC/GCS link loss, GNSS loss, sensor fault, abort, watchdog
│   ├── telemetry/             # Transport-independent telemetry framing (MAVLink-compatible)
│   └── logger/                # Compact binary flight-data ring logger
├── gcs/                       # VEGAPILOT Ground Control Station
│   ├── frontend/              # React + TypeScript + Vite + Tailwind CSS + MapLibre GL JS
│   ├── backend/               # Python FastAPI + WebSockets + SQLite flight log store
│   ├── communication/         # MAVLink / Simulation telemetry adapter
│   └── documentation/         # GCS operator & UI specs
├── simulation/                # Lightweight 6-DOF Python + C-SIL simulation environment
│   ├── models/                # Quadrotor rigid-body dynamics, motor/ESC & sensor noise models
│   ├── scenarios/             # 12 mandatory NIDAR verification & fault-injection scenarios
│   ├── adapters/              # C-DLL firmware SIL bridge & telemetry bridge
│   └── configuration/         # Vehicle & environment parameters
├── communication/             # Shared protocol definitions & MAVLink dialect integration
│   ├── mavlink/               # Generated C headers / dialect definitions (third-party isolated)
│   ├── telemetry/             # Telemetry packet specs & bandwidth budgets
│   └── protocol/              # Transport-independent interface contracts
├── tests/                     # Automated verification suites
│   ├── unit/                  # Firmware C unit tests
│   ├── integration/           # Firmware + communication integration tests
│   ├── simulation/            # Automated 12-scenario SIL test runners
│   └── safety/                # Failsafe, watchdog, arming, and boundary enforcement tests
├── research/                  # Official rulebooks and investigation artifacts
│   └── nidar_official/        # Downloaded NIDAR 26-27 Rulebook v2.2 & PS3 Brief
├── documentation/             # Architecture, requirements, roadmap, safety case & guides
├── scripts/                   # Build, test, and toolchain helper scripts
└── third_party/               # Strictly isolated external dependencies & license notices
```

---

## Key Documentation

| Document | Purpose |
| :--- | :--- |
| [RESEARCH_REPORT.md](file:///c:/Users/HP/Desktop/drone/documentation/RESEARCH_REPORT.md) | Phase 0 investigation: NIDAR PS3, ARIES v3, VEGA SDK, host resources, feasibility & risks |
| [ARCHITECTURE.md](file:///c:/Users/HP/Desktop/drone/documentation/ARCHITECTURE.md) | System architecture, firmware/HAL boundaries, memory & telemetry budgets, GCS & sim design |
| [REQUIREMENTS.md](file:///c:/Users/HP/Desktop/drone/documentation/REQUIREMENTS.md) | Formal requirements & NIDAR PS3 traceability matrix |
| [DEVELOPMENT_ROADMAP.md](file:///c:/Users/HP/Desktop/drone/documentation/DEVELOPMENT_ROADMAP.md) | Phases 0–7 roadmap and live project checklist |
| [THIRD_PARTY_COMPONENTS.md](file:///c:/Users/HP/Desktop/drone/documentation/THIRD_PARTY_COMPONENTS.md) | Open-source repository audit, license review, and reuse decisions |
| [SAFETY_CASE.md](file:///c:/Users/HP/Desktop/drone/documentation/SAFETY_CASE.md) | Arming safety, output limits, failsafes, and validation gates |
| [BUILD_GUIDE.md](file:///c:/Users/HP/Desktop/drone/documentation/BUILD_GUIDE.md) | Desktop build, GCS startup, and ARIES v3 RISC-V cross-compilation workflow |
| [TESTING_GUIDE.md](file:///c:/Users/HP/Desktop/drone/documentation/TESTING_GUIDE.md) | Unit, SIL, 12-scenario simulation, and safety verification procedures |
| [CHANGELOG.md](file:///c:/Users/HP/Desktop/drone/documentation/CHANGELOG.md) | Versioned milestone history |
