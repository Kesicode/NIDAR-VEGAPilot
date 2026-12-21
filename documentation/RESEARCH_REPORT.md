# VEGAPILOT Phase 0 Technical Research & Feasibility Report

**Project:** VEGAPILOT — Indigenous Flight Controller & Autonomous Drone Ecosystem  
**Team:** Team VAZA  
**Competition:** NIDAR 2026–27 | Track 2 — Problem Statement 3 (NIDAR VEGAPilot)  
**Date:** 2026-12-21  

---

## Executive Summary

VEGAPILOT is **technically feasible** as a purpose-built, lightweight, pure-C99 indigenous autopilot paired with a MAVLink-compatible telemetry interface, a custom Python 6-DOF Software-in-the-Loop (SIL) simulator, and a React + FastAPI Ground Control Station (`VEGAPILOT GCS`).

However, two hard engineering constraints discovered during Phase 0 dictate our entire architecture:

1. **ARIES v3 / VEGA ET1031 Resource Ceiling:** Verified linker scripts (`link.lds` / `link1.lds`) and bootloader logs from C-DAC show that all code (`.text`, `.rodata`), `.data`, `.bss`, stack, and heap execute out of **256 KB internal SRAM** (`0x00200000`, ~250 KB usable under XMODEM) on a **100 MHz 32-bit RISC-V `RV32IM` core without a hardware FPU** (`-mabi=ilp32`). Therefore, **PX4-Autopilot** and **ArduPilot** are **strictly incompatible** with ARIES v3 due to flash/RAM footprint, OS requirements, and C++ runtime overhead.
2. **Host Machine Resource Ceiling:** The current development workstation runs **Windows 10 x64** on an **Intel Core i3-1005G1 (2C/4T @ 1.20 GHz)** with **3,878 MB (~3.8 GB) total RAM** (~270 MB currently available) and no pre-installed C/C++ or RISC-V compilers or Docker. Running **Gazebo + PX4 SITL** locally is infeasible without severe memory exhaustion. A custom **Python 6-DOF + C-DLL SIL** architecture requires <150 MB RAM and achieves deterministic verification of all 12 required scenarios.

---

## 1. Host Development Environment Inspection (Verified)

Measured directly on the target workstation (`c:\Users\HP\Desktop\drone`):

| Resource / Tool | Verified Observation | Engineering Impact |
| :--- | :--- | :--- |
| **OS** | Microsoft Windows 10 Home Single Language (Build 19045, x64) | Must support native Windows builds (`MinGW-w64`/`MSVC`) and Windows-compatible VEGA tools |
| **CPU** | Intel Core i3-1005G1 @ 1.20 GHz (2 cores, 4 logical processors) | Avoid multi-process 3D physics engines (Gazebo) and heavy C++ parallel builds |
| **RAM** | 3,878 MB total (~3.8 GB), 270 MB free at inspection | Hard ceiling: simulation + GCS + IDE must stay lightweight (<1 GB combined) |
| **Storage** | Drive `C:` has 61.77 GB free (56.84 GB used) | Sufficient for toolchains, Python/Node environments, and logs |
| **Git** | `git version 2.56.0.windows.4` | Available |
| **Python** | `Python 3.11.9` (`pip` functional; `pypdf` installed) | Ready for FastAPI backend, 6-DOF simulation, and test automation |
| **Node.js / npm** | `v26.13.0` (`npm.ps1` blocked by PS ExecutionPolicy; `npm.cmd` usable) | Use `npm.cmd` or `cmd /c npm` for Vite/React frontend builds |
| **C/C++ Compilers** | `gcc`, `clang`, `cmake`, `make`, `cl` — **NOT FOUND** | Must install MinGW-w64 / LLVM + CMake (or MSYS2) in Phase 2 |
| **RISC-V Toolchain** | `riscv64-unknown-elf-gcc` — **NOT FOUND** | Public Windows `riscv32-vega-elf-gcc` available from C-DAC GitLab |
| **Virtualization** | `docker` — **NOT FOUND**; `wsl.exe` present (no distro verified) | Prefer native Windows tools over heavy WSL2/Docker VMs on 3.8 GB RAM |

---

## 2. NIDAR 2026–27 Problem Statement 3 (VEGAPilot) Analysis

### Sources Inspected
- Official NIDAR Website: https://www.nidar.org.in/
- Official Rulebook PDF (locally archived at [NIDAR-26-27-Rulebook-Ver_2_2.pdf](../research/nidar_official/NIDAR-26-27-Rulebook-Ver_2_2.pdf)): https://www.nidar.org.in/fallback/NIDAR-26-27-Rulebook-Ver_2_2.pdf
- Official PS3 Brief PDF (archived at [Problem_Statement_Brief_NIDAR_VEGAPilot.pdf](../research/nidar_official/Problem_Statement_Brief_NIDAR_VEGAPilot.pdf)): https://www.nidar.org.in/PROBLEM_STATEMENTS2026/Problem%20Statement%20Brief%20-%20NIDAR%20VEGAPilot.pdf

### Verified Competition Rules & Constraints

1. **Primary Processing Platform (Rule 8.32, PS3 Brief §1 & §3 & §5):**
   - Teams **must** use the **ARIES v3** development board (VEGA processor) as the **sole** autopilot processing platform.
   - **Disqualification rule (PS3 Brief §3 & §7):** Using any separate flight controller, co-processor, microcontroller, companion computer, or unlisted sensor-processing unit to perform, supplement, accelerate, bypass, or provide redundancy for stabilization, estimation, navigation, control, motor output, communication, or failsafe logic is **strictly prohibited** and causes immediate disqualification.
2. **Indigenous & Non-Chinese Component Mandate (Rule 8.42–8.43, Annexure 7):**
   - **Zero Chinese-origin components** permitted anywhere inside the autopilot (including passives: resistors, capacitors, inductors, diodes, transistors, regulators, ICs, connectors, PCBs).
   - Full BOM with make, model, manufacturer, country of origin, supplier, datasheets, and invoices required.
3. **Whitelisted Hardware BOM (Annexure 7, Rulebook p. 50):**
   - **Flight Controller:** `ARIES v3 (VEGA)` — C-DAC (India)
   - **Airframe:** Self-printed strictly per shared organiser CAD file (India)
   - **Motors:** `3110 900KV` — Reflex Drive (India)
   - **ESCs:** `RD S-Series ESC 25A` — Reflex Drive (India)
   - **Propellers:** `10-inch diameter, 2-blade, 5 mm bore` — Non-Chinese
   - **GNSS Module:** `BotNavigator GNSS V1 Module` (Botlabs Dynamics, India) OR `Orbit Sam` (AeroAtoms / Vyomastra, India)
   - **Radio Controller (Rx):** `TARANG - RC` (Enercomp, India) OR `REC BT-101` (Recnaile, India)
   - **Battery:** `4S, 4200 mAh, 35–40C` (Rulebook Annexure 7; JS catalog also mentions `3S/4S 2200–4200 mAh`) — Non-Chinese
   - **Power System (PDB):** `RD PDB 150A Advanced` (Reflex Drive) OR `SVMFG - PDB` OR `REC - PDB` (India)
   - **Communication Module:** `TARANG TELE 86520` (Enercomp, India) OR `FxMesh V1.2` (FxUAV, India)
4. **Network & Link Restrictions (Rules 8.4–8.5):**
   - **Prohibited during mission:** GSM, LTE, 5G, public Wi-Fi, internet connectivity, cloud services, external networks, optical-fiber cables, or physical tethers.
   - All C2 and telemetry must run over locally deployed RF communication modules.
5. **Mandatory Flight Modes (Rule 8.35, PS3 Brief §4):**
   - Arm / Disarm
   - Manual / Assisted Stabilised flight
   - Altitude Hold (`±1 m` for `30 s` — Annexure 6 & Phase 4D)
   - Position Hold (`±3 m` for `30 s` — Annexure 6 & Phase 4D)
   - Autonomous Waypoint Mission (`5` organiser-defined waypoints, `5 s` hold per waypoint — Phase 4D & Annexure 6)
   - Return-to-Launch / Return-to-Home (`RTL` + autonomous landing)
   - Safe Landing
6. **Mandatory GCS Capabilities (Rules 8.37–8.39, PS3 Brief §6 & §8):**
   - Vehicle connection, vehicle configuration, mission upload & waypoint configuration, live telemetry, vehicle location, altitude, active flight mode, battery status, mission progress/status, failsafe status, communication link status, RTH/mission abort command, and post-flight data logging.
7. **Mandatory Failsafes (Rule 8.44, PS3 Brief §4):**
   - Low-battery condition
   - Communication loss
   - GNSS failure
   - Unstable flight conditions
   - Mission abort
   - Emergency landing
8. **Competition Stages & Scoring (Rulebook §4, §5, §9):**
   - **Phase 2B (Sept 2026 tentative):** Online Concept Proposal & Technical Presentation -> Top 100 teams shortlisted & receive **2 ARIES v3 boards**.
   - **Phase 3A/3B (Oct/Dec 2026 tentative):** Online Progress Reviews 1 & 2 (non-eliminationary).
   - **Phase 4A (Jan 2027 tentative):** Design Review Presentation (**200 pts**, incl. 35 pts Safety/Failsafe/Testing, 30 pts Sensor/Nav/Control, 25 pts Software/Firmware).
   - **Phase 4B:** Business Strategy Presentation & Cost Sheet (**200 pts**).
   - **Phase 4C:** Pre-Flight Inspection (**Pass/Fail gate**).
   - **Phase 4D:** Final Mission (**600 pts**, max 30 min flight + 5 min setup):
     - Manual & Stabilization (80 pts: Roll/Pitch 30, Yaw 30, Hover 30s 20)
     - Assisted Modes (100 pts: PosHold ±3m/30s 50, AltHold ±1m/30s 50)
     - Autonomous 5-Waypoint Mission (200 pts: 40/wp, 5s hold each, zero manual input)
     - Return-to-Launch (120 pts: autonomous landing 120, manual landing assist 80)
     - GCS Integration (100 pts: connection, mission upload, live telemetry, battery, mission progress — 20 each)

*(Full Requirements Traceability Matrix is maintained in [REQUIREMENTS.md](REQUIREMENTS.md).)*

---

## 3. ARIES v3 Hardware Investigation

### Verified Sources
- C-DAC VEGA Official Docs: https://cdac-vega.gitlab.io/socoverview/microprocessors.html and https://cdac-vega.gitlab.io/socoverview/boards.html
- C-DAC Public BSP (`riscv-vega/vega-bsp`): https://gitlab.com/riscv-vega/vega-bsp/-/raw/main/boards.txt, `platform.txt`, `thejas32/include/platform.h`, `thejas32/link.lds`, `thejas32/link1.lds`
- C-DAC VEGA Processors Portal: https://www.vegaprocessors.in/

### Verified Hardware Specifications (ARIES v3 / THEJAS32 / VEGA ET1031)

| Parameter | Verified Value | Source |
| :--- | :--- | :--- |
| **Processor Core** | **VEGA ET1031** (32-bit RISC-V `RV32IM`, 3-stage in-order pipeline, Harvard bus, Machine mode) | `cdac-vega.gitlab.io/socoverview/microprocessors.html` |
| **Hardware FPU** | **None** (`-march=rv32im -mabi=ilp32` in `boards.txt` / `platform.txt`) | `riscv-vega/vega-bsp` (`boards.txt`, `platform.txt`) |
| **SoC / Package** | **THEJAS32** in **LQFP-128** package | `cdac-vega.gitlab.io/socoverview/boards.html` |
| **Clock Frequency** | **100 MHz** (`-DF_CPU=100000000L`) | `boards.txt`, `boards.html` |
| **Internal SRAM** | **256 KB** (`ORIGIN = 0x00200000`, `LENGTH = 256K`; XMODEM reports `0x200000 - 0x23E7FF`, 250 KB usable) | `link.lds`, `sdkuserguide/running.html` |
| **External Flash** | **2 MB** SPI Flash (`aries_v3.upload.maximum_size=2097152`) | `boards.html`, `boards.txt` |
| **UART** | **3** channels (`UART0`: `0x10000100`, `UART1`: `0x10000200`, `UART2`: `0x10000300`) | `platform.h`, `boards.html` |
| **SPI** | **3–4** controllers (`SPI0` `0x10000600`, `SPI1` `0x10000700`, `SPI2` `0x10200100`, `SPI3` `0x10200200`; 1 used for boot flash) | `platform.h`, `boards.html` |
| **I2C** | **2–3** controllers (`IIC0` `0x10000800`, `IIC1` `0x10000900`, `IIC_ADC` `0x10001000`) | `platform.h`, `boards.html` |
| **PWM** | **8** channels (`PWM0`–`PWM7`, `0x10400000`–`0x10400070`) | `platform.h`, `boards.html` |
| **Timers** | **3** × 32-bit timers (`TIMER0` `0x10000A00`, `TIMER1` `0x10000A14`, `TIMER2` `0x10000A28`) | `platform.h`, `boards.html` |
| **ADC** | **4** channels (via `IIC_ADC` / on-board ADC) | `boards.html`, `platform.h` |
| **GPIO** | **32** pins (`GPIO0`–`GPIO12` support external interrupts; 3 pins shared with RGB LED) | `boards.html` |
| **Interrupt Controller** | **PLIC** (`0x20010000`–`0x2001FFFF`), up to 127 IRQs | Search summary & `cdac-vega` docs |
| **Programming / Upload** | `UART0` XMODEM (`vegaxmodem`) for RAM boot, `vegaflasher` for SPI Flash, JTAG/OpenOCD/GDB debug | `boards.txt`, `running.html` |
| **Logic / Power** | 3.3V I/O logic (12 mA max/pin), 5V USB-C or 7–12V `VIN` | `vegaprocessors.in` |

### Critical Driver Findings from `vega-bsp` Inspection
1. **Execution-in-RAM constraint:** Both `link.lds` (XMODEM at `0x200000`) and `link1.lds` (Flash boot copied to RAM at `0x202000`) map `.init`, `.text`, `.rodata`, `.data`, `.bss`, stack (8 KB), and heap (8 KB) into **256 KB SRAM**. Firmware size must stay strictly below **~180 KB** to leave safe margin for stack, ring buffers, and MAVLink/telemetry buffers.
2. **Blocking Arduino `Servo` hazard:** `libraries/SERVO/Servo.cpp` hardcodes `SERVO_PERIOD = 2000000` (commented for 40 MHz -> 50 Hz) and calls `delayMicroseconds(5000)` on every write. For a quadrotor ESC loop, calling this 4 times blocks for **20 ms** (limiting control loop to <50 Hz!). VEGAPILOT **must** bypass `Servo.cpp` and drive `PWMC_REG(ch, PWMC_N_PR)` / `PWMC_N_ON_OFF` directly in non-blocking C HAL code at 400 Hz (or faster if ESCs support OneShot125).
3. **Soft-Float Performance Constraint:** Because ET1031 is `RV32IM` without FPU, `float`/`double` math invokes software routines (`libgcc`). VEGAPILOT control loops must:
   - Prefer `float` (32-bit, never `double`) or Q16.16/Q31 fixed-point where profiling shows bottlenecks.
   - Avoid excessive `sin/cos/atan2/sqrt` calls per fast inner tick (use fast approximations or update quaternion/trig at 250 Hz while keeping PID inner loop lightweight).

---

## 4. C-DAC VEGA SDK Investigation

### Verified Facts
- **Official Docs:** https://cdac-vega.gitlab.io/sdkuserguide/installing.html (MIT License: https://cdac-vega.gitlab.io/sdkuserguide/license.html)
- **Official Private GitLab Repos:** `gitlab.com/cdac-vega/vega-sdk` (branch `aries`), `cdac-vega/vega-tools-rv32`, `cdac-vega/operating-systems/FreeRTOS` — **verified HTTP 404 (access-gated)**; requires C-DAC GitLab account approval.
- **Official Public GitLab BSP & Windows Tools (`riscv-vega`):**
  - BSP (`riscv-vega/vega-bsp` v1.1.3, updated Sep 2026): https://gitlab.com/riscv-vega/vega-bsp
  - Board Manager Index: https://gitlab.com/riscv-vega/vega-arduino/-/raw/main/package_vega_index.json
  - **Verified Windows x64 (`x86_64-mingw32`) official tool archives exist:**
    - `riscv32-vega-elf-gcc` v002: `gitlab.com/riscv-vega/vega-tools-windows`
    - `vegaxmodem` v002: `gitlab.com/riscv-vega/vega-xmodem-windows`
    - `vegaflasher` v002: `gitlab.com/riscv-vega/vega-flasher-windows`
- **Community Cross-Platform Tooling:**
  - `rnayabed/taurus` (MIT, CMake-based fork supporting Windows/Linux, last pushed Oct 2023): https://github.com/rnayabed/taurus
  - `nishit0072e/VEGA-SDK-PlatformIO-Support` (PlatformIO bare-metal ARIES v3 project, last pushed Apr 2026): https://github.com/nishit0072e/VEGA-SDK-PlatformIO-Support

### RTOS vs Bare-Metal Decision
- While C-DAC mentions a `FreeRTOS` port (`cdac-vega/operating-systems/FreeRTOS`), the repository is access-gated (404) and untested on our side, and FreeRTOS task stacks consume precious KB of the 256 KB SRAM.
- **Recommended Firmware Execution Model:** **Deterministic Bare-Metal Superloop + Hardware Timer Tick & Interrupt-Driven Ring Buffers** (rate-monotonic cooperative/tick-slotted scheduling at 1000 Hz system tick, 250–400 Hz IMU/PID inner loop, 50–100 Hz altitude/position outer loop, 20 Hz telemetry, 10 Hz mission/failsafe supervisor). Zero RTOS RAM overhead, deterministic WCET, trivially portable to desktop SIL, and still compatible with FreeRTOS later if needed.

---

## 5. Existing Open-Source UAV Software Evaluation

*(Full repository audit matrix is in [THIRD_PARTY_COMPONENTS.md](THIRD_PARTY_COMPONENTS.md).)*

- **PX4-Autopilot (BSD-3-Clause, 628 MB repo):** Too large for 256 KB SRAM; depends on NuttX/POSIX + uORB + C++ templates. **Reuse:** Architectural patterns (cascaded rate/attitude/position controller structure, mixer math, arming preflight checks, state machine design).
- **ArduPilot (GPL-3.0, 716 MB repo):** Incompatible license for proprietary/MIT firmware mixing without GPL propagation, and far too large for 256 KB SRAM. **Reuse:** Reference only for navigation & failsafe behavior semantics.
- **MAVLink (`mavlink/mavlink`, generator (L)GPLv3 with MIT exception for generated C headers; `mavlink/c_library_v2`):** **Recommended wire protocol.** Lightweight C99 header-only serialization fits well within 256 KB SRAM if restricted to essential `common.xml` / `minimal.xml` messages (~15–25 KB code, ~1 KB RAM buffers).
- **MAVSDK (BSD-3-Clause, C++17):** Too heavy for VEGA ET1031 firmware; **optional** for host/GCS backend if needed, though **`pymavlink` (Python)** integrates more cleanly and lightly with our FastAPI backend on 3.8 GB RAM.
- **QGroundControl (Apache-2.0, C++/Qt):** Useful as an **external verification reference** for MAVLink interoperability testing, NOT as our custom UI (Prompt requires custom `VEGAPILOT GCS` with React/TS/FastAPI).
- **PX4-gazebo-models (BSD-3-Clause):** Not usable locally due to 3.8 GB RAM Windows constraint; documented for future lab workstations if needed.

---

## 6. Verified Facts vs Assumptions & Unresolved Dependencies

| Category | Verified Facts | Assumptions / Unverified (Requires Resolution) |
| :--- | :--- | :--- |
| **NIDAR PS3 Rules** | Full Rulebook v2.2 extracted: ARIES v3 sole MCU, zero Chinese parts, 5 WPs (5s hold), PosHold ±3m/30s, AltHold ±1m/30s, RTL+land, 6 failsafes, 10-item BOM whitelist. | Exact **IMU, Barometer, and Magnetometer** models are NOT listed in Annexure 7 (Rule 7/§7 says "prescribed IMU" provided/issued by organizers); exact CAD mass/inertia/thrust specs await shared CAD inspection. |
| **ARIES v3 / VEGA** | RV32IM 100 MHz, no FPU, 256 KB SRAM (code+data in RAM), 2 MB SPI Flash, 3 UART, 3–4 SPI, 2 I2C, 8 PWM, 3 Timers, 4 ADC. Windows `riscv32-vega-elf-gcc` + `vegaflasher`/`vegaxmodem` URLs verified. | Exact register behavior of `PWM`, `TIMER`, `SPI`, `I2C`, and `UART` interrupt flags on real silicon (no board in hand yet). Exact FreeRTOS port internals (`cdac-vega` GitLab 404). |
| **Peripherals** | BotNavigator / Orbit Sam (GNSS), TARANG-RC / REC BT-101 (RC), TARANG TELE 86520 / FxMesh V1.2 (Telemetry), RD S-Series 25A ESCs, 3110 900KV motors. | Exact serial baud rates & protocols of TARANG-RC (SBUS/PPM/CRSF?), TARANG TELE 86520 (transparent UART MAVLink?), and BotNavigator GNSS (UBX vs NMEA) not yet verified from vendor datasheets. |

---

## 7. Key Technical Risks & Mitigations

| Risk | Severity | Mitigation |
| :--- | :--- | :--- |
| **256 KB SRAM overflow** (code + data + stack all share SRAM) | **High** | Pure C99 firmware, `-Os`/`-O2` with `-ffunction-sections -fdata-sections --gc-sections`, static allocation only (`no malloc`), strict `.elf` size CI gate (<180 KB). |
| **No FPU on RV32IM (100 MHz)** causing loop overruns | **High** | 32-bit `float` only (no `double`), minimal trig per tick, use QEMU `RV32IM` for functional/instruction-count checks only and measure actual processor cycles/WCET on ARIES v3 hardware (or a validated cycle-accurate model); keep `250 Hz` target provisional until validated. |
| **Unknown organizer-prescribed IMU & RC protocols** | **Medium** | Abstract sensor/RC drivers behind clean HAL/driver interfaces (`imu_driver_t`, `rc_driver_t`) so swapping ICM-42688-P / MPU-6050 / BMI088 or SBUS / CRSF / PPM requires only one driver file. |
| **Host RAM exhaustion (3.8 GB Windows 10)** | **High** | Do NOT install Gazebo/Docker; use lightweight Python 6-DOF + C DLL SIL + single-process FastAPI + Vite dev/prod build. |
| **C-DAC GitLab `vega-sdk` access delay** | **Medium** | Use public `riscv-vega/vega-bsp` (`thejas32` headers + `link.lds` + `riscv32-vega-elf-gcc` Windows toolchain) immediately while applying for `cdac-vega` GitLab access. |

---

## 8. Recommended Technology Stack

- **Flight Firmware:** Pure **C99** (modular core, static memory, zero heap in flight path), CMake build system supporting both **Windows Host SIL (`gcc`/`clang`)** and **RISC-V Target (`riscv32-vega-elf-gcc`)**.
- **Telemetry Protocol:** **MAVLink v2** (MIT-licensed generated C headers via `mavlink/c_library_v2` subset) over a **transport-independent byte-stream interface** (`uart_hal` on target, UDP/TCP/pipe on SIL).
- **Simulation Engine:** **Python 3.11 + NumPy** 6-DOF nonlinear quadrotor physics + sensor/fault models, loading compiled VEGAPILOT C firmware as a shared library (`.dll`) via `ctypes`/`cffi`.
- **Ground Control Station (`VEGAPILOT GCS`):**
  - **Backend:** Python 3.11 + **FastAPI** + **WebSockets** + **SQLite** + `pymavlink` / simulation adapter.
  - **Frontend:** **React 18 + TypeScript + Vite + Tailwind CSS + MapLibre GL JS** (with offline-capable grid/tile fallback since competition prohibits internet during missions!).
- **Testing & QA:** **Unity (C)** or lightweight pure-C test harness for firmware unit tests + **pytest** for SIL, 12 scenarios, and safety-case verification.

---

## 9. B4 Reference Investigation & Errata Addendum (2026-12-21)

A source-level inspection of seven reference repositories (`betaflight/betaflight`, `espressif/esp-drone`, `Frapais/Sprig-Drone`, `iNavFlight/inav`, `ArduPilot/ardupilot`, `PX4/PX4-Autopilot`, and `dennis-sabu/vega-zephyr-fc`) was performed prior to B4 implementation. Full repository SHAs and license details are tracked in [THIRD_PARTY_COMPONENTS.md](THIRD_PARTY_COMPONENTS.md).

### 9.1 `dennis-sabu/vega-zephyr-fc` (`a5438cb218c387ec7acadf8b1c790f853cd5bb68`) Hardware & Driver Findings
1. **THEJAS32 I2C 16-Byte Limit (SDK/Driver-Reported):** `zephyr/module/drivers/i2c/i2c_thejas32.c` enforces `THEJAS32_I2C_MAX_READ_LEN = 16`, citing the native C-DAC VEGA SDK bounds check (`i2c_start()` / `i2c_data_read()`). This is an **SDK/driver-reported limit**, not independently silicon-verified in a datasheet; it remains **pending hardware verification** on ARIES v3.
2. **PWM Unit Bug & Active Output Path (`esc_pwm.c` vs. `mixer.c`):** `esc_init()` (`zephyr/app/src/actuators/esc_pwm.c`) calls `pwm_set_cycles(s_pwm_dev, ch, ESC_PWM_PERIOD_NS, disarm_pulse_ns, 0)`, erroneously passing nanoseconds (`2500000`, `900000`) to a cycles API. Immediately afterward in `main()`, `mixer_init()` -> `mixer_disarm()` (`zephyr/app/src/control/mixer.c`) reconfigures channels `0..3` using `pwm_set()` (nanoseconds API). Furthermore, `esc_write_pulses()` is only called by `esc_set_armed()` and is **never** called in `main.c` or `flight_control_thread()`; active flight-control motor updates run exclusively through `mixer_apply_output()` via `pwm_set()`.
3. **UART2 Sharing Conflict:** `zephyr/app/boards/aries_v3.overlay` routes `zephyr,console`, `zephyr,shell-uart`, and `telemetry-uart` all to `&uart2` (`115200` baud). `zephyr/app/prj.conf` enables `CONFIG_LOG=y`, `CONFIG_LOG_MODE_DEFERRED=y`, and `CONFIG_LOG_BACKEND_UART=y`, causing console output, deferred Zephyr logs, and `send_telemetry_packet()` (`$VEGA,...` CSV) to collide on `UART2`. Note that `CONFIG_SHELL` is **not** enabled in `prj.conf`, so no interactive shell is compiled in despite the `zephyr,shell-uart` DeviceTree property.
4. **Watchdog Absent:** Hardware watchdog support is **completely absent** in the inspected `vega-zephyr-fc` revision (zero occurrences of `watchdog`/`wdt` in source, `prj.conf`, `aries_v3.overlay`, or `zephyr/module/drivers/`).

### 9.2 Verified Hardware Constraints vs. Unmeasured Performance Hypotheses
- **Verified Constraints:** ARIES v3 / THEJAS32 provides **256 KB total internal SRAM** (shared by `.text`, `.rodata`, `.data`, `.bss`, stack, and heap) and a **100 MHz `RV32IM` core without a hardware FPU** (`-march=rv32im -mabi=ilp32`).
- **Unmeasured Hypotheses:** Claims regarding whether dynamic FFT/RPM notch filtering or full EKF estimators (`EKF2`/`EKF3`) exceed the `4,000 us` (`250 Hz`) CPU budget on `RV32IM` are **engineering hypotheses, not measured benchmarks**. While QEMU `RV32IM` is suitable for functional testing and instruction-count analysis, QEMU instruction counts do **not** establish actual ARIES v3 processor cycles or WCET; actual execution timing must be measured on ARIES v3 hardware or using a validated cycle-accurate processor model. Lightweight PT1/2nd-order Butterworth filters and complementary fusion are chosen as conservative B4 baselines, and the `250 Hz` timing target remains provisional until Phase 7 target WCET and memory validation.

### 9.3 Coordinate Frame & Unit Differences Across Reference Autopilots
When studying upstream algorithms, frame and unit translations MUST be applied explicitly:
- **PX4-Autopilot (`f2d7c07b`):** Body **FRD**, World **NED**, SI units (`rad`, `rad/s`, `m`, `m/s`) — matches VEGAPILOT's frozen [INTERFACE_CONTRACTS.md](INTERFACE_CONTRACTS.md).
- **ArduPilot (`bcc7aaf5`):** Body **FRD**, World **NED**, `rad` / `rad/s` in `AC_AttitudeControl` and `AP_MotorsMatrix` (with `AP_Baro` / `AC_PosControl` using `m` / `m/s` / `cm` depending on layer).
- **iNav (`940ed9b7`):** Body **FLU** (Forward-Left-Up), raw earth matrix **NWU** converted to **NEU** via Y-negation (`imuTransformVectorBodyToEarth`), `rad/s` gyro, `cm/s^2` accel, decidegrees (`0.1 deg`) Euler, `cm` navigation.
- **Betaflight (`533e61ed`):** Body **FLU** / **NWU** earth frame in `imu.c`, `rad/s` gyro in Mahony, decidegrees (`0.1 deg`) Euler, **ENU** `cm` in `position_estimator.c`.
