# Third-Party Components & Open-Source Repository Evaluation

All repository metadata below was directly verified via GitHub and GitLab REST APIs on **2026-12-21**. Third-party code is strictly isolated under `third_party/` and never mixed into original VEGAPILOT firmware without explicit license and attribution tracking.

---

## 1. Mandatory UAV & Ground-Control Repositories Evaluated

| Repository | Language | License | Stars | Last Pushed | Repo Size | Verdict for VEGAPILOT |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| [PX4/PX4-Autopilot](https://github.com/PX4/PX4-Autopilot) | C++ | `BSD-3-Clause` | 13,277 | 2026-12-21 | 628 MB | **Do Not Run Directly.** Reference only for cascaded control architecture & mixer design. |
| [ArduPilot/ardupilot](https://github.com/ArduPilot/ardupilot) | C++ | `GPL-3.0` | 16,616 | 2026-12-19 | 716 MB | **Do Not Copy Code.** GPL-3.0 copyleft + far too large for 256 KB SRAM. Behavioral reference only. |
| [mavlink/qgroundcontrol](https://github.com/mavlink/qgroundcontrol) | C++ (Qt) | `Apache-2.0` | 5,189 | 2026-12-21 | 571 MB | **Do Not Fork for UI.** Use optionally as external MAVLink interoperability test client. |
| [mavlink/MAVSDK](https://github.com/mavlink/MAVSDK) | C++17 | `BSD-3-Clause` | 980 | 2026-12-18 | 57 MB | **Not for Firmware.** Too heavy for RV32IM bare-metal; optional on GCS backend, though `pymavlink` is lighter. |
| [mavlink/mavlink](https://github.com/mavlink/mavlink) | Python / XML | `(L)GPL-3.0` generator + **MIT exception for generated code** | 2,498 | 2026-12-18 | 15 MB | **ADOPT (Protocol).** Verified `COPYING` grants MIT license on generated C headers. |
| [PX4/PX4-gazebo-models](https://github.com/PX4/PX4-gazebo-models) | Python / SDF | `BSD-3-Clause` | 119 | 2026-10-04 | 65 MB | **Defer.** Gazebo infeasible on 3.8 GB RAM Windows host. |

---

## 2. Additional Discovered Repositories Evaluated

| Repository | Language | License | Activity | Verdict for VEGAPILOT |
| :--- | :--- | :--- | :--- | :--- |
| [mavlink/c_library_v2](https://github.com/mavlink/c_library_v2) | C | Generated MIT (per `mavlink/COPYING`) | 2026-12-18 | **RECOMMENDED.** Header-only C library; import only minimal/common message subset into `third_party/mavlink_c_v2/` to keep firmware footprint tiny. |
| [ArduPilot/pymavlink](https://github.com/ArduPilot/pymavlink) | Python | LGPLv3 / MIT-compatible PyPI usage (`NOASSERTION` in GitHub metadata; verify package `COPYING`) | 2026-12-18 | **RECOMMENDED (GCS Backend / Test).** Lightweight Python MAVLink parser/serializer for `gcs/backend/` and SIL test scripts. |
| [betaflight/betaflight](https://github.com/betaflight/betaflight) | C | `GPL-3.0` | 2026-12-20 | **Reference Only.** GPL-3.0 incompatible with permissive core; useful conceptually for fixed-rate C PID loop patterns and filter math. |
| [riscv-vega/vega-bsp](https://gitlab.com/riscv-vega/vega-bsp) | C / C++ / ASM | MIT / BSD-style (`See LICENSE`) | 2026-09-30 | **ADOPT (Target Reference / BSP).** Public C-DAC BSP containing `thejas32/include/platform.h`, `link.lds`, `link1.lds`, startup `entry.S`, and Windows toolchain URLs. |
| [rnayabed/taurus](https://github.com/rnayabed/taurus) | C / CMake | `MIT` | 2023-10-19 | **REFERENCE.** Shows clean CMake cross-compilation setup for C-DAC VEGA on Windows & Linux. |
| [nishit0072e/VEGA-SDK-PlatformIO-Support](https://github.com/nishit0072e/VEGA-SDK-PlatformIO-Support) | C / Python | `NONE` (no license file) | 2026-04-04 | **INSPECT ONLY.** No explicit license; useful reference for PlatformIO ARIES v3 build flags, do not copy code verbatim. |

---

## 3. Detailed Compatibility Analysis

### Why PX4 & ArduPilot Cannot Run Directly on ARIES v3
1. **Memory Footprint:** ARIES v3 provides **256 KB internal SRAM** for *both* executable code (`.text`) and data (`.data`, `.bss`, stack, heap). PX4 (NuttX + C++ modules + uORB + EKF2) and ArduPilot (ChibiOS + C++ libraries) compile to **1–2 MB+ binaries** requiring hundreds of KB of static RAM and hardware FPUs (`ARM Cortex-M4F/M7/H7`).
2. **ISA & FPU:** VEGA ET1031 is **`RV32IM` (soft-float `ilp32`)** at **100 MHz**. Heavy C++ double-precision math and dynamic RTOS threads cause severe stack/RAM exhaustion and loop overruns.
3. **Architecture & Compliance:** NIDAR PS3 explicitly challenges teams to build an indigenous autopilot stack around ARIES v3. Silently substituting PX4/ArduPilot would violate both technical feasibility and engineering integrity.

### What Must Be Independently Developed (Original VEGAPILOT Code)
- `firmware/hal/`: Clean C99 Hardware Abstraction Layer with twin backends:
  1. `hal_sim` (desktop Windows/Linux deterministic time, virtual sensors, motor capture — zero hardware).
  2. `hal_aries_v3` (THEJAS32 register-level UART, SPI, I2C, 400 Hz non-blocking PWM, Timer, ADC, PLIC/GPIO).
- `firmware/estimator/`: Lightweight single-precision Mahony/Madgwick complementary attitude filter + 1D/3D baro-GNSS altitude & position complimentary/Kalman fusion tuned for RV32IM.
- `firmware/control/`, `firmware/mixer/`, `firmware/navigation/`, `firmware/flight_modes/`, `firmware/failsafe/`: Original, MISRA-conscious C99 flight stack with zero dynamic allocation.
- `simulation/`: Custom Python 6-DOF dynamics + sensor/fault injection + C-DLL SIL runner.
- `gcs/`: Original `VEGAPILOT GCS` (FastAPI + WebSockets + SQLite + React/TS/Tailwind/MapLibre).

### Attribution & License Compliance Policy
- Generated MAVLink C headers (`c_library_v2`) retain their MIT license header under `third_party/mavlink/` and are documented here.
- Any C-DAC `thejas32` register/startup headers derived from `riscv-vega/vega-bsp` retain C-DAC's copyright and MIT license notice inside `firmware/startup/` or `third_party/vega_bsp/`.
- Zero `GPL-3.0` source code (`ArduPilot`, `Betaflight`) shall be copied into `firmware/`.
