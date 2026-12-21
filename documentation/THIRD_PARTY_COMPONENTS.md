# Third-Party Components & Open-Source Repository Evaluation

All repository metadata below was directly verified via GitHub and GitLab REST APIs on **2026-12-21**. Third-party code is strictly isolated under `third_party/` and never mixed into original VEGAPILOT firmware without explicit license and attribution tracking.

---

## 1. Mandatory UAV & Ground-Control Repositories Evaluated

| Repository | Inspected Revision / Metadata Date | Language | License | Verdict for VEGAPILOT |
| :--- | :--- | :--- | :--- | :--- |
| [PX4/PX4-Autopilot](https://github.com/PX4/PX4-Autopilot) | Commit SHA: `f2d7c07bb111c66fee13bdb1abce4f1254d4aa1d` | C++ | `BSD-3-Clause` (`LICENSE`) | **Do Not Run Directly.** Reference/adaptable concepts (FRD/NED, `rad`, `rad/s`: `AttitudeControl`, `RateControl`, `ControlAllocationSequentialDesaturation`, `Failsafe`). |
| [ArduPilot/ardupilot](https://github.com/ArduPilot/ardupilot) | Commit SHA: `bcc7aaf5cfd0d6fdeaaf50c4e1eaa977751269c2` | C++ | `GPL-3.0+` (`COPYING.txt`) | **Do Not Copy Code.** GPL-3.0 copyleft; study-only behavioral reference (FRD/NED: `sqrt_controller()`, `AC_PID`, `AP_MotorsMatrix`). |
| [mavlink/qgroundcontrol](https://github.com/mavlink/qgroundcontrol) | Metadata check: `2026-12-21` (no SHA) | C++ (Qt) | `Apache-2.0` | **Do Not Fork for UI.** Use optionally as external MAVLink interoperability test client. |
| [mavlink/MAVSDK](https://github.com/mavlink/MAVSDK) | Metadata check: `2026-12-18` (no SHA) | C++17 | `BSD-3-Clause` | **Not for Firmware.** Too heavy for RV32IM bare-metal; optional on GCS backend, though `pymavlink` is lighter. |
| [mavlink/mavlink](https://github.com/mavlink/mavlink) | Metadata check: `2026-12-18` (no SHA) | Python / XML | `(L)GPL-3.0` generator + **MIT exception for generated code** | **ADOPT (Protocol).** Verified `COPYING` grants MIT license on generated C headers. |
| [PX4/PX4-gazebo-models](https://github.com/PX4/PX4-gazebo-models) | Metadata check: `2026-10-04` (no SHA) | Python / SDF | `BSD-3-Clause` | **Defer.** Gazebo infeasible on 3.8 GB RAM Windows host. |

---

## 2. Additional Discovered Repositories Evaluated

| Repository | Inspected Revision / Metadata Date | Language | License | Verdict for VEGAPILOT |
| :--- | :--- | :--- | :--- | :--- |
| [mavlink/c_library_v2](https://github.com/mavlink/c_library_v2) | Metadata check: `2026-12-18` (no SHA) | C | Generated MIT (per `mavlink/COPYING`) | **RECOMMENDED.** Header-only C library; import only minimal/common message subset into `third_party/mavlink_c_v2/` to keep firmware footprint tiny. |
| [ArduPilot/pymavlink](https://github.com/ArduPilot/pymavlink) | Metadata check: `2026-12-18` (no SHA) | Python | LGPLv3 / MIT-compatible PyPI usage (`NOASSERTION` in GitHub metadata; verify package `COPYING`) | **RECOMMENDED (GCS Backend / Test).** Lightweight Python MAVLink parser/serializer for `gcs/backend/` and SIL test scripts. |
| [betaflight/betaflight](https://github.com/betaflight/betaflight) | Commit SHA: `533e61ed5158efd07e0350ddb04c54c050978cd4` | C | `GPL-3.0+` (`LICENSE`) | **Study Only (Do Not Copy).** GPL-3.0 incompatible with permissive core; study gyro cal, cooperative aging, `motorMixRange` scaling (note: NWU/ENU/decidegree conventions differ from FRD/NED/rad). |
| [iNavFlight/inav](https://github.com/iNavFlight/inav) | Commit SHA: `940ed9b715ea67a1d7a008ae5f9862daaa3bc1ba` | C | `GPL-3.0+` (`LICENSE`) | **Study Only (Do Not Copy).** GPL-3.0 copyleft; study Mahony accel/spin-rate gating, complementary Alt/Pos fusion, and back-calc anti-windup (note: FLU/NWU->NEU/decidegree/`cm` conventions differ from FRD/NED/rad/`m`). |
| [espressif/esp-drone](https://github.com/espressif/esp-drone) | Commit SHA: `9d5a4f85199ea056f40472b2248e10dcb6988b5c` | C | `GPL-3.0` core (`LICENSE`, `sensfusion6.c`); `mpu6050.c` MIT; `espnow_ctrl.c` Apache-2.0 | **Study Only (Do Not Copy Core).** GPL-3.0 flight core (`crazyflie/` derivative); compact 250 Hz Mahony reference (`sensfusion6.c`). |
| [Frapais/Sprig-Drone](https://github.com/Frapais/Sprig-Drone) | Commit SHA: `8ebec210f7e5f7322d7d1194dec70da0d11ff6c5` | C++ (Arduino) | `MIT` (`LICENSE`) | **Not Recommended.** Legally reusable MIT, but lacks in-flight accel fusion, alt/pos control, and automated tests. |
| [dennis-sabu/vega-zephyr-fc](https://github.com/dennis-sabu/vega-zephyr-fc) | Commit SHA: `a5438cb218c387ec7acadf8b1c790f853cd5bb68` | C (Zephyr) | **Missing `LICENSE` file & file-level headers** (`README.md` declares Apache-2.0) | **Study Only — Do Not Copy Without License Clarification.** Reference for THEJAS32 register offsets only; contains unverified clock/ADC assumptions, `esc_pwm.c` ns-vs-cycles bug, UART2 collision, and absent watchdog. |
| [riscv-vega/vega-bsp](https://gitlab.com/riscv-vega/vega-bsp) | Metadata check: `2026-09-30` (no SHA) | C / C++ / ASM | MIT / BSD-style (`See LICENSE`) | **ADOPT (Target Reference / BSP).** Public C-DAC BSP containing `thejas32/include/platform.h`, `link.lds`, `link1.lds`, startup `entry.S`, and Windows toolchain URLs. |
| [rnayabed/taurus](https://github.com/rnayabed/taurus) | Metadata check: `2023-10-19` (no SHA) | C / CMake | `MIT` | **REFERENCE.** Shows clean CMake cross-compilation setup for C-DAC VEGA on Windows & Linux. |
| [nishit0072e/VEGA-SDK-PlatformIO-Support](https://github.com/nishit0072e/VEGA-SDK-PlatformIO-Support) | Metadata check: `2026-04-04` (no SHA) | C / Python | `NONE` (no license file) | **INSPECT ONLY.** No explicit license; useful reference for PlatformIO ARIES v3 build flags, do not copy code verbatim. |

---

## 3. Detailed Compatibility Analysis

### Why PX4 & ArduPilot Are Not Deployed as Full Systems on ARIES v3
1. **Complete-System Memory Footprint vs. Individual Algorithms:** ARIES v3 provides **256 KB internal SRAM** for *both* executable code (`.text`) and data (`.data`, `.bss`, stack, heap). Full **complete-system** PX4 (NuttX + uORB + multi-module C++ stack) and ArduPilot (ChibiOS + full vehicle/driver framework) targets are designed for larger flash/RAM and typically hardware-FPU MCUs; however, **no ARIES-specific binary-size or target WCET measurements have been performed for PX4 or ArduPilot ports**. Individual EKF, PID, or control algorithms are **not** claimed to be impossible on `RV32IM`—they simply require isolated C99 implementation and target benchmarking rather than full-OS deployment.
2. **ISA & FPU (Verified vs. Unmeasured):** VEGA ET1031 is **`RV32IM` (soft-float `ilp32`)** at **100 MHz** (verified via `vega-bsp`). Exact `RV32IM` WCET timings for specific algorithms (e.g., EKF vs. complementary fusion, FFT vs. IIR filtering) remain **unmeasured hypotheses**; QEMU `RV32IM` is suitable for functional testing and instruction-count analysis only, while actual execution timing and WCET validation must be measured on ARIES v3 hardware or using a validated cycle-accurate processor model in Phase 7 (the `250 Hz` timing target remains provisional until that validation).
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
