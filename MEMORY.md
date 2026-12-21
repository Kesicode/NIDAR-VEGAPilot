# VEGAPILOT Project Memory

**Project:** VEGAPILOT — Indigenous Flight Controller & Autonomous Drone Ecosystem  
**Team:** Team VAZA | **Competition:** NIDAR 2026–27 Track 2 — Problem Statement 3 (VEGAPilot)  
**Remote Repo:** https://github.com/adwGlitch/VEGAPILOT.git  

---

## Essential Facts to Remember Across Sessions

1. **Target MCU (ARIES v3 / THEJAS32 / VEGA ET1031):**
   - 32-bit RISC-V `RV32IM` @ 100 MHz, `-mabi=ilp32`, **NO hardware FPU** (soft-float).
   - **256 KB internal SRAM** (`0x00200000`, ~250 KB usable via XMODEM) holds **all** `.text`, `.rodata`, `.data`, `.bss`, stack, and heap (`link.lds` / `link1.lds`). 2 MB external SPI Flash stores boot image.
   - **Firmware static budget:** Strictly `<= 180 KB` (`<= 128 KB` code + `<= 48 KB` static data).
   - **Hardware NOT in hand yet** (awarded to Top 100 teams in Phase 2B). Keep `hal_aries_v3` stubbed/unimplemented until verified against official hardware/SDK.
   - **BSP Gotcha:** `riscv-vega/vega-bsp` `Servo.cpp` uses blocking `delayMicroseconds(5000)` at 50 Hz — never use it; write non-blocking 400 Hz PWM HAL in Phase 7.
2. **Host Workstation Constraints:**
   - Windows 10 Home x64, Intel Core i3-1005G1 (2C/4T @ 1.20 GHz), **3.8 GB RAM**, 61.77 GB free disk.
   - **PowerShell quirk:** `npm.ps1` is blocked by ExecutionPolicy; always use `npm.cmd` (or `cmd /c npm`). PowerShell 5.1 does not support `&&` (use `;`).
   - **Desktop C99 Toolchain:** `CMake 4.5.1` + `Ninja 1.13.2` (installed via `pip`) and portable `w64devkit` (`MinGW-w64 GCC 16.2.0` at `%LOCALAPPDATA%\Programs\w64devkit\bin`). Build via `.\scripts\build_sim.ps1`.
   - **M1 Safety Policy & HAL Contract:** `vp_hal_pwm_write_us()` is fail-closed via `vp_hal_pwm_set_auth_callback()`. In M1 (prior to M2 closed-loop controllers), only `VP_ARM_ARMED` (with valid non-stale attitude, valid sensors, and `!watchdog_tripped`) authorizes motor writes; `VP_ARM_FAILSAFE_ACTIVE` records supervisory intent (`RTL`/`LAND`) while forcing `1000 us` disarmed outputs, and loss of essential control (`IMU_FAULT`, `ATTITUDE_FAULT`, `ATTITUDE_LIMIT`, `WATCHDOG`, `MISSION_ABORT`) transitions immediately to `VP_ARM_EMERGENCY_STOP`. Timestamps use wraparound-safe `uint32_t` bounds with `<= 4000 us` future skew tolerance. `safety_sup` (`50 Hz`) runs before `fast_ctl` (`250 Hz`), and `vp_safety_fast_check` runs at `250 Hz` (`<= 4 ms` latency) before PWM writes.
   - **No Gazebo/Docker:** 3.8 GB RAM cannot support Gazebo + PX4 SITL. Use lightweight **Python + C-DLL (`vegapilot_sil.dll`)** SIL.
3. **NIDAR PS3 Compliance Rules (Rulebook v2.2):**
   - ARIES v3 must be the **sole** autopilot MCU (no companion computer or secondary MCU).
   - **Zero Chinese-origin components** in the autopilot.
   - **Zero external networks** (no GSM/LTE/5G/public Wi-Fi/internet/cloud/tethers) during flight.
   - **Mandatory Modes:** Arm/Disarm, Stabilize (30s hover), AltHold (`±1 m` / 30s), PosHold (`±3 m` / 30s), 5-WP Auto Mission (5s dwell/WP), RTL + Auto Land, Safe Land.
   - **Mandatory Failsafes (6):** Low Battery, Comm Loss, GNSS Failure, Unstable Flight/Sensor Fault, Mission Abort, Emergency Landing.
4. **Architecture & Licensing:**
   - Pure **C99** flight core (`PX4`/`ArduPilot` cannot run in 256 KB RV32IM SRAM; zero GPL code copied into `firmware/`).
   - **MAVLink v2** generated C headers carry MIT license exception (`mavlink/COPYING`).
   - `VEGAPILOT GCS`: FastAPI + WebSockets + SQLite (`gcs/backend/`) + React/TS/Vite/Tailwind/MapLibre (`gcs/frontend/`).
