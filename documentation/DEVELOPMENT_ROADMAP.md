# VEGAPILOT Development Roadmap & Live Checklist

**Team:** Team VAZA | **Competition:** NIDAR 2026–27 PS3 (VEGAPilot)

---

## Phase Overview & Milestone Gates

| Phase | Name | Entry Gate | Exit / Verification Gate | Status |
| :--- | :--- | :--- | :--- | :--- |
| **Phase 0** | Research & Feasibility | Project kickoff | Environment audited, NIDAR PS3 & ARIES v3 verified, architecture & docs committed, Lead approval | **COMPLETE** |
| **Phase 1** | Architecture & Toolchain Setup | Phase 0 approved | CMake + C compiler (`gcc`/MinGW-w64) + Python pytest + Node frontend scaffold verified | **COMPLETE (M1)** |
| **Phase 2** | Firmware Foundation & Desktop SIL | Phase 1 complete | `hal_sim`, scheduler, arming state machine, mixer limits, unit tests pass (`0` warnings) | **COMPLETE (M1)** |
| **Phase 3** | Flight-Control Algorithms | Phase 2 complete | Mahony AHRS, Alt/Pos estimator, cascaded PIDs, 5-WP mission & RTL pass unit/step tests | **PENDING** |
| **Phase 4** | Simulation & 12-Scenario Validation | Phase 3 complete | Python 6-DOF + C-DLL SIL runs all 12 mandatory scenarios and generates automated pass/fail report | **PENDING** |
| **Phase 5** | `VEGAPILOT GCS` | Phase 4 (or parallel API freeze) | All 12 GCS screens operational with FastAPI + WebSockets + SQLite + simulated vehicle | **PENDING** |
| **Phase 6** | Communication & Full System Integration | Phases 4 & 5 complete | MAVLink v2 over transport-independent bridge tested E2E (GCS <-> C-SIL <-> 6-DOF Sim) | **PENDING** |
| **Phase 7** | ARIES v3 Hardware Porting & Validation | Physical ARIES v3 boards received | `riscv32-vega-elf-gcc` ELF `< 180 KB`, bench sensor/ESC tests (prop-free!), supervised flight | **BLOCKED (No Hardware)** |

---

## Live Development Checklist

### Completed Work
- [x] Inspected local Windows 10 host hardware, RAM, CPU, storage, and available CLI tools.
- [x] Downloaded and extracted official [NIDAR-26-27-Rulebook-Ver_2_2.pdf](../research/nidar_official/NIDAR-26-27-Rulebook-Ver_2_2.pdf).
- [x] Verified ARIES v3 / THEJAS32 / VEGA ET1031 hardware specs, memory map, linker scripts (`link.lds`, `link1.lds`), and Windows RISC-V toolchain links via `riscv-vega/vega-bsp`.
- [x] Audited 6 mandatory + 6 supplementary open-source UAV/VEGA repositories via live GitHub/GitLab APIs.
- [x] Initialized VEGAPILOT workspace tree and authored Phase 0 engineering documentation suite.

### Pending Work (Next Up After M1 Review & M2 Approval)
- [x] **Milestone 1 (Phase 1 & 2):** Installed CMake `4.5.1`, Ninja `1.13.2`, MinGW-w64 GCC `16.2.0` (`w64devkit`), Python `pytest 9.2.0`.
- [x] Implemented `firmware/hal/` (`vp_hal.h`, `vp_hal_sim.c`, `vp_hal_aries_v3_stub.c`) with fail-closed PWM authorization, `firmware/core/` (`vp_core.c`, `vp_scheduler.c`, `vp_sil_api.c`), `firmware/mixer/` (`vp_mixer.c`), `firmware/failsafe/` (`vp_arming.c`), C unit tests (`4/4`, `194` assertions), and Python SIL safety/integration tests (`12/12`).
- [ ] **Milestone 2 (Phase 3):** Implement `firmware/sensors/`, `firmware/estimator/` (Mahony AHRS + Alt/Pos fusion), `firmware/control/` (cascaded rate/attitude/alt/pos PIDs), `firmware/navigation/` (5-WP mission + RTL), and `firmware/flight_modes/`.
- [ ] Build `simulation/` 6-DOF quadrotor & all 12 automated test scenarios.
- [ ] Build `gcs/` FastAPI + SQLite + React/TS/Tailwind/MapLibre 12-screen GCS.
- [ ] Integrate MAVLink v2 (`communication/`) across firmware SIL and GCS.
- [ ] Port `hal_aries_v3` and validate on physical ARIES v3 hardware upon arrival.

### Build & Test Status
- **Desktop Firmware Build (`build-sim/`):** `PASSING` (`vegapilot_core`, `vegapilot_hal_sim`, `vegapilot_sil.dll`, 4 unit test executables; `0` warnings under `-Werror`)
- **RISC-V Target Build:** `NOT YET CONFIGURED` (Gated on Phase 7 physical hardware)
- **GCS Build:** `NOT YET INITIALIZED` (Scheduled for Phase 5)
- **Automated Tests:** `4/4` CTest suites passed (`194/194` assertions); `12/12` Python `ctypes` SIL integration & safety tests passed

### Known Issues & Hardware Dependencies
1. **No physical ARIES v3 board:** All hardware register drivers (`hal_aries_v3`) remain unverified on silicon until Top-100 boards arrive.
2. **Host RAM (3.8 GB):** PowerShell `npm.ps1` blocked by ExecutionPolicy (use `npm.cmd`); avoid heavy VMs/Gazebo.
3. **Unresolved Organiser Specs:** Exact IMU/Baro/Mag IC models and TARANG/BotNavigator serial protocol details need confirmation from organizers/datasheets.
4. **C-DAC Private GitLab (`cdac-vega`):** Requires access approval for `vega-sdk` and `FreeRTOS` repos; public `riscv-vega/vega-bsp` covers bare-metal headers and Windows compiler meanwhile.

### First Actionable Development Milestone (Post-Approval)
**Milestone M1 — Desktop C99 Build + HAL/Arming/Mixer Foundation:**  
Install CMake + MinGW-w64 C compiler on Windows, configure `CMakeLists.txt` for `vegapilot_core` + `vegapilot_sil.dll`, implement `hal_sim`, `core` tick scheduler, `mixer` (Quad-X with strict `[0, 1]` saturation), and `failsafe` arming state machine, and verify 100% pass on initial C unit & safety tests.
