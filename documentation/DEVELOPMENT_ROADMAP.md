# VEGAPILOT Development Roadmap & Live Checklist

**Team:** Team VAZA | **Competition:** NIDAR 2026–27 PS3 (VEGAPilot)

---

## Phase Overview & Milestone Gates

| Phase | Name | Entry Gate | Exit / Verification Gate | Status |
| :--- | :--- | :--- | :--- | :--- |
| **Phase 0** | Research & Feasibility | Project kickoff | Environment audited, NIDAR PS3 & ARIES v3 verified, architecture & docs committed, Lead approval | **COMPLETE (Awaiting Approval)** |
| **Phase 1** | Architecture & Toolchain Setup | Phase 0 approved | CMake + C compiler (`gcc`/MinGW-w64) + Python pytest + Node frontend scaffold verified | **PENDING** |
| **Phase 2** | Firmware Foundation & Desktop SIL | Phase 1 complete | `hal_sim`, scheduler, arming state machine, mixer limits, unit tests pass (`0` warnings) | **PENDING** |
| **Phase 3** | Flight-Control Algorithms | Phase 2 complete | Mahony AHRS, Alt/Pos estimator, cascaded PIDs, 5-WP mission & RTL pass unit/step tests | **PENDING** |
| **Phase 4** | Simulation & 12-Scenario Validation | Phase 3 complete | Python 6-DOF + C-DLL SIL runs all 12 mandatory scenarios and generates automated pass/fail report | **PENDING** |
| **Phase 5** | `VEGAPILOT GCS` | Phase 4 (or parallel API freeze) | All 12 GCS screens operational with FastAPI + WebSockets + SQLite + simulated vehicle | **PENDING** |
| **Phase 6** | Communication & Full System Integration | Phases 4 & 5 complete | MAVLink v2 over transport-independent bridge tested E2E (GCS <-> C-SIL <-> 6-DOF Sim) | **PENDING** |
| **Phase 7** | ARIES v3 Hardware Porting & Validation | Physical ARIES v3 boards received | `riscv32-vega-elf-gcc` ELF `< 180 KB`, bench sensor/ESC tests (prop-free!), supervised flight | **BLOCKED (No Hardware)** |

---

## Live Development Checklist

### Completed Work
- [x] Inspected local Windows 10 host hardware, RAM, CPU, storage, and available CLI tools.
- [x] Downloaded and extracted official [NIDAR-26-27-Rulebook-Ver_2_2.pdf](file:///c:/Users/HP/Desktop/drone/research/nidar_official/NIDAR-26-27-Rulebook-Ver_2_2.pdf).
- [x] Verified ARIES v3 / THEJAS32 / VEGA ET1031 hardware specs, memory map, linker scripts (`link.lds`, `link1.lds`), and Windows RISC-V toolchain links via `riscv-vega/vega-bsp`.
- [x] Audited 6 mandatory + 6 supplementary open-source UAV/VEGA repositories via live GitHub/GitLab APIs.
- [x] Initialized VEGAPILOT workspace tree and authored Phase 0 engineering documentation suite.

### Pending Work (Next Up After Lead Approval)
- [ ] **Milestone 1 (Phase 1 & 2 Start):** Install lightweight C compiler (`MinGW-w64` / `LLVM` + `CMake` via `winget`) and Python test deps (`numpy`, `pytest`), verify `npm.cmd` frontend tooling.
- [ ] Implement `firmware/hal/` contracts + `hal_sim` desktop backend + `firmware/core/` scheduler + `firmware/mixer/` + `firmware/failsafe/` arming state machine + C unit test suite.
- [ ] Implement `firmware/estimator/`, `firmware/control/`, `firmware/navigation/`, `firmware/flight_modes/`.
- [ ] Build `simulation/` 6-DOF quadrotor & all 12 automated test scenarios.
- [ ] Build `gcs/` FastAPI + SQLite + React/TS/Tailwind/MapLibre 12-screen GCS.
- [ ] Integrate MAVLink v2 (`communication/`) across firmware SIL and GCS.
- [ ] Port `hal_aries_v3` and validate on physical ARIES v3 hardware upon arrival.

### Build & Test Status
- **Desktop Firmware Build:** `NOT YET CONFIGURED` (No C compiler installed yet)
- **RISC-V Target Build:** `NOT YET CONFIGURED` (Awaiting Phase 7 / toolchain install)
- **GCS Build:** `NOT YET INITIALIZED`
- **Automated Tests:** `0 executed` (Phase 0 research only)

### Known Issues & Hardware Dependencies
1. **No physical ARIES v3 board:** All hardware register drivers (`hal_aries_v3`) remain unverified on silicon until Top-100 boards arrive.
2. **Host RAM (3.8 GB):** PowerShell `npm.ps1` blocked by ExecutionPolicy (use `npm.cmd`); avoid heavy VMs/Gazebo.
3. **Unresolved Organiser Specs:** Exact IMU/Baro/Mag IC models and TARANG/BotNavigator serial protocol details need confirmation from organizers/datasheets.
4. **C-DAC Private GitLab (`cdac-vega`):** Requires access approval for `vega-sdk` and `FreeRTOS` repos; public `riscv-vega/vega-bsp` covers bare-metal headers and Windows compiler meanwhile.

### First Actionable Development Milestone (Post-Approval)
**Milestone M1 — Desktop C99 Build + HAL/Arming/Mixer Foundation:**  
Install CMake + MinGW-w64 C compiler on Windows, configure `CMakeLists.txt` for `vegapilot_core` + `vegapilot_sil.dll`, implement `hal_sim`, `core` tick scheduler, `mixer` (Quad-X with strict `[0, 1]` saturation), and `failsafe` arming state machine, and verify 100% pass on initial C unit & safety tests.
