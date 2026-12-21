# VEGAPILOT Active Task Board

## M1 Tasks (`feature/m1-firmware-foundation`)

- [x] Connect GitHub remote (`origin`) and push Phase 0 `main` baseline
- [x] Create `feature/m1-firmware-foundation` branch
- [x] Create project memory suite (`AGENTS.md`, `MEMORY.md`, `PROJECT_STATE.md`, `DECISIONS.md`, `TASKS.md`)
- [ ] Verify `CMake` and `MinGW-w64` (`gcc`) installation on Windows
- [ ] Configure `CMakeLists.txt` for `vegapilot_core`, `vegapilot_sil.dll`, and CTest unit tests
- [ ] Implement `firmware/hal/` (`vp_hal.h`, `vp_hal_sim.c`, plus strictly isolated `vp_hal_aries_v3_stub.c` placeholder)
- [ ] Implement `firmware/core/` (`vp_types.h`, `vp_config.h`, `vp_scheduler.h/.c`, `vp_core.h/.c`, `vp_sil_api.h/.c`)
- [ ] Implement `firmware/mixer/` (`vp_mixer.h/.c` — Quad-X allocation, desaturation, `[0,1]` clamping, disarmed lockout)
- [ ] Implement `firmware/failsafe/` (`vp_arming.h/.c` — explicit arming state machine, pre-arm checks, watchdog, critical failsafe hooks)
- [ ] Implement `tests/unit/` C unit tests (`test_scheduler`, `test_mixer`, `test_arming`, `test_hal_sim`)
- [ ] Implement `tests/integration/` and `tests/safety/` Python `ctypes` tests against `vegapilot_sil.dll`
- [ ] Measure binary sizes & static `.text/.data/.bss` estimates for ARIES v3 256 KB SRAM budget
- [ ] Update memory files, `CHANGELOG.md`, `DEVELOPMENT_ROADMAP.md`, and write `documentation/M1_COMPLETION_REPORT.md`
- [ ] Push `feature/m1-firmware-foundation`, create milestone tag, and stop before M2

---

## Backlog (Do Not Start Until M1 Reviewed & M2 Approved)
- **M2 (Phase 3):** Sensor calibration/filtering, Mahony AHRS, Alt/Pos estimators, cascaded PIDs, 5-WP mission & RTL.
- **M3 (Phase 4):** Python 6-DOF simulator & 12 automated test scenarios.
- **M4 (Phase 5):** `VEGAPILOT GCS` (FastAPI + SQLite + React/TS/Tailwind/MapLibre).
- **M5 (Phase 6):** MAVLink v2 protocol & full E2E integration.
- **M6 (Phase 7):** ARIES v3 hardware porting & bench/flight validation (blocked on hardware).
