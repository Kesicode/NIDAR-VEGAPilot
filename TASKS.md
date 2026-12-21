# VEGAPILOT Active Task Board

## M1 Tasks (`feature/m1-firmware-foundation` / PR #1) — COMPLETE

- [x] Connect GitHub remote (`origin`) and push Phase 0 `main` baseline
- [x] Create `feature/m1-firmware-foundation` branch and open PR #1
- [x] Create project memory suite (`AGENTS.md`, `MEMORY.md`, `PROJECT_STATE.md`, `DECISIONS.md`, `TASKS.md`)
- [x] Verify `CMake 4.5.1`, `Ninja 1.13.2`, and `MinGW-w64 GCC 16.2.0` (`w64devkit`) on Windows
- [x] Configure `CMakeLists.txt` for `vegapilot_core`, `vegapilot_hal_sim`, `vegapilot_sil.dll`, and CTest unit tests
- [x] Implement `firmware/hal/` (`vp_hal.h`, `vp_hal_sim.h/.c` with fail-closed PWM auth, `vp_hal_aries_v3_stub.c`)
- [x] Implement `firmware/core/` (`vp_types.h`, `vp_config.h`, `vp_scheduler.h/.c`, `vp_core.h/.c`, `vp_sil_api.h/.c`)
- [x] Implement `firmware/mixer/` (`vp_mixer.h/.c` — Quad-X allocation, desaturation, `[0,1]` clamping, disarmed lockout)
- [x] Implement `firmware/failsafe/` (`vp_arming.h/.c` — explicit arming state machine, strict sensor/battery/attitude health, recoverable vs control-loss failsafe policy)
- [x] Implement `tests/unit/` C unit tests (`test_scheduler`, `test_mixer`, `test_arming`, `test_hal_sim` — 194/194 assertions passed)
- [x] Implement `tests/integration/` and `tests/safety/` Python `ctypes` tests against `vegapilot_sil.dll` (12/12 passed)
- [x] Address PR #1 safety review corrections (failsafe motor policy, scheduler timing clarity & tests, battery/attitude health, explicit attitude authority, wraparound timestamp bounds, supervisor/fast-loop latency, HAL PWM auth boundary, audited `SAFETY_CASE.md` & repo-relative Markdown links)
- [ ] Await PR #1 review & merge approval from Project Lead before starting M2

---

## Backlog (Do Not Start Until PR #1 Reviewed & M2 Approved)
- **M2 (Phase 3):** Sensor calibration/filtering, Mahony AHRS, Alt/Pos estimators, cascaded PIDs, 5-WP mission & RTL.
- **M3 (Phase 4):** Python 6-DOF simulator & 12 automated test scenarios.
- **M4 (Phase 5):** `VEGAPILOT GCS` (FastAPI + SQLite + React/TS/Tailwind/MapLibre).
- **M5 (Phase 6):** MAVLink v2 protocol & full E2E integration.
- **M6 (Phase 7):** ARIES v3 hardware porting & bench/flight validation (blocked on hardware).
