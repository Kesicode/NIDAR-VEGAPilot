# Changelog

All notable engineering milestones for **VEGAPILOT** are recorded here.

## [0.2.0-m1] - 2026-12-21 — Milestone M1: Firmware Foundation & Desktop SIL
### Added
- Connected local workspace to `https://github.com/adwGlitch/VEGAPILOT.git` with `.gitignore` and Phase 0 `main` baseline.
- Created persistent project memory files: `AGENTS.md`, `MEMORY.md`, `PROJECT_STATE.md`, `DECISIONS.md`, `TASKS.md`.
- Configured Windows desktop toolchain (`CMake 4.5.1`, `Ninja 1.13.2`, `MinGW-w64 GCC 16.2.0`, `pytest 9.2.0`).
- Implemented `CMakeLists.txt` with strict C99 flags (`-std=c99 -Wall -Wextra -Wpedantic -Werror -Wshadow -Wconversion`).
- Implemented portable C99 firmware core (`vp_config.h`, `vp_types.h`, `vp_scheduler.c`, `vp_core.c`, `vp_sil_api.c`), simulation HAL (`vp_hal.h`, `vp_hal_sim.c`), Quad-X motor mixer (`vp_mixer.c`), and arming/safety state machine (`vp_arming.c`), keeping `vp_hal_aries_v3_stub.c` strictly unimplemented until Phase 7.
- Built `vegapilot_sil.dll`, `libvegapilot_core.a`, `libvegapilot_hal_sim.a`, and 4 CTest executables (`test_scheduler`, `test_mixer`, `test_arming`, `test_hal_sim`).
- Added Python `ctypes` integration & safety test suites and automation scripts (`scripts/build_sim.ps1`, `scripts/check_sram_budget.py`).
- Addressed PR #1 safety review corrections: removed open-loop 20% failsafe thrust placeholder, enforced fail-closed HAL PWM authorization contract, hardened battery/attitude/IMU/RC/GNSS health checks, enforced explicit attitude authority, added wraparound-safe timestamp bounds (`<= 4000 us` future skew), ordered `50 Hz` supervisor before `250 Hz` fast loop with `250 Hz` fast fault gating, added scheduler timing/overrun/wraparound tests, audited `SAFETY_CASE.md`, and standardized repo-relative Markdown links.
- Authored [M1_COMPLETION_REPORT.md](M1_COMPLETION_REPORT.md).

## [0.1.0] - 2026-12-21 — Phase 0: Research, Feasibility & Architecture Baseline
### Added
- Inspected host workstation environment (Windows 10 x64, i3-1005G1, 3.8 GB RAM, Python 3.11.9, Node v26.13.0, Git 2.56.0).
- Downloaded and extracted official NIDAR 2026–27 Rulebook v2.2 and PS3 VEGAPilot Brief under `research/nidar_official/`.
- Audited ARIES v3 / THEJAS32 / VEGA ET1031 specs, memory map, linker scripts (`link.lds`/`link1.lds`), and `riscv-vega/vega-bsp` Windows toolchain availability.
- Audited 6 mandatory + 6 supplementary open-source UAV/VEGA repositories via live GitHub/GitLab APIs.
- Initialized full VEGAPILOT project directory tree and Phase 0 documentation: `README.md`, `RESEARCH_REPORT.md`, `ARCHITECTURE.md`, `REQUIREMENTS.md`, `DEVELOPMENT_ROADMAP.md`, `THIRD_PARTY_COMPONENTS.md`, `SAFETY_CASE.md`, `BUILD_GUIDE.md`, `TESTING_GUIDE.md`, and `CHANGELOG.md`.
