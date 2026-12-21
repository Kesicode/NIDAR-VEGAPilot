# Changelog

All notable engineering milestones for **VEGAPILOT** are recorded here.

## [0.1.0] - 2026-12-21 — Phase 0: Research, Feasibility & Architecture Baseline
### Added
- Inspected host workstation environment (Windows 10 x64, i3-1005G1, 3.8 GB RAM, Python 3.11.9, Node v26.13.0, Git 2.56.0).
- Downloaded and extracted official NIDAR 2026–27 Rulebook v2.2 and PS3 VEGAPilot Brief under `research/nidar_official/`.
- Audited ARIES v3 / THEJAS32 / VEGA ET1031 specs, memory map, linker scripts (`link.lds`/`link1.lds`), and `riscv-vega/vega-bsp` Windows toolchain availability.
- Audited 6 mandatory + 6 supplementary open-source UAV/VEGA repositories via live GitHub/GitLab APIs.
- Initialized full VEGAPILOT project directory tree and Phase 0 documentation: `README.md`, `RESEARCH_REPORT.md`, `ARCHITECTURE.md`, `REQUIREMENTS.md`, `DEVELOPMENT_ROADMAP.md`, `THIRD_PARTY_COMPONENTS.md`, `SAFETY_CASE.md`, `BUILD_GUIDE.md`, `TESTING_GUIDE.md`, and `CHANGELOG.md`.
