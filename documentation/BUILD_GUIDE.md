# VEGAPILOT Build Guide

> [!NOTE]
> Build targets will become executable in **Phase 1–2** after Phase 0 approval and compiler toolchain installation.

---

## 1. Host Prerequisites (Windows 10 x64)

- **Already Installed:**
  - `Git` (`2.56.0`)
  - `Python` (`3.11.9`)
  - `Node.js` (`v26.13.0`) — Note: invoke `npm.cmd` (or `cmd /c npm ...`) in PowerShell because `npm.ps1` is blocked by Windows ExecutionPolicy.
- **To Install in Phase 1 (Desktop SIL & Firmware Unit Tests):**
  - `CMake` (`winget install Kitware.CMake`)
  - `MinGW-w64 GCC` or `LLVM` (`winget install BrechtSanders.WinLibs.POSIX.UCRT` or MSYS2 `ucrt64`)
  - Python packages in a dedicated venv (`.venv`): `numpy`, `pytest`, `fastapi`, `uvicorn[standard]`, `websockets`, `pymavlink`
- **To Install in Phase 7 (ARIES v3 RISC-V Target):**
  - `riscv32-vega-elf-gcc` (Windows `x86_64-mingw32` archive from `gitlab.com/riscv-vega/vega-tools-windows`)
  - `vegaxmodem` / `vegaflasher` (Windows upload utilities from `riscv-vega`)

---

## 2. Planned Build Commands (Target Structure)

### Desktop Firmware + SIL Library (Phase 2+)
```powershell
cmake -S . -B build-sim -DVEGAPILOT_TARGET=SIM
cmake --build build-sim --config Release
ctest --test-dir build-sim --output-on-failure
```

### Ground Control Station (Phase 5+)
```powershell
# Backend
.\.venv\Scripts\python.exe -m uvicorn gcs.backend.main:app --host 127.0.0.1 --port 8000

# Frontend (PowerShell: use npm.cmd)
cd gcs/frontend
npm.cmd install
npm.cmd run build
npm.cmd run dev
```

### ARIES v3 RISC-V Firmware Cross-Build (Phase 7)
```powershell
cmake -S . -B build-aries -DCMAKE_TOOLCHAIN_FILE=cmake/toolchain-vega-rv32im.cmake -DVEGAPILOT_TARGET=ARIES_V3
cmake --build build-aries
riscv32-vega-elf-size build-aries/vegapilot_aries_v3.elf
```
*Strict Gate:* `.text + .data + .bss` must stay `< 180 KB` inside the `256 KB` THEJAS32 SRAM.
