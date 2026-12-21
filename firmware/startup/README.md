# Firmware Startup & Target Linker Directory

This directory is reserved for **ARIES v3 (THEJAS32 / VEGA ET1031)** startup assembly (`entry.S`, `init.S`) and linker scripts (`link.lds`, `link1.lds`) adapted from C-DAC's `riscv-vega/vega-bsp` during **Phase 7** once physical ARIES v3 hardware is available for silicon validation.

Desktop SIL builds (`VEGAPILOT_TARGET=SIM`) compile `vegapilot_core` + `vegapilot_hal_sim` + `vegapilot_sil.dll` using host C startup without touching target RISC-V files.
