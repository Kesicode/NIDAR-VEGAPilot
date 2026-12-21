import subprocess
import sys
from pathlib import Path

BUILD_DIR = Path(__file__).resolve().parents[1] / "build-sim"
CORE_OBJS = sorted((BUILD_DIR / "CMakeFiles" / "vegapilot_core.dir").rglob("*.obj")) + sorted(
    (BUILD_DIR / "CMakeFiles" / "vegapilot_core.dir").rglob("*.o")
)

if not CORE_OBJS:
    print("No vegapilot_core object files found in", BUILD_DIR)
    sys.exit(1)

res = subprocess.run(["size", *[str(p) for p in CORE_OBJS]], capture_output=True, text=True, check=True)
print(res.stdout)

total_text = 0
total_data = 0
total_bss = 0
for line in res.stdout.splitlines()[1:]:
    parts = line.split()
    if len(parts) >= 4 and parts[0].isdigit():
        total_text += int(parts[0])
        total_data += int(parts[1])
        total_bss += int(parts[2])

total_static = total_text + total_data + total_bss
print(f"vegapilot_core x86_64 host totals: text={total_text} B, data={total_data} B, bss={total_bss} B, sum={total_static} B")
print("ARIES v3 SRAM target limit (all modules combined): <= 180,000 B (inside 256 KB / 250 KB usable SRAM)")
