"""Display reference reflow specifications and current thermal assumptions."""

from __future__ import annotations

import csv
from pathlib import Path

from thermal.heat_transfer import calculate_pcb_thermal_tau

specs_path = Path("data/reference/reflow_specifications.csv")
with specs_path.open("r", encoding="utf-8") as fh:
    rows = list(csv.DictReader(fh))

print("\nCURRENT REFLOW SPECIFICATIONS")
print("=" * 40)
for row in rows:
    for k, v in row.items():
        print(f"  {k}: {v}")

board_area, thickness, copper_factor = 100.0, 1.6, 2.0
pcb_tau = calculate_pcb_thermal_tau(board_area, thickness, copper_factor)

print("\nCURRENT ANTI-WINDUP THERMAL ASSUMPTIONS")
print("=" * 40)
print("PCB thermal time constant:", pcb_tau, "seconds")
print("Oven thermal time constant:", 140, "seconds (step-test baseline)")
print("Controller sample rate: 1 Hz (TPC window = 2000 ms, 10 ms half-cycle aligned)")
