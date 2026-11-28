"""Thermal sensitivity analysis across assumed oven and PCB time constants."""

from __future__ import annotations

import csv
from pathlib import Path

from thermal.heat_transfer import calculate_pcb_thermal_tau
from thermal.simulation import simulate_pcb

BOARD_AREA = 100.0
THICKNESS = 1.6
COPPER_FACTOR = 2.0
PCB_TAU = calculate_pcb_thermal_tau(BOARD_AREA, THICKNESS, COPPER_FACTOR)

OVEN_TAU_VALUES = [48, 60]
PCB_TAU_VALUES = [40, 60, 80, 100, 112.8]
TEST_SCHEDULE = [(220, 396)]


def main() -> None:
    results = []
    for oven_tau in OVEN_TAU_VALUES:
        for pcb_tau in PCB_TAU_VALUES:
            records = simulate_pcb(
                profile=TEST_SCHEDULE,
                thermal_tau=pcb_tau,
                board_area=BOARD_AREA,
                thickness=THICKNESS,
                copper_factor=COPPER_FACTOR,
                initial_temp=25,
                oven_initial_temp=25,
                oven_tau=oven_tau,
            )
            peak = max(r["pcb_temp_c"] for r in records)
            results.append(
                {
                    "oven_tau": oven_tau,
                    "pcb_tau": pcb_tau,
                    "pcb_temp_at_396s": round(peak, 4),
                    "reaches_210C": peak >= 210.0,
                }
            )

    out_dir = Path("data/processed")
    out_dir.mkdir(parents=True, exist_ok=True)
    out_path = out_dir / "thermal_feasibility_analysis.csv"
    with out_path.open("w", newline="", encoding="utf-8") as fh:
        writer = csv.DictWriter(fh, fieldnames=["oven_tau", "pcb_tau", "pcb_temp_at_396s", "reaches_210C"])
        writer.writeheader()
        writer.writerows(results)

    print("THERMAL SENSITIVITY ANALYSIS")
    print("Current calculated PCB tau:", PCB_TAU)
    for row in results:
        print(row)
    print("Results saved to:", out_path)


if __name__ == "__main__":
    main()
