"""Determine required oven thermal time constant to hit 210 C PCB peak."""

from __future__ import annotations

import csv
from pathlib import Path

from thermal.simulation import simulate_pcb

BOARD_AREA = 100.0
THICKNESS = 1.6
COPPER_FACTOR = 2.0
PCB_TAU = 112.8
TARGET_TEMP = 210.0
MAX_TIME = 396


def main() -> None:
    results = []
    for oven_tau in range(10, 81):
        records = simulate_pcb(
            profile=[(220, MAX_TIME)],
            thermal_tau=PCB_TAU,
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
                "pcb_temp_at_396s": round(peak, 4),
                "reaches_210C": peak >= TARGET_TEMP,
            }
        )

    out_dir = Path("data/processed")
    out_dir.mkdir(parents=True, exist_ok=True)
    out_path = out_dir / "required_oven_tau.csv"
    with out_path.open("w", newline="", encoding="utf-8") as fh:
        writer = csv.DictWriter(fh, fieldnames=["oven_tau", "pcb_temp_at_396s", "reaches_210C"])
        writer.writeheader()
        writer.writerows(results)

    feasible = [r for r in results if r["reaches_210C"]]
    if feasible:
        print("Fastest tested oven tau reaching 210C:", min(r["oven_tau"] for r in feasible), "s")
    else:
        print("No tested oven tau reached 210°C.")
    print("Saved:", out_path)


if __name__ == "__main__":
    main()
