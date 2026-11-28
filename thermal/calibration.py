"""
Open-loop step-test calibration & plant identification (Ziegler-Nichols reaction curve).
Identifies L, T, K_pl, alpha, beta from CSV telemetry or simulated step response,
and verifies closed-loop Lyapunov stability of FLUXION Zone-PID gains.
"""

from __future__ import annotations

import csv
from pathlib import Path
from typing import Dict

from thermal.zone_pid import (
    ControlZone,
    PlantModel,
    StepTestIdentifier,
    ZonePIDController,
)


def identify_from_step_csv(
    csv_path: str | Path,
    duty_pct: float = 50.0,
) -> Dict:
    """Read time_s and oven_actual_temp_c columns from a calibration CSV and fit FOPDT."""
    path = Path(csv_path)
    if not path.exists():
        raise FileNotFoundError(f"Calibration file not found: {path}")

    samples = []
    with path.open("r", encoding="utf-8") as fh:
        reader = csv.DictReader(fh)
        for row in reader:
            if row.get("time_s") and row.get("oven_actual_temp_c"):
                samples.append(
                    (float(row["time_s"]), float(row["oven_actual_temp_c"]))
                )

    if len(samples) < 6:
        raise ValueError("Need at least 6 calibration samples for step identification.")

    identifier = StepTestIdentifier()
    identifier.start(initial_temp_c=samples[0][1], duty_pct=duty_pct)
    for t_s, temp_c in samples[1:]:
        identifier.add_sample(t_s, temp_c)

    plant = identifier.finish_and_identify()
    zn_gains = ZonePIDController.compute_ziegler_nichols_gains(plant)
    tracking_gains = ZonePIDController.get_zone_gains(ControlZone.TRACKING, 1, 180.0, 220.0)
    lyap = ZonePIDController.check_lyapunov_stability(plant, tracking_gains)

    return {
        "plant": plant,
        "ziegler_nichols_gains": zn_gains,
        "tracking_lyapunov": lyap,
    }


def run_synthetic_step_calibration() -> PlantModel:
    """Demonstrate online FOPDT step identification on the 1280 W oven model."""
    true_plant = ZonePIDController.default_plant_model()
    duty = 50.0
    t_hist = [25.0]
    sim_T = 25.0

    identifier = StepTestIdentifier()
    identifier.start(initial_temp_c=sim_T, duty_pct=duty)

    for sec in range(1, 501):
        u_eff = duty if sec > 10 else 0.0  # 10 s transport delay
        sim_T += -true_plant.alpha * (sim_T - 25.0) + true_plant.beta * u_eff
        t_hist.append(sim_T)
        identifier.add_sample(float(sec), sim_T)

    identified = identifier.finish_and_identify()
    print(
        f"True plant:       L={true_plant.L_s:.2f}s, T={true_plant.T_s:.2f}s, "
        f"K_pl={true_plant.K_pl:.1f}C, alpha={true_plant.alpha:.5f}, beta={true_plant.beta:.5f}"
    )
    print(
        f"Identified plant: L={identified.L_s:.2f}s, T={identified.T_s:.2f}s, "
        f"K_pl={identified.K_pl:.1f}C, alpha={identified.alpha:.5f}, beta={identified.beta:.5f}"
    )
    return identified


if __name__ == "__main__":
    run_synthetic_step_calibration()
