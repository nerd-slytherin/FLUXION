"""
Reflow Schedule Optimizer using FLUXION Zone-Scheduled Anti-Windup PID Simulation.
Replaces ML surrogate evaluation with closed-loop Anti-Windup PID + lumped physics.
"""

from __future__ import annotations

import csv
import random
from pathlib import Path
from typing import Dict, List, Sequence, Tuple

from profile_engine.validator import validate_profile
from thermal.heat_transfer import calculate_pcb_thermal_tau
from thermal.simulation import simulate_anti_windup_reflow, simulate_pcb


class ReflowOptimizer:
    def __init__(
        self,
        specs_path: str | Path = "data/reference/reflow_specifications.csv",
    ) -> None:
        with Path(specs_path).open("r", encoding="utf-8") as fh:
            row = next(csv.DictReader(fh))

        keys = [
            "liquidus_c",
            "peak_min_c",
            "peak_max_c",
            "ramp_rate_max_c_per_s",
            "soak_time_min_s",
            "soak_time_max_s",
            "reflow_time_min_s",
            "reflow_time_max_s",
            "time_to_peak_min_s",
            "time_to_peak_max_s",
        ]
        self.specs = {k: float(row[k]) for k in keys}

    @staticmethod
    def calculate_thermal_tau(
        board_area: float,
        thickness: float,
        copper_factor: float,
        component_density_pct: float = 0.0,
    ) -> float:
        return calculate_pcb_thermal_tau(
            board_area, thickness, copper_factor, component_density_pct
        )

    def predict_temperature_curve(
        self,
        oven_schedule: Sequence[Tuple[float, float]],
        board_area: float,
        thickness: float,
        copper_factor: float,
        oven_tau: float = 140.0,
        initial_temp: float = 25.0,
        use_anti_windup: bool = True,
        mode_id: int = 1,
    ) -> Tuple[List[Dict], Dict]:
        if not oven_schedule:
            raise ValueError("Oven schedule cannot be empty.")

        thermal_tau = self.calculate_thermal_tau(board_area, thickness, copper_factor)

        if use_anti_windup:
            records, summary = simulate_anti_windup_reflow(
                profile=oven_schedule,
                thermal_tau=thermal_tau,
                board_area=board_area,
                thickness=thickness,
                copper_factor=copper_factor,
                initial_temp=initial_temp,
                oven_initial_temp=initial_temp,
                oven_tau=oven_tau,
                mode_id=mode_id,
                use_anti_windup=True,
            )
        else:
            records = simulate_pcb(
                profile=oven_schedule,
                thermal_tau=thermal_tau,
                board_area=board_area,
                thickness=thickness,
                copper_factor=copper_factor,
                initial_temp=initial_temp,
                oven_initial_temp=initial_temp,
                oven_tau=oven_tau,
            )
            summary = {"controller_type": "Open-Loop Physics", "lyapunov_verified": False}

        for r in records:
            r["predicted_pcb_temp_c"] = r["pcb_temp_c"]

        return records, summary

    def evaluate_schedule(
        self,
        oven_schedule: Sequence[Tuple[float, float]],
        board_area: float,
        thickness: float,
        copper_factor: float,
        oven_tau: float = 140.0,
        oven_max_temp: float = 250.0,
    ) -> Dict:
        curve, aw_summary = self.predict_temperature_curve(
            oven_schedule=oven_schedule,
            board_area=board_area,
            thickness=thickness,
            copper_factor=copper_factor,
            oven_tau=oven_tau,
            use_anti_windup=True,
        )
        validation = validate_profile(curve, self.specs, oven_max_temp)
        return {
            **validation,
            "predicted_curve": curve,
            "oven_schedule": list(oven_schedule),
            "anti_windup": aw_summary,
        }

    @staticmethod
    def generate_candidate() -> List[Tuple[int, int]]:
        return [
            (random.randint(100, 145), random.randint(40, 70)),
            (random.randint(145, 175), random.randint(35, 80)),
            (random.randint(175, 200), random.randint(25, 55)),
            (random.randint(215, 245), random.randint(25, 50)),
            (random.randint(40, 80), random.randint(40, 80)),
        ]

    def optimize(
        self,
        board_area: float,
        thickness: float,
        copper_factor: float,
        trials: int = 50,
    ) -> Dict | None:
        best_result = None
        feasible_count = 0

        for i in range(trials):
            candidate = self.generate_candidate()
            result = self.evaluate_schedule(
                oven_schedule=candidate,
                board_area=board_area,
                thickness=thickness,
                copper_factor=copper_factor,
            )
            if result["valid"]:
                feasible_count += 1
                if best_result is None or result["predicted_peak_c"] < best_result["predicted_peak_c"]:
                    best_result = result
            elif i < 3:
                print(
                    f"Candidate {i + 1} rejected | Peak={result['predicted_peak_c']:.2f} C "
                    f"| Reasons={result['errors']}"
                )

        print(f"Candidates tested: {trials}, Feasible: {feasible_count}")
        return best_result


if __name__ == "__main__":
    opt = ReflowOptimizer()
    res = opt.optimize(board_area=100.0, thickness=1.6, copper_factor=2.0, trials=40)
    if res is not None:
        out_dir = Path("data/processed")
        out_dir.mkdir(parents=True, exist_ok=True)
        out_csv = out_dir / "optimized_temperature_profile.csv"
        fieldnames = list(res["predicted_curve"][0].keys())
        with out_csv.open("w", newline="", encoding="utf-8") as fh:
            writer = csv.DictWriter(fh, fieldnames=fieldnames)
            writer.writeheader()
            writer.writerows(res["predicted_curve"])
        print("Saved:", out_csv)
