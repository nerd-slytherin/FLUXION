"""
Compare Naive Unclamped PID vs FLUXION Zone-Scheduled Anti-Windup PID
on a five-stage reflow schedule. Replaces ML model comparisons.
"""

from __future__ import annotations

import csv
from pathlib import Path

import matplotlib.pyplot as plt

from thermal.heat_transfer import calculate_pcb_thermal_tau
from thermal.simulation import simulate_anti_windup_reflow


def run_comparison(save_plot: bool = False) -> None:
    schedule = [
        (100, 60),
        (140, 60),
        (170, 60),
        (210, 45),
        (80, 60),
    ]
    board_area, thickness, copper_factor = 100.0, 1.6, 2.0
    thermal_tau = calculate_pcb_thermal_tau(board_area, thickness, copper_factor)

    aw_records, aw_summary = simulate_anti_windup_reflow(
        profile=schedule,
        thermal_tau=thermal_tau,
        board_area=board_area,
        thickness=thickness,
        copper_factor=copper_factor,
        oven_tau=140.0,
        use_anti_windup=True,
    )
    naive_records, naive_summary = simulate_anti_windup_reflow(
        profile=schedule,
        thermal_tau=thermal_tau,
        board_area=board_area,
        thickness=thickness,
        copper_factor=copper_factor,
        oven_tau=140.0,
        use_anti_windup=False,
    )

    out_dir = Path("data/processed")
    out_dir.mkdir(parents=True, exist_ok=True)
    csv_path = out_dir / "model_comparison.csv"

    with csv_path.open("w", newline="", encoding="utf-8") as fh:
        writer = csv.writer(fh)
        writer.writerow(
            [
                "time_s",
                "oven_setpoint_c",
                "aw_oven_temp_c",
                "aw_pcb_temp_c",
                "aw_zone",
                "aw_eta",
                "aw_duty_pct",
                "naive_oven_temp_c",
                "naive_pcb_temp_c",
                "naive_eta",
            ]
        )
        for aw_r, nv_r in zip(aw_records, naive_records):
            writer.writerow(
                [
                    aw_r["time_s"],
                    aw_r["oven_setpoint_c"],
                    round(aw_r["oven_actual_temp_c"], 3),
                    round(aw_r["pcb_temp_c"], 3),
                    aw_r["zone"],
                    aw_r["eta"],
                    aw_r["O_clamped_pct"],
                    round(nv_r["oven_actual_temp_c"], 3),
                    round(nv_r["pcb_temp_c"], 3),
                    nv_r["eta"],
                ]
            )

    if save_plot:
        fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(12, 8), sharex=True)
        times = [r["time_s"] for r in aw_records]
        ax1.plot(times, [r["oven_setpoint_c"] for r in aw_records], "k--", label="Oven Setpoint")
        ax1.plot(times, [r["oven_actual_temp_c"] for r in aw_records], label="Zone-PID Anti-Windup (Oven)", linewidth=2)
        ax1.plot(times, [r["oven_actual_temp_c"] for r in naive_records], label="Naive PID (Oven)", linewidth=1.8, linestyle="-.")
        ax1.set_ylabel("Temperature (°C)")
        ax1.set_title("Naive Fixed PID vs FLUXION Zone-Scheduled Anti-Windup PID")
        ax1.grid(True, alpha=0.4)
        ax1.legend()

        ax2.plot(times, [r["eta"] for r in aw_records], label="Anti-Windup Integral η", linewidth=2)
        ax2.plot(times, [r["eta"] for r in naive_records], label="Naive Integral η (Windup)", linewidth=1.8, linestyle="-.")
        ax2.set_xlabel("Time (s)")
        ax2.set_ylabel("Integral State η (°C·s)")
        ax2.grid(True, alpha=0.4)
        ax2.legend()

        fig.tight_layout()
        fig.savefig(out_dir / "model_comparison.png", dpi=150)
        plt.close(fig)

    print("\nCONTROLLER COMPARISON (Anti-Windup vs Naive PID)")
    print("-" * 52)
    print(f"Anti-Windup: max|eta|={aw_summary['max_abs_eta']}, clamps={aw_summary['windup_clamps']}, "
          f"zone_resets={aw_summary['zone_transitions']}, lyap_ok={aw_summary['lyapunov_verified']}")
    print(f"Naive PID:   max|eta|={naive_summary['max_abs_eta']}")
    print(f"Saved: {csv_path}")


if __name__ == "__main__":
    run_comparison(save_plot=True)
