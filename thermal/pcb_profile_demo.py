"""
Five-stage reflow profile demonstration comparing Open-Loop Physics Response
against FLUXION Closed-Loop Zone-Scheduled Anti-Windup PID (replaces XGBoost demo).
"""

from __future__ import annotations

from pathlib import Path
import matplotlib.pyplot as plt

from thermal.heat_transfer import calculate_pcb_thermal_tau
from thermal.simulation import simulate_anti_windup_reflow, simulate_pcb


def main(show_plot: bool = False) -> None:
    schedule = [
        (100, 60),  # Preheat
        (140, 60),  # Soak 1
        (170, 60),  # Soak 2
        (210, 45),  # Peak
        (80, 60),   # Cooling
    ]
    stage_names = ["Preheat", "Soak 1", "Soak 2", "Peak", "Cooling"]

    board_area, thickness, copper_factor, oven_tau = 100.0, 1.6, 2.0, 60.0
    thermal_tau = calculate_pcb_thermal_tau(board_area, thickness, copper_factor)

    physics_records = simulate_pcb(
        profile=schedule,
        thermal_tau=thermal_tau,
        board_area=board_area,
        thickness=thickness,
        copper_factor=copper_factor,
        initial_temp=25.0,
        oven_initial_temp=25.0,
        oven_tau=oven_tau,
    )
    aw_records, aw_summary = simulate_anti_windup_reflow(
        profile=schedule,
        thermal_tau=thermal_tau,
        board_area=board_area,
        thickness=thickness,
        copper_factor=copper_factor,
        initial_temp=25.0,
        oven_initial_temp=25.0,
        oven_tau=140.0,
        use_anti_windup=True,
    )

    stage_boundaries = [0]
    for _, duration in schedule:
        stage_boundaries.append(stage_boundaries[-1] + duration)
    setpoint_values = [temp for temp, _ in schedule] + [schedule[-1][0]]

    fig, ax = plt.subplots(figsize=(14, 7))
    ax.step(stage_boundaries, setpoint_values, where="post", label="Oven Target Setpoint", linewidth=2)
    ax.plot(
        [r["time_s"] for r in physics_records],
        [r["pcb_temp_c"] for r in physics_records],
        label="Open-Loop Physics Model - PCB",
        linewidth=2,
    )
    ax.plot(
        [r["time_s"] for r in aw_records],
        [r["pcb_temp_c"] for r in aw_records],
        label="Zone-PID Anti-Windup Controller - PCB",
        linewidth=2,
    )
    ax.axhline(210, linestyle="--", label="Reference Minimum Peak")

    for boundary in stage_boundaries[1:-1]:
        ax.axvline(boundary, linestyle=":", alpha=0.7)
    for i, name in enumerate(stage_names):
        midpoint = (stage_boundaries[i] + stage_boundaries[i + 1]) / 2.0
        ax.text(midpoint, 1.02, name, transform=ax.get_xaxis_transform(), ha="center", fontsize=9)

    ax.set_xlabel("Time (seconds)")
    ax.set_ylabel("Temperature (°C)")
    ax.set_title("Five-Stage Reflow Profile: Open-Loop Physics vs Anti-Windup Zone-PID")
    ax.grid(True)
    ax.legend()
    fig.tight_layout()

    out_dir = Path("data/processed")
    out_dir.mkdir(parents=True, exist_ok=True)
    out_path = out_dir / "five_stage_comparison.png"
    fig.savefig(out_path, dpi=150)
    if show_plot:
        plt.show()
    plt.close(fig)

    print("Open-Loop PCB peak:", round(max(r["pcb_temp_c"] for r in physics_records), 2), "°C")
    print("Anti-Windup PCB peak:", round(max(r["pcb_temp_c"] for r in aw_records), 2), "°C")
    print("Anti-Windup summary:", aw_summary)
    print("Graph saved:", out_path)


if __name__ == "__main__":
    main(show_plot=False)
