"""Illustrative reflow temperature curve visualization (pure NumPy/Matplotlib)."""

from __future__ import annotations

from pathlib import Path
import numpy as np
import matplotlib.pyplot as plt


def main(show_plot: bool = False) -> None:
    time_points = np.array([0, 30, 60, 90, 110, 130, 160, 190, 210, 225, 240, 250, 260, 275, 290, 310, 335, 360])
    temperature_points = np.array([25, 75, 125, 160, 165, 165, 166, 170, 180, 195, 210, 220, 215, 190, 160, 110, 60, 35])

    time_grid = np.linspace(0, 360, 1000)
    temperature = np.interp(time_grid, time_points, temperature_points)

    fig, ax = plt.subplots(figsize=(12, 6))
    ax.plot(time_grid, temperature, linewidth=3, color="black", label="Illustrative PCB temperature")
    ax.axhline(y=183, color="red", linestyle="--", linewidth=1.5, label="Liquidus temperature: 183°C")
    ax.axhline(y=220, color="gray", linestyle=":", label="Illustrative peak: 220°C")

    ax.axvspan(0, 110, alpha=0.12, color="yellow")
    ax.axvspan(110, 225, alpha=0.12, color="orange")
    ax.axvspan(225, 275, alpha=0.12, color="red")
    ax.axvspan(275, 360, alpha=0.12, color="skyblue")

    ax.text(50, 12, "Preheat", ha="center", fontsize=12)
    ax.text(165, 12, "Thermal Soak", ha="center", fontsize=12)
    ax.text(250, 12, "Reflow", ha="center", fontsize=12)
    ax.text(320, 12, "Cooling", ha="center", fontsize=12)

    ax.set_title("Reflow Temperature Profile", fontsize=16)
    ax.set_xlabel("Time (seconds)", fontsize=12)
    ax.set_ylabel("Temperature (°C)", fontsize=12)
    ax.set_xlim(0, 370)
    ax.set_ylim(0, 240)
    ax.grid(True, alpha=0.4)
    ax.legend()
    fig.tight_layout()

    out_dir = Path("data/processed")
    out_dir.mkdir(parents=True, exist_ok=True)
    out_path = out_dir / "reflow_profile_shape.png"
    fig.savefig(out_path, dpi=200)
    if show_plot:
        plt.show()
    plt.close(fig)
    print("Illustrative reflow profile saved to:", out_path)


if __name__ == "__main__":
    main(show_plot=False)
