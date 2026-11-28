"""Thermal response diagnostic using Zone-Scheduled Anti-Windup PID."""

from __future__ import annotations

import csv
from pathlib import Path

from profile_engine.optimizer import ReflowOptimizer

optimizer = ReflowOptimizer()
test_schedule = [(220, 600)]

curve, summary = optimizer.predict_temperature_curve(
    oven_schedule=test_schedule,
    board_area=100.0,
    thickness=1.6,
    copper_factor=2.0,
    oven_tau=140.0,
    use_anti_windup=True,
)

print("\nTHERMAL RESPONSE DIAGNOSTIC (ANTI-WINDUP PID)")
print("-" * 46)
print("Final oven temperature:", round(curve[-1]["oven_actual_temp_c"], 2), "°C")
print("Final predicted PCB temperature:", round(curve[-1]["predicted_pcb_temp_c"], 2), "°C")
print("Maximum predicted PCB temperature:", round(max(r["predicted_pcb_temp_c"] for r in curve), 2), "°C")
print("Time above 183°C:", sum(1 for r in curve if r["predicted_pcb_temp_c"] >= 183.0), "seconds")
print("Anti-windup summary:", summary)

out_path = Path("data/processed/thermal_response_test.csv")
out_path.parent.mkdir(parents=True, exist_ok=True)
with out_path.open("w", newline="", encoding="utf-8") as fh:
    writer = csv.DictWriter(fh, fieldnames=list(curve[0].keys()))
    writer.writeheader()
    writer.writerows(curve)
print("Diagnostic data saved to:", out_path)
