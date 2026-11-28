"""Peak-time diagnostic using lumped thermal simulation + Zone-PID Anti-Windup."""

from __future__ import annotations

from thermal.heat_transfer import calculate_pcb_thermal_tau
from thermal.simulation import simulate_anti_windup_reflow

board_area = 100.0
thickness = 1.6
copper_factor = 2.0
pcb_tau = calculate_pcb_thermal_tau(board_area, thickness, copper_factor)

# Test maximum constant 220C oven setpoint under closed-loop Anti-Windup PID
schedule = [(220, 600)]

records, summary = simulate_anti_windup_reflow(
    profile=schedule,
    thermal_tau=pcb_tau,
    board_area=board_area,
    thickness=thickness,
    copper_factor=copper_factor,
    initial_temp=25.0,
    oven_initial_temp=25.0,
    oven_tau=140.0,
    use_anti_windup=True,
)

target = 210.0
reached = [r for r in records if r["pcb_temp_c"] >= target]

print("\nPEAK TIME DIAGNOSTIC (ANTI-WINDUP PID)")
print("-" * 42)
print("PCB thermal tau:", pcb_tau)
print("Maximum oven setpoint: 220°C")
print("Required PCB peak:", target, "°C")
if reached:
    print("Time to reach 210°C:", reached[0]["time_s"], "seconds")
else:
    print("PCB did not reach 210°C within 600s.")
print("PCB temperature at 396 seconds:", round(records[395]["pcb_temp_c"], 2), "°C")
print("PCB temperature at 600 seconds:", round(records[599]["pcb_temp_c"], 2), "°C")
print("Anti-windup summary:", summary)
