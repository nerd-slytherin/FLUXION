"""Create empty step-test / thermal calibration CSV template."""

from __future__ import annotations

import csv
from pathlib import Path

columns = [
    "time_s",
    "oven_setpoint_c",
    "oven_actual_temp_c",
    "pcb_temp_c",
    "board_area_cm2",
    "thickness_mm",
    "copper_factor",
    "sensor_location",
    "notes",
]

output = Path("data/processed")
output.mkdir(parents=True, exist_ok=True)
file_path = output / "thermal_calibration.csv"

with file_path.open("w", newline="", encoding="utf-8") as fh:
    writer = csv.writer(fh)
    writer.writerow(columns)

print("Calibration template created:", file_path)
print("Columns:", columns)
