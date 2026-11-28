"""Five-stage reflow profile builder backed by Zone-Scheduled Anti-Windup PID."""

from __future__ import annotations

from typing import Dict, Mapping

from profile_engine.optimizer import ReflowOptimizer


def generate_profile(
    specs: Mapping[str, float],
    board_features: Mapping[str, float],
    oven_max_temp: float = 250.0,
) -> Dict:
    required_keys = [
        "preheat_temp",
        "preheat_time",
        "soak_temp",
        "soak_time",
        "reflow_temp",
        "reflow_time",
        "peak_temp",
        "peak_time",
        "cooling_temp",
        "cooling_time",
    ]
    missing = [key for key in required_keys if key not in specs]
    if missing:
        raise ValueError(f"Missing profile specifications: {missing}")

    profile = [
        {"stage": "Preheat", "temperature": specs["preheat_temp"], "duration_sec": specs["preheat_time"]},
        {"stage": "Soak", "temperature": specs["soak_temp"], "duration_sec": specs["soak_time"]},
        {"stage": "Reflow", "temperature": specs["reflow_temp"], "duration_sec": specs["reflow_time"]},
        {"stage": "Peak", "temperature": specs["peak_temp"], "duration_sec": specs["peak_time"]},
        {"stage": "Cooling", "temperature": specs["cooling_temp"], "duration_sec": specs["cooling_time"]},
    ]
    schedule = [(stage["temperature"], stage["duration_sec"]) for stage in profile]

    optimizer = ReflowOptimizer()
    prediction = optimizer.evaluate_schedule(
        oven_schedule=schedule,
        board_area=float(board_features["board_area_cm2"]),
        thickness=float(board_features["thickness_mm"]),
        copper_factor=float(board_features["copper_factor"]),
        oven_max_temp=oven_max_temp,
    )

    return {
        "profile": profile,
        "predicted_peak_c": prediction["predicted_peak_c"],
        "predicted_curve": prediction["predicted_curve"],
        "validation": {
            "valid": prediction["valid"],
            "errors": prediction["errors"],
            "warnings": prediction["warnings"],
        },
        "anti_windup": prediction["anti_windup"],
    }
