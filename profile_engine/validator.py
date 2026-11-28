"""Reflow profile curve validation against solder-paste specifications."""

from __future__ import annotations

from typing import Dict, Iterable, List, Mapping, Sequence, Tuple


def _extract_columns(curve) -> Tuple[List[float], List[float], List[float]]:
    """Normalize either a list of row dicts or a DataFrame-like object into sorted float lists."""
    if hasattr(curve, "to_dict"):
        records = curve.to_dict(orient="records")
    elif isinstance(curve, Sequence):
        records = list(curve)
    else:
        raise TypeError("curve must be a sequence of dicts or a pandas DataFrame.")

    if not records:
        return [], [], []

    required = ("time_s", "predicted_pcb_temp_c", "oven_actual_temp_c")
    first = records[0]
    missing = [col for col in required if col not in first]
    if missing:
        raise KeyError(f"Missing columns: {missing}")

    rows = sorted(
        records,
        key=lambda r: float(r["time_s"]),
    )
    times = [float(r["time_s"]) for r in rows]
    pcb_temps = [float(r["predicted_pcb_temp_c"]) for r in rows]
    oven_temps = [float(r["oven_actual_temp_c"]) for r in rows]
    return times, pcb_temps, oven_temps


def calculate_time_above_threshold(
    time_series: Iterable[float],
    temperature_series: Iterable[float],
    threshold: float,
) -> float:
    """
    Calculate time above a temperature threshold using linear interpolation
    between consecutive readings.
    """
    times = [float(x) for x in time_series]
    temps = [float(x) for x in temperature_series]
    total_time = 0.0

    for i in range(1, len(times)):
        dt = times[i] - times[i - 1]
        if dt <= 0:
            continue

        temp0 = temps[i - 1]
        temp1 = temps[i]

        if temp0 >= threshold and temp1 >= threshold:
            total_time += dt
        elif temp0 < threshold and temp1 < threshold:
            continue
        else:
            fraction = (threshold - temp0) / (temp1 - temp0)
            crossing_time = dt * fraction
            if temp0 < threshold:
                total_time += dt - crossing_time
            else:
                total_time += crossing_time

    return total_time


def validate_profile(
    curve,
    specs: Mapping[str, float],
    oven_max_temp: float = 220.0,
) -> Dict:
    errors: List[str] = []
    warnings: List[str] = []

    try:
        times, pcb_temps, oven_temps = _extract_columns(curve)
    except KeyError as exc:
        return {"valid": False, "errors": [str(exc)], "warnings": warnings}

    if not times:
        return {"valid": False, "errors": ["Temperature curve is empty."], "warnings": warnings}
    if len(times) < 2:
        return {"valid": False, "errors": ["At least two readings are required."], "warnings": warnings}

    rates = []
    for i in range(1, len(times)):
        dt = times[i] - times[i - 1]
        if dt <= 0:
            return {
                "valid": False,
                "errors": ["Time values must be strictly increasing."],
                "warnings": warnings,
            }
        rates.append((pcb_temps[i] - pcb_temps[i - 1]) / dt)

    heating_rate = max(0.0, max(rates))
    cooling_rate = max(0.0, -min(rates))

    peak = max(pcb_temps)
    peak_index = pcb_temps.index(peak)
    time_to_peak = times[peak_index] - times[0]
    liquidus = float(specs["liquidus_c"])
    time_above_liquidus = calculate_time_above_threshold(times, pcb_temps, liquidus)
    max_oven_temp = max(oven_temps)

    if peak < specs["peak_min_c"]:
        errors.append("PCB peak temperature is below minimum.")
    if peak > specs["peak_max_c"]:
        errors.append("PCB peak temperature exceeds maximum.")
    if max_oven_temp > oven_max_temp:
        errors.append("Oven temperature exceeds hardware limit.")
    if heating_rate > specs["ramp_rate_max_c_per_s"]:
        errors.append("PCB heating rate exceeds maximum.")
    if time_above_liquidus < specs["reflow_time_min_s"]:
        errors.append("Time above liquidus is below minimum.")
    if time_above_liquidus > specs["reflow_time_max_s"]:
        errors.append("Time above liquidus exceeds maximum.")
    if time_to_peak < specs["time_to_peak_min_s"]:
        errors.append("Time to peak is below minimum.")
    if time_to_peak > specs["time_to_peak_max_s"]:
        errors.append("Time to peak exceeds maximum.")

    warnings.append("Validation uses physics + Zone-Scheduled Anti-Windup PID simulation.")

    return {
        "valid": len(errors) == 0,
        "errors": errors,
        "warnings": warnings,
        "predicted_peak_c": peak,
        "time_to_peak_sec": time_to_peak,
        "time_above_liquidus_sec": time_above_liquidus,
        "max_oven_temp_c": max_oven_temp,
        "max_heating_rate_c_per_sec": heating_rate,
        "max_cooling_rate_c_per_sec": cooling_rate,
    }
