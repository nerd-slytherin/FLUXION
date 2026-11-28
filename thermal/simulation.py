"""
Thermal plant simulations for FLUXION:
  1. simulate_pcb(): preserves the two-stage oven->PCB thermal model interface from smart-oven.
  2. simulate_anti_windup_reflow(): closed-loop Zone-Scheduled Anti-Windup PID simulation
     with Lyapunov verification and naive-PID ablation support (replaces ML prediction).
"""

from __future__ import annotations

from typing import Dict, List, Sequence, Tuple

from thermal.zone_pid import PlantModel, ZonePIDController


def simulate_pcb(
    profile: Sequence[Tuple[float, float]],
    thermal_tau: float,
    board_area: float,
    thickness: float,
    copper_factor: float,
    initial_temp: float = 25.0,
    oven_initial_temp: float = 25.0,
    oven_tau: float = 60.0,
) -> List[Dict]:
    """
    Two-stage first-order thermal simulation (oven response -> PCB thermal lag).
    Preserves the smart-oven signature and output schema.
    """
    oven_temp = float(oven_initial_temp)
    pcb_temp = float(initial_temp)

    time_elapsed = 0
    records: List[Dict] = []

    for target_temp, duration in profile:
        for _ in range(int(duration)):
            previous_pcb_temp = pcb_temp
            oven_temp += (float(target_temp) - oven_temp) / float(oven_tau)
            pcb_temp += (oven_temp - pcb_temp) / float(thermal_tau)

            records.append(
                {
                    "time_s": time_elapsed,
                    "oven_setpoint_c": float(target_temp),
                    "oven_tau": float(oven_tau),
                    "oven_actual_temp_c": oven_temp,
                    "previous_pcb_temp_c": previous_pcb_temp,
                    "board_area_cm2": float(board_area),
                    "thickness_mm": float(thickness),
                    "copper_factor": float(copper_factor),
                    "pcb_temp_c": pcb_temp,
                }
            )
            time_elapsed += 1

    return records


def simulate_anti_windup_reflow(
    profile: Sequence[Tuple[float, float]],
    thermal_tau: float,
    board_area: float = 100.0,
    thickness: float = 1.6,
    copper_factor: float = 2.0,
    initial_temp: float = 25.0,
    oven_initial_temp: float = 25.0,
    oven_tau: float = 140.0,
    k_pl: float = 320.0,
    mode_id: int = 1,
    use_anti_windup: bool = True,
) -> Tuple[List[Dict], Dict]:
    """
    Closed-loop discrete-time reflow simulation combining FLUXION's Zone-Scheduled
    Anti-Windup PID controller with the two-stage oven + PCB thermal plant.

    Replaces ML thermal/control surrogates with physics + verified anti-windup PID.
    """
    plant: PlantModel = ZonePIDController.identify_plant_from_step(
        L_s=10.0, T_s=float(oven_tau), dT_ss=float(k_pl) * 0.50, du=0.50, o_max_pct=100.0
    )
    ctrl = ZonePIDController(plant=plant)
    ctrl.reset(oven_initial_temp)

    oven_temp = float(oven_initial_temp)
    pcb_temp = float(initial_temp)
    last_oven_temp = oven_temp
    naive_eta = 0.0
    tamb = float(initial_temp)

    time_elapsed = 0
    records: List[Dict] = []

    windup_clamps = 0
    max_eta = 0.0
    lyap_failures = 0

    num_stages = len(profile)
    for stage_idx, (target_temp, duration) in enumerate(profile):
        is_cooling_stage = (stage_idx == num_stages - 1) and (float(target_temp) <= 90.0)
        allow_heating = not is_cooling_stage

        for _ in range(int(duration)):
            previous_pcb_temp = pcb_temp
            t_sp = float(target_temp)

            if use_anti_windup:
                step = ctrl.step(
                    T_k=oven_temp,
                    T_sp=t_sp,
                    dt_s=1.0,
                    allow_heating=allow_heating,
                    fault_active=False,
                    mode_id=mode_id,
                )
                o_raw = step.O_raw
                o_clamped = step.O_clamped
                eta = step.eta
                zone_name = step.zone.value
                windup_active = step.windup_active
                t_on_ms = step.t_on_ms
                lyap_ok = step.lyapunov.theorem1_valid
                overdamped = step.lyapunov.is_overdamped
                lyap_a = step.lyapunov.A
                lyap_c = step.lyapunov.C
                if windup_active:
                    windup_clamps += 1
                if allow_heating and (not lyap_ok or (step.gains.Ki > 0 and not overdamped)):
                    lyap_failures += 1
            else:
                # Naive fixed PID baseline (for anti-windup benchmarking)
                e_k = t_sp - oven_temp
                delta_k = -(oven_temp - last_oven_temp)
                kp, ki, kd = 5.5, 0.08, 15.0
                if not allow_heating:
                    o_raw = 0.0
                    o_clamped = 0.0
                else:
                    naive_eta += e_k
                    o_raw = kp * e_k + ki * naive_eta + kd * delta_k
                    o_clamped = max(0.0, min(100.0, o_raw))
                eta = naive_eta
                zone_name = "COOLING" if not allow_heating else "NAIVE_PID"
                windup_active = False
                t_on_ms = ZonePIDController.compute_tpc_on_time_ms(o_clamped)
                lyap_res = ZonePIDController.check_lyapunov_stability(
                    plant,
                    ZonePIDController.get_zone_gains(ctrl.current_zone, mode_id, oven_temp, t_sp),
                )
                lyap_ok = lyap_res.theorem1_valid
                overdamped = lyap_res.is_overdamped
                lyap_a = lyap_res.A
                lyap_c = lyap_res.C

            last_oven_temp = oven_temp
            max_eta = max(max_eta, abs(eta))

            # Advance oven plant (open door / fan during final cooling stage)
            cool_mult = 3.5 if is_cooling_stage else 1.0
            oven_temp += (-cool_mult * plant.alpha * (oven_temp - tamb) + plant.beta * o_clamped)
            # Advance PCB thermal lag
            pcb_temp += (oven_temp - pcb_temp) / float(thermal_tau)

            records.append(
                {
                    "time_s": time_elapsed,
                    "oven_setpoint_c": t_sp,
                    "oven_tau": float(oven_tau),
                    "oven_actual_temp_c": oven_temp,
                    "previous_pcb_temp_c": previous_pcb_temp,
                    "board_area_cm2": float(board_area),
                    "thickness_mm": float(thickness),
                    "copper_factor": float(copper_factor),
                    "pcb_temp_c": pcb_temp,
                    "zone": zone_name,
                    "O_raw_pct": round(o_raw, 2),
                    "O_clamped_pct": round(o_clamped, 2),
                    "eta": round(eta, 2),
                    "windup_active": bool(windup_active),
                    "t_on_ms": int(t_on_ms),
                    "lyap_A": round(lyap_a, 4),
                    "lyap_C": round(lyap_c, 5),
                    "lyap_ok": bool(lyap_ok),
                    "overdamped": bool(overdamped),
                }
            )
            time_elapsed += 1

    summary = {
        "controller_type": "Zone-Scheduled Anti-Windup PID" if use_anti_windup else "Naive Fixed PID",
        "zone_transitions": ctrl.zone_transitions if use_anti_windup else 0,
        "windup_clamps": windup_clamps,
        "max_abs_eta": round(max_eta, 2),
        "lyapunov_failures": lyap_failures,
        "lyapunov_verified": use_anti_windup and lyap_failures == 0,
        "sample_rate_hz": 1.0,
        "t_cycle_ms": 2000,
    }
    return records, summary
