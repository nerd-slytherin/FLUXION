"""
FLUXION Control Verification Suite
Verifies:
  1. Zone-scheduled discrete-time PID with conditional integration + zone-transition reset
  2. Anti-windup effectiveness vs. naive unclamped PID on the 1280 W lumped thermal model
  3. Lyapunov stability conditions (Theorem 1: A > 0, C > 0; Overdamped: A^2 >= 4C)
  4. Open-loop step-test parameter identification (L, T, K_pl, alpha, beta)
  5. Time-Proportional Control (TPC) 50 Hz half-cycle alignment (10 ms)
"""

import math
from dataclasses import dataclass

O_MAX = 100.0
T_CYCLE_MS = 2000
HALF_CYCLE_MS = 10


@dataclass
class PlantModel:
    L_s: float
    T_s: float
    K_pl: float
    alpha: float
    beta: float


def identify_plant_from_step(L_s: float, T_s: float, dT_ss: float, du: float) -> PlantModel:
    K_pl = dT_ss / du
    alpha = 1.0 / T_s
    beta = alpha * K_pl / O_MAX
    return PlantModel(L_s=L_s, T_s=T_s, K_pl=K_pl, alpha=alpha, beta=beta)


def check_lyapunov(plant: PlantModel, Kp: float, Ki: float, Kd: float) -> dict:
    denom = 1.0 + plant.beta * Kd
    assert denom > 0.0, f"Denominator 1+beta*Kd must be > 0, got {denom}"
    A = (plant.alpha + plant.beta * Kp) / denom
    C = (plant.beta * Ki) / denom
    margin = A * A - 4.0 * C
    zeta = A / (2.0 * math.sqrt(C)) if C > 0 else float("inf")
    thm1 = (plant.beta > 0 and plant.alpha >= 0 and Kp > 0 and A > 0 and (Ki == 0 or C > 0))
    return {
        "A": A,
        "C": C,
        "zeta": zeta,
        "margin": margin,
        "theorem1": thm1,
        "overdamped": margin >= 0.0,
    }


def tpc_on_time_ms(output_pct: float) -> int:
    if output_pct <= 0.0:
        return 0
    if output_pct >= 100.0:
        return T_CYCLE_MS
    raw = (T_CYCLE_MS * output_pct) / 100.0
    return int(round(raw / HALF_CYCLE_MS) * HALF_CYCLE_MS)


def get_zone_gains(zone: str, mode_id: int, T_k: float, T_sp: float):
    if zone in ("COOLING", "FAULT"):
        return (0.0, 0.0, 0.0)
    low_temp = (mode_id == 3)
    if zone == "HEATING":
        if low_temp:
            return (8.0, 0.0, 4.0) if T_k < 90.0 else (9.5, 0.0, 5.0)
        if T_k < 100.0:
            return (12.0, 0.0, 4.0)
        if T_sp > 200.0:
            return (14.0, 0.0, 5.0)
        return (11.0, 0.0, 5.0)
    if zone == "BRAKING":
        if low_temp:
            return (3.5, 0.0, 22.0)
        if T_sp > 200.0:
            return (4.5, 0.0, 38.0)
        return (4.0, 0.0, 30.0)
    # TRACKING
    if low_temp:
        return (6.5, 0.090, 14.0)
    if T_sp > 200.0:
        return (9.0, 0.140, 18.0)
    return (7.8, 0.115, 16.0)


def simulate_profile(mode_id: int, waypoints, plant: PlantModel, use_anti_windup: bool = True):
    T = 25.0
    Tamb = 25.0
    last_T = 25.0
    eta = 0.0
    wp = 1
    soak = 0
    state = "RAMPING"
    zone = "HEATING"

    peak_T = T
    windup_events = 0
    zone_resets = 0
    max_eta = 0.0
    lyap_failures = 0

    for t in range(1, 900):
        Tsp = waypoints[wp][1]
        if state == "RAMPING" and T >= Tsp - 4.0:
            state = "SOAKING"
            soak = 0
            if use_anti_windup:
                eta = 0.0
        elif state == "SOAKING":
            soak += 1
            if soak >= waypoints[wp][2]:
                wp += 1
                soak = 0
                if use_anti_windup:
                    eta = 0.0
                if wp >= len(waypoints) - 1:
                    state = "COOLING"
                    Tsp = 25.0
                else:
                    state = "RAMPING"
                    Tsp = waypoints[wp][1]
        elif state == "COOLING" and T <= 55.0:
            break

        e_k = Tsp - T
        delta_k = -(T - last_T)
        dTdt = -delta_k
        last_T = T

        if use_anti_windup:
            if state == "COOLING":
                next_zone = "COOLING"
            elif (zone == "HEATING" and e_k > 8.0) or (zone != "HEATING" and e_k > 12.0):
                next_zone = "HEATING"
            elif e_k < -1.5 or (0.0 <= e_k <= 5.0 and dTdt >= 0.70):
                next_zone = "BRAKING"
            elif zone == "BRAKING" and (e_k < -0.8 or dTdt >= 0.35):
                next_zone = "BRAKING"
            else:
                next_zone = "TRACKING"

            if next_zone != zone:
                eta = 0.0
                zone = next_zone
                zone_resets += 1

            Kp, Ki, Kd = get_zone_gains(zone, mode_id, T, Tsp)
            if zone == "COOLING":
                O_clamped = 0.0
                eta = 0.0
            else:
                if Ki > 0.0:
                    eta_max = O_MAX / Ki
                    eta_cand = eta + e_k
                    o_cand = Kp * e_k + Ki * eta_cand + Kd * delta_k
                    if (o_cand > O_MAX and e_k > 0.0) or (o_cand < 0.0 and e_k < 0.0):
                        windup_events += 1
                        eta = max(-eta_max, min(eta_max, eta))
                    elif abs(eta_cand) > eta_max:
                        windup_events += 1
                        eta = max(-eta_max, min(eta_max, eta_cand))
                    else:
                        eta = eta_cand
                else:
                    eta = 0.0
                O_raw = Kp * e_k + Ki * eta + Kd * delta_k
                O_clamped = max(0.0, min(O_MAX, O_raw))

                res = check_lyapunov(plant, Kp, Ki, Kd)
                if not res["theorem1"] or (Ki > 0 and not res["overdamped"]):
                    lyap_failures += 1
        else:
            # Naive fixed PID with no anti-windup and no zone reset
            Kp, Ki, Kd = (5.5, 0.08, 15.0)
            if state == "COOLING":
                O_clamped = 0.0
            else:
                eta += e_k
                O_clamped = max(0.0, min(O_MAX, Kp * e_k + Ki * eta + Kd * delta_k))

        max_eta = max(max_eta, abs(eta))
        t_on = tpc_on_time_ms(O_clamped)
        assert t_on % HALF_CYCLE_MS == 0

        cool_mult = 3.5 if state == "COOLING" else 1.0
        T += (-cool_mult * plant.alpha * (T - Tamb) + plant.beta * O_clamped)
        peak_T = max(peak_T, T)

    return {
        "peak_T": peak_T,
        "max_eta": max_eta,
        "windup_events": windup_events,
        "zone_resets": zone_resets,
        "lyap_failures": lyap_failures,
    }


def main():
    plant = identify_plant_from_step(L_s=10.0, T_s=140.0, dT_ss=160.0, du=0.50)
    print(f"Plant: K_pl={plant.K_pl:.1f} C, alpha={plant.alpha:.5f} /s, beta={plant.beta:.5f} C/(s*%)")

    # 1. Verify Lyapunov stability across all zones & modes
    for mode_id in (1, 2, 3):
        for zone in ("HEATING", "TRACKING", "BRAKING"):
            Kp, Ki, Kd = get_zone_gains(zone, mode_id, 170.0, 220.0)
            r = check_lyapunov(plant, Kp, Ki, Kd)
            assert r["theorem1"], f"Theorem 1 failed for M{mode_id} {zone}: {r}"
            assert r["overdamped"], f"Overdamped check failed for M{mode_id} {zone}: {r}"
    print("[PASS] Lyapunov Theorem 1 (A>0, C>0) & Overdamped (A^2>=4C) verified across all modes/zones.")

    # 2. Verify TPC alignment
    for pct in (0.0, 12.3, 50.0, 77.8, 100.0):
        ton = tpc_on_time_ms(pct)
        assert 0 <= ton <= T_CYCLE_MS and ton % HALF_CYCLE_MS == 0
    print("[PASS] TPC 50 Hz half-cycle alignment (10 ms) verified.")

    # 3. Compare Naive Windup PID vs FLUXION Anti-Windup Zone PID on SAC305 & Sn63Pb37
    sac305 = [
        ("START", 25.0, 0), ("PREHEAT", 150.0, 45), ("SOAK1", 175.0, 40),
        ("SOAK2", 200.0, 35), ("REFLOW", 245.0, 25), ("COOLING", 25.0, 0)
    ]
    sn63 = [
        ("START", 25.0, 0), ("PREHEAT", 130.0, 45), ("SOAK1", 150.0, 35),
        ("SOAK2", 175.0, 30), ("REFLOW", 220.0, 20), ("COOLING", 25.0, 0)
    ]

    naive_sac = simulate_profile(1, sac305, plant, use_anti_windup=False)
    aw_sac = simulate_profile(1, sac305, plant, use_anti_windup=True)
    aw_sn = simulate_profile(2, sn63, plant, use_anti_windup=True)

    print(f"SAC305 Naive PID  -> Peak={naive_sac['peak_T']:.2f} C, max|eta|={naive_sac['max_eta']:.1f}")
    print(f"SAC305 FLUXION AW -> Peak={aw_sac['peak_T']:.2f} C, max|eta|={aw_sac['max_eta']:.1f}, "
          f"resets={aw_sac['zone_resets']}, aw_clamps={aw_sac['windup_events']}, lyap_fail={aw_sac['lyap_failures']}")
    print(f"Sn63Pb FLUXION AW -> Peak={aw_sn['peak_T']:.2f} C, max|eta|={aw_sn['max_eta']:.1f}, "
          f"resets={aw_sn['zone_resets']}, aw_clamps={aw_sn['windup_events']}, lyap_fail={aw_sn['lyap_failures']}")

    assert 241.0 <= aw_sac["peak_T"] <= 252.0, f"SAC305 peak out of target window: {aw_sac['peak_T']}"
    assert aw_sac["peak_T"] < naive_sac["peak_T"], "Anti-windup should beat naive PID overshoot"
    assert aw_sac["max_eta"] < naive_sac["max_eta"], "Anti-windup must bound integral eta"
    assert aw_sac["lyap_failures"] == 0
    assert 216.0 <= aw_sn["peak_T"] <= 226.0, f"Sn63Pb37 peak out of target window: {aw_sn['peak_T']}"
    assert aw_sn["lyap_failures"] == 0
    print("[PASS] Anti-windup & profile tracking verification succeeded.")

    # 4. Explicit saturation test in TRACKING: verify conditional integration inhibits eta growth
    Kp, Ki, Kd = get_zone_gains("TRACKING", 1, 210.0, 220.0)
    eta = 0.0
    eta_max = O_MAX / Ki
    e_k = 12.0  # large enough with Kp=9.0 that Kp*e_k = 108% > O_MAX (saturated!)
    windup_triggered = False
    for _ in range(10):
        eta_cand = eta + e_k
        o_cand = Kp * e_k + Ki * eta_cand
        if (o_cand > O_MAX and e_k > 0.0) or (o_cand < 0.0 and e_k < 0.0):
            windup_triggered = True
            eta = max(-eta_max, min(eta_max, eta))
        else:
            eta = eta_cand
    assert windup_triggered and eta == 0.0, f"Expected eta=0 when saturated at e_k=12, got eta={eta}"
    print("[PASS] Conditional integration inhibited integral wind-up during saturation (eta remained 0.0).")

    # 5. Open-loop step-test identification check (recover L, T, K_pl, alpha, beta)
    sim_T = 25.0
    duty = 50.0
    T_hist = [sim_T]
    for _ in range(500):
        # 10s transport lag approximated by delayed step input after t=10
        u_eff = duty if len(T_hist) > 10 else 0.0
        sim_T += (-plant.alpha * (sim_T - 25.0) + plant.beta * u_eff)
        T_hist.append(sim_T)
    slopes = [(T_hist[i] - T_hist[i - 5]) / 5.0 for i in range(5, len(T_hist))]
    r_max = max(slopes)
    idx_infl = slopes.index(r_max) + 5
    L_est = (idx_infl - 2.5) - ((0.5 * (T_hist[idx_infl] + T_hist[idx_infl - 5]) - 25.0) / r_max)
    dTss_est = T_hist[-1] - 25.0
    T_est = dTss_est / r_max
    id_plant = identify_plant_from_step(L_est, T_est, dTss_est, duty / 100.0)
    assert abs(id_plant.alpha - plant.alpha) / plant.alpha < 0.10
    assert abs(id_plant.beta - plant.beta) / plant.beta < 0.10
    print(f"[PASS] Step-test ID recovered alpha={id_plant.alpha:.5f}, beta={id_plant.beta:.5f} (<10% error).")


if __name__ == "__main__":
    main()
