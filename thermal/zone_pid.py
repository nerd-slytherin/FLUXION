"""
FLUXION — Discrete-Time Zone-Scheduled PID Controller with Anti-Windup & Lyapunov Check.

Matches firmware/reflow_oven/ZonePID.h and ZonePID.cpp bit-for-bit in control law,
anti-windup architecture, 50 Hz TPC half-cycle alignment, step-test plant
identification, and Lyapunov stability verification.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from enum import Enum
from typing import List, Tuple

O_MAX_PCT = 100.0
T_CYCLE_MS_DEFAULT = 2000
HALF_CYCLE_MS_DEFAULT = 10


class ControlZone(str, Enum):
    HEATING = "HEATING"
    TRACKING = "TRACKING"
    BRAKING = "BRAKING"
    COOLING = "COOLING"
    FAULT = "FAULT"


@dataclass(frozen=True)
class PIDGains:
    Kp: float
    Ki: float
    Kd: float


@dataclass
class PlantModel:
    L_s: float
    T_s: float
    K_pl: float
    alpha: float
    beta: float
    valid: bool = True


@dataclass
class LyapunovResult:
    denom: float
    A: float
    C: float
    omega_n: float
    zeta: float
    overdamped_margin: float
    theorem1_valid: bool
    is_overdamped: bool


@dataclass
class ZonePIDConfig:
    o_max_pct: float = 100.0
    heat_enter_err_c: float = 12.0
    heat_exit_err_c: float = 8.0
    brake_overshoot_c: float = 1.5
    brake_approach_err_c: float = 5.0
    brake_rate_thresh_cs: float = 0.70
    brake_exit_overshoot_c: float = 0.8
    brake_exit_rate_cs: float = 0.35


@dataclass
class ZonePIDStep:
    e_k: float
    eta: float
    delta_k: float
    zone: ControlZone
    zone_changed: bool
    integral_reset: bool
    gains: PIDGains
    O_raw: float
    O_clamped: float
    t_on_ms: int
    windup_active: bool
    saturated: bool
    lyapunov: LyapunovResult


def _clamp(val: float, lo: float, hi: float) -> float:
    if val < lo:
        return lo
    if val > hi:
        return hi
    return val


class ZonePIDController:
    """Discrete-time zone-scheduled PID with 3-layer anti-windup and Lyapunov checks."""

    def __init__(
        self,
        cfg: ZonePIDConfig | None = None,
        plant: PlantModel | None = None,
    ) -> None:
        self.cfg = cfg or ZonePIDConfig()
        self.plant = plant or self.default_plant_model()
        self.current_zone = ControlZone.COOLING
        self._last_temp_c = 25.0
        self._has_last_temp = False
        self.eta = 0.0
        self.zone_transitions = 0

    @staticmethod
    def default_plant_model() -> PlantModel:
        """Nominal 20 L, 1280 W, 230 V AC oven model: L=10s, T=140s, K_pl=320 C."""
        return ZonePIDController.identify_plant_from_step(
            L_s=10.0, T_s=140.0, dT_ss=160.0, du=0.50, o_max_pct=100.0
        )

    def reset(
        self,
        initial_temp_c: float,
        initial_zone: ControlZone = ControlZone.COOLING,
    ) -> None:
        self._last_temp_c = float(initial_temp_c)
        self._has_last_temp = True
        self.eta = 0.0
        self.current_zone = initial_zone
        self.zone_transitions = 0

    def reset_integral(self) -> None:
        self.eta = 0.0

    def set_plant_model(self, model: PlantModel) -> None:
        self.plant = model

    def classify_zone(
        self,
        e_k: float,
        dTdt: float,
        allow_heating: bool,
        fault_active: bool,
    ) -> ControlZone:
        if fault_active:
            return ControlZone.FAULT
        if not allow_heating:
            return ControlZone.COOLING

        if self.current_zone == ControlZone.HEATING:
            if e_k > self.cfg.heat_exit_err_c:
                return ControlZone.HEATING
        else:
            if e_k > self.cfg.heat_enter_err_c:
                return ControlZone.HEATING

        if e_k < -self.cfg.brake_overshoot_c:
            return ControlZone.BRAKING
        if (
            0.0 <= e_k <= self.cfg.brake_approach_err_c
            and dTdt >= self.cfg.brake_rate_thresh_cs
        ):
            return ControlZone.BRAKING
        if self.current_zone == ControlZone.BRAKING and (
            e_k < -self.cfg.brake_exit_overshoot_c
            or dTdt >= self.cfg.brake_exit_rate_cs
        ):
            return ControlZone.BRAKING

        return ControlZone.TRACKING

    @staticmethod
    def get_zone_gains(
        zone: ControlZone,
        mode_id: int,
        T_k: float,
        T_sp: float,
    ) -> PIDGains:
        if zone in (ControlZone.FAULT, ControlZone.COOLING):
            return PIDGains(0.0, 0.0, 0.0)

        low_temp = mode_id == 3

        if zone == ControlZone.HEATING:
            if low_temp:
                return PIDGains(8.0, 0.0, 4.0) if T_k < 90.0 else PIDGains(9.5, 0.0, 5.0)
            if T_k < 100.0:
                return PIDGains(12.0, 0.0, 4.0)
            if T_sp > 200.0:
                return PIDGains(14.0, 0.0, 5.0)
            return PIDGains(11.0, 0.0, 5.0)

        if zone == ControlZone.BRAKING:
            if low_temp:
                return PIDGains(3.5, 0.0, 22.0)
            if T_sp > 200.0:
                return PIDGains(4.5, 0.0, 38.0)
            return PIDGains(4.0, 0.0, 30.0)

        # ZONE_TRACKING: Full PID with conditional-integration anti-windup
        if low_temp:
            return PIDGains(6.5, 0.090, 14.0)
        if T_sp > 200.0:
            return PIDGains(9.0, 0.140, 18.0)
        return PIDGains(7.8, 0.115, 16.0)

    @staticmethod
    def compute_tpc_on_time_ms(
        output_pct: float,
        t_cycle_ms: int = T_CYCLE_MS_DEFAULT,
        half_cycle_ms: int = HALF_CYCLE_MS_DEFAULT,
    ) -> int:
        if output_pct <= 0.0 or t_cycle_ms <= 0:
            return 0
        if output_pct >= 100.0:
            return int(t_cycle_ms)
        raw_ms = (float(t_cycle_ms) * output_pct) / 100.0
        if half_cycle_ms > 0:
            half_cycles = math.floor((raw_ms / float(half_cycle_ms)) + 0.5)
            raw_ms = half_cycles * float(half_cycle_ms)
        return int(_clamp(raw_ms, 0.0, float(t_cycle_ms)))

    @staticmethod
    def check_lyapunov_stability(
        plant: PlantModel,
        gains: PIDGains,
    ) -> LyapunovResult:
        denom = 1.0 + plant.beta * gains.Kd
        if plant.beta <= 0.0 or plant.alpha < 0.0 or denom <= 0.0:
            return LyapunovResult(denom, 0.0, 0.0, 0.0, 0.0, 0.0, False, False)

        A = (plant.alpha + plant.beta * gains.Kp) / denom
        C = (plant.beta * gains.Ki) / denom

        if gains.Ki > 0.0:
            omega_n = math.sqrt(C) if C > 0.0 else 0.0
            zeta = A / (2.0 * omega_n) if omega_n > 0.0 else 0.0
            margin = (A * A) - (4.0 * C)
            thm1 = gains.Kp > 0.0 and gains.Ki > 0.0 and A > 0.0 and C > 0.0
            overdamped = margin >= 0.0
        else:
            omega_n = 0.0
            zeta = float("inf")
            margin = A * A
            thm1 = gains.Kp > 0.0 and A > 0.0
            overdamped = True

        return LyapunovResult(denom, A, C, omega_n, zeta, margin, thm1, overdamped)

    @staticmethod
    def identify_plant_from_step(
        L_s: float,
        T_s: float,
        dT_ss: float,
        du: float,
        o_max_pct: float = 100.0,
    ) -> PlantModel:
        valid = L_s > 0.0 and T_s > 0.0 and dT_ss > 0.0 and du > 0.0 and o_max_pct > 0.0
        if not valid:
            return PlantModel(max(L_s, 0.1), max(T_s, 0.1), 0.0, 0.0, 0.0, False)
        K_pl = dT_ss / du
        alpha = 1.0 / T_s
        beta = (alpha * K_pl) / o_max_pct
        return PlantModel(L_s, T_s, K_pl, alpha, beta, True)

    @staticmethod
    def compute_ziegler_nichols_gains(
        plant: PlantModel,
        o_max_pct: float = 100.0,
    ) -> PIDGains:
        if not plant.valid or plant.L_s <= 0.0 or plant.K_pl <= 0.0 or o_max_pct <= 0.0:
            return PIDGains(0.0, 0.0, 0.0)
        k_proc = plant.K_pl / o_max_pct
        kp = (1.2 * plant.T_s) / (k_proc * plant.L_s)
        ki = kp / (2.0 * plant.L_s)
        kd = 0.5 * plant.L_s * kp
        return PIDGains(kp, ki, kd)

    def step(
        self,
        T_k: float,
        T_sp: float,
        dt_s: float = 1.0,
        allow_heating: bool = True,
        fault_active: bool = False,
        mode_id: int = 1,
        t_cycle_ms: int = T_CYCLE_MS_DEFAULT,
        half_cycle_ms: int = HALF_CYCLE_MS_DEFAULT,
    ) -> ZonePIDStep:
        if dt_s <= 0.0:
            dt_s = 1.0
        if not self._has_last_temp:
            self._last_temp_c = float(T_k)
            self._has_last_temp = True

        e_k = T_sp - T_k
        delta_k = -(T_k - self._last_temp_c) / dt_s
        dTdt = -delta_k
        self._last_temp_c = float(T_k)

        next_zone = self.classify_zone(e_k, dTdt, allow_heating, fault_active)
        zone_changed = next_zone != self.current_zone
        integral_reset = False

        if zone_changed:
            # Layer 2: Zero integral state on zone transition
            self.eta = 0.0
            self.current_zone = next_zone
            self.zone_transitions += 1
            integral_reset = True

        gains = self.get_zone_gains(self.current_zone, mode_id, T_k, T_sp)

        if self.current_zone in (ControlZone.FAULT, ControlZone.COOLING):
            self.eta = 0.0
            return ZonePIDStep(
                e_k=e_k,
                eta=0.0,
                delta_k=delta_k,
                zone=self.current_zone,
                zone_changed=zone_changed,
                integral_reset=integral_reset,
                gains=gains,
                O_raw=0.0,
                O_clamped=0.0,
                t_on_ms=0,
                windup_active=False,
                saturated=False,
                lyapunov=self.check_lyapunov_stability(self.plant, gains),
            )

        p_term = gains.Kp * e_k
        d_term = gains.Kd * delta_k
        windup_active = False

        if gains.Ki <= 0.0:
            # Layer 1: Integration separation outside TRACKING
            self.eta = 0.0
        else:
            # Layer 3: Conditional integration + clamping anti-windup
            eta_max = self.cfg.o_max_pct / gains.Ki
            eta_cand = self.eta + (e_k * dt_s)
            o_cand = p_term + (gains.Ki * eta_cand) + d_term

            upper_windup = (o_cand > self.cfg.o_max_pct) and (e_k > 0.0)
            lower_windup = (o_cand < 0.0) and (e_k < 0.0)

            if upper_windup or lower_windup:
                self.eta = _clamp(self.eta, -eta_max, eta_max)
                windup_active = True
            elif abs(eta_cand) > eta_max:
                self.eta = _clamp(eta_cand, -eta_max, eta_max)
                windup_active = True
            else:
                self.eta = eta_cand

        o_raw = p_term + (gains.Ki * self.eta) + d_term
        o_clamped = _clamp(o_raw, 0.0, self.cfg.o_max_pct)
        saturated = abs(o_raw - o_clamped) > 1e-6

        return ZonePIDStep(
            e_k=e_k,
            eta=self.eta,
            delta_k=delta_k,
            zone=self.current_zone,
            zone_changed=zone_changed,
            integral_reset=integral_reset,
            gains=gains,
            O_raw=o_raw,
            O_clamped=o_clamped,
            t_on_ms=self.compute_tpc_on_time_ms(o_clamped, t_cycle_ms, half_cycle_ms),
            windup_active=windup_active,
            saturated=saturated,
            lyapunov=self.check_lyapunov_stability(self.plant, gains),
        )


class StepTestIdentifier:
    """Online 5-sample sliding tangent-at-inflection open-loop plant identifier."""

    SLOPE_WIN = 5

    def __init__(self) -> None:
        self.active = False
        self.T0 = 25.0
        self.latest_temp = 25.0
        self.duty_pct = 50.0
        self.o_max_pct = 100.0
        self._samples: List[Tuple[float, float]] = []
        self.max_slope = 0.0
        self.t_infl = 0.0
        self.T_infl = 25.0

    def start(self, initial_temp_c: float, duty_pct: float, o_max_pct: float = 100.0) -> None:
        self.active = True
        self.T0 = float(initial_temp_c)
        self.latest_temp = float(initial_temp_c)
        self.duty_pct = float(duty_pct)
        self.o_max_pct = float(o_max_pct)
        self._samples = []
        self.max_slope = 0.0
        self.t_infl = 0.0
        self.T_infl = float(initial_temp_c)
        self.add_sample(0.0, initial_temp_c)

    def add_sample(self, elapsed_s: float, temp_c: float) -> None:
        if not self.active:
            return
        self.latest_temp = float(temp_c)
        self._samples.append((float(elapsed_s), float(temp_c)))
        if len(self._samples) >= self.SLOPE_WIN:
            t_old, temp_old = self._samples[-self.SLOPE_WIN]
            dt = elapsed_s - t_old
            if dt > 0.5:
                slope = (temp_c - temp_old) / dt
                if slope > self.max_slope:
                    self.max_slope = slope
                    self.t_infl = 0.5 * (elapsed_s + t_old)
                    self.T_infl = 0.5 * (temp_c + temp_old)

    def finish_and_identify(self, fallback_steady_rise_c: float = -1.0) -> PlantModel:
        du = self.duty_pct / self.o_max_pct
        dT_ss = (
            fallback_steady_rise_c
            if fallback_steady_rise_c > 0.0
            else (self.latest_temp - self.T0)
        )
        if self.max_slope <= 1e-4 or dT_ss <= 1.0 or du <= 0.0:
            return PlantModel(0.0, 0.0, 0.0, 0.0, 0.0, False)

        L = max(1.0, self.t_infl - ((self.T_infl - self.T0) / self.max_slope))
        T = max(5.0, dT_ss / self.max_slope)
        return ZonePIDController.identify_plant_from_step(
            L_s=L, T_s=T, dT_ss=dT_ss, du=du, o_max_pct=self.o_max_pct
        )
