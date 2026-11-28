"""
Deterministic lumped-parameter thermal geometry calculations for FLUXION.
"""

from thermal.zone_pid import PlantModel, ZonePIDController


def calculate_pcb_thermal_tau(
    board_area: float,
    thickness: float,
    copper_factor: float,
    component_density_pct: float = 0.0,
) -> float:
    """
    Calculate effective PCB thermal time constant (seconds) from physical board geometry
    and optional deterministic copper/component coverage percentage.
    """
    base_tau = 35.0 + 0.25 * board_area + 18.0 * thickness + 12.0 * copper_factor
    density_adjustment = 0.15 * max(0.0, min(100.0, component_density_pct))
    return float(base_tau + density_adjustment)


def default_plant_model(oven_tau: float = 140.0, k_pl: float = 320.0) -> PlantModel:
    """Build lumped thermal plant model dT/dt = -alpha*(T - T_amb) + beta*O."""
    return ZonePIDController.identify_plant_from_step(
        L_s=10.0,
        T_s=float(oven_tau),
        dT_ss=float(k_pl) * 0.50,
        du=0.50,
        o_max_pct=100.0,
    )
