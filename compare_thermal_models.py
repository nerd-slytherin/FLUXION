"""Compare Naive Fixed PID vs FLUXION Zone-Scheduled Anti-Windup PID (replaces XGBoost)."""

from __future__ import annotations

from thermal.compare_models import run_comparison

if __name__ == "__main__":
    run_comparison(save_plot=False)
