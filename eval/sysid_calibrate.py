"""Least-squares physical system identification tools for LEAP_ROS."""
from __future__ import annotations

import argparse
import csv
import json
import math
from typing import Any, Dict, Optional, Sequence, Tuple

import numpy as np


def calibrate_wheel_radius(
    tick_deltas_left: Sequence[float],
    tick_deltas_right: Sequence[float],
    ruler_distances_m: Sequence[float],
    pulses_per_rev: float = 4680.0,
) -> Dict[str, float]:
    """Fit effective wheel radius r (m) from straight-line encoder ticks vs ruler distances."""
    dl = np.asarray(tick_deltas_left, dtype=np.float64)
    dr = np.asarray(tick_deltas_right, dtype=np.float64)
    dist = np.asarray(ruler_distances_m, dtype=np.float64)
    if dl.size == 0 or dl.size != dr.size or dl.size != dist.size:
        raise ValueError("Mismatched or empty calibration arrays")

    # d = r * (2*pi / pulses_per_rev) * 0.5*(dl + dr) = r * theta_wheel
    theta_wheel = (2.0 * math.pi / pulses_per_rev) * 0.5 * (dl + dr)
    denom = float(np.dot(theta_wheel, theta_wheel))
    if denom <= 1e-12:
        raise ValueError("Zero encoder rotation in wheel radius calibration")
    r_est = float(np.dot(theta_wheel, dist) / denom)
    residual = dist - r_est * theta_wheel
    return {
        "wheel_radius_m": r_est,
        "wheel_diameter_mm": 2000.0 * r_est,
        "rmse_m": float(np.sqrt(np.mean(residual ** 2))),
    }


def calibrate_track_width(
    tick_deltas_left: Sequence[float],
    tick_deltas_right: Sequence[float],
    imu_dyaw_rad: Sequence[float],
    wheel_radius_m: float,
    pulses_per_rev: float = 4680.0,
) -> Dict[str, float]:
    """Fit effective track width L_eff (m) from differential ticks vs IMU yaw integration."""
    dl = np.asarray(tick_deltas_left, dtype=np.float64)
    dr = np.asarray(tick_deltas_right, dtype=np.float64)
    dyaw = np.asarray(imu_dyaw_rad, dtype=np.float64)
    if dl.size == 0 or dl.size != dr.size or dl.size != dyaw.size:
        raise ValueError("Mismatched or empty track-width calibration arrays")

    m_per_tick = (2.0 * math.pi * wheel_radius_m) / pulses_per_rev
    ds_diff = (dr - dl) * m_per_tick  # dyaw * L_eff = ds_diff
    denom = float(np.dot(dyaw, dyaw))
    if denom <= 1e-12:
        raise ValueError("Zero IMU yaw excitation in track-width calibration")
    l_eff = float(np.dot(dyaw, ds_diff) / denom)
    residual = dyaw - (ds_diff / max(l_eff, 1e-9))
    return {
        "track_width_m": l_eff,
        "track_width_mm": 1000.0 * l_eff,
        "yaw_rmse_rad": float(np.sqrt(np.mean(residual ** 2))),
    }


def calibrate_deadband_ff(
    pwm_cmds: Sequence[float],
    measured_rpm: Sequence[float],
    min_active_rpm: float = 5.0,
) -> Dict[str, float]:
    """Fit PWM = sign(rpm)*deadband + slope*rpm over active linear region."""
    pwm = np.asarray(pwm_cmds, dtype=np.float64)
    rpm = np.asarray(measured_rpm, dtype=np.float64)
    mask = np.isfinite(pwm) & np.isfinite(rpm) & (np.abs(rpm) >= min_active_rpm)
    if np.count_nonzero(mask) < 3:
        raise ValueError("Need at least 3 active samples for deadband/FF fit")

    p_act = pwm[mask]
    r_act = rpm[mask]
    A = np.column_stack((np.sign(r_act), r_act))
    theta, _, _, _ = np.linalg.lstsq(A, p_act, rcond=None)
    pred = A @ theta
    ss_res = float(np.sum((p_act - pred) ** 2))
    ss_tot = float(np.sum((p_act - np.mean(p_act)) ** 2))
    r2 = 1.0 - (ss_res / ss_tot) if ss_tot > 1e-12 else 1.0
    return {
        "deadband_pwm": float(theta[0]),
        "ff_pwm_per_rpm": float(theta[1]),
        "r2": float(r2),
        "rmse_pwm": float(np.sqrt(np.mean((p_act - pred) ** 2))),
    }


def _simulate_first_order_delay(
    t: np.ndarray, u: np.ndarray, tau_s: float, delay_s: float
) -> np.ndarray:
    y = np.zeros_like(t)
    if t.size < 2:
        return y
    u_del = np.interp(t - delay_s, t, u, left=u[0], right=u[-1])
    y[0] = u_del[0] * 0.0
    for k in range(1, t.size):
        dt = max(1e-4, float(t[k] - t[k - 1]))
        alpha = 1.0 - math.exp(-dt / max(tau_s, 1e-4))
        y[k] = y[k - 1] + alpha * (u_del[k] - y[k - 1])
    return y


def calibrate_lag_and_delay(
    t_s: Sequence[float],
    u_cmd: Sequence[float],
    y_meas: Sequence[float],
    delay_candidates_s: Optional[Sequence[float]] = None,
    tau_candidates_s: Optional[Sequence[float]] = None,
) -> Dict[str, float]:
    """Grid + local refinement fit for pure delay T_d and first-order lag tau."""
    t = np.asarray(t_s, dtype=np.float64)
    u = np.asarray(u_cmd, dtype=np.float64)
    y = np.asarray(y_meas, dtype=np.float64)
    if t.size < 10 or t.size != u.size or t.size != y.size:
        raise ValueError("Invalid time-series length for lag/delay identification")

    if delay_candidates_s is None:
        delay_candidates_s = np.linspace(0.0, 0.20, 41)
    if tau_candidates_s is None:
        tau_candidates_s = np.linspace(0.01, 0.30, 59)

    best_rmse = float("inf")
    best_delay = 0.0
    best_tau = 0.05
    for d in delay_candidates_s:
        for tau in tau_candidates_s:
            y_sim = _simulate_first_order_delay(t, u, float(tau), float(d))
            rmse = float(np.sqrt(np.mean((y - y_sim) ** 2)))
            if rmse < best_rmse:
                best_rmse = rmse
                best_delay = float(d)
                best_tau = float(tau)
    return {"delay_s": best_delay, "tau_s": best_tau, "rmse": best_rmse}


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = argparse.ArgumentParser(description="System identification CLI for LEAP_ROS.")
    sub = parser.add_subparsers(dest="mode", required=True)

    p_step = sub.add_parser("lag-delay", help="Fit tau and delay from CSV columns t,u,y")
    p_step.add_argument("--csv", required=True)
    args = parser.parse_args(argv)

    if args.mode == "lag-delay":
        t_vals, u_vals, y_vals = [], [], []
        with open(args.csv, "r", encoding="utf-8") as f:
            reader = csv.DictReader(f)
            for row in reader:
                t_vals.append(float(row["t"]))
                u_vals.append(float(row["u"]))
                y_vals.append(float(row["y"]))
        print(json.dumps(calibrate_lag_and_delay(t_vals, u_vals, y_vals), indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
