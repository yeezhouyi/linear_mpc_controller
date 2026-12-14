"""Offline tests for 2D Point-to-Line ICP and system identification tools."""
from __future__ import annotations

import math
import pathlib
import sys

import numpy as np

EVAL_DIR = pathlib.Path(__file__).resolve().parent
if str(EVAL_DIR) not in sys.path:
    sys.path.insert(0, str(EVAL_DIR))

from lidar_icp_eval import evaluate_scan_sequence, point_to_line_icp, scan_to_points
from sysid_calibrate import (
    _simulate_first_order_delay,
    calibrate_deadband_ff,
    calibrate_lag_and_delay,
    calibrate_track_width,
    calibrate_wheel_radius,
)


def _sample_room_scan(pose_x: float, pose_y: float, pose_yaw: float, noise_std: float = 0.0, rng=None) -> np.ndarray:
    """Ray-cast an asymmetric L-shaped room [0, 3.0] x [0, 2.5] with a corner pillar."""
    segments = [
        ((0.0, 0.0), (3.0, 0.0)),
        ((3.0, 0.0), (3.0, 2.5)),
        ((3.0, 2.5), (0.0, 2.5)),
        ((0.0, 2.5), (0.0, 0.0)),
        ((1.8, 0.0), (1.8, 0.8)),  # interior corner feature
        ((1.8, 0.8), (2.3, 0.8)),
    ]
    angles = np.linspace(0.0, 2.0 * math.pi, 360, endpoint=False)
    ranges = np.full(360, 0.0, dtype=np.float64)
    ox, oy = pose_x, pose_y

    for i, a_local in enumerate(angles):
        a = pose_yaw + a_local
        dx, dy = math.cos(a), math.sin(a)
        best_t = 12.0
        for (x1, y1), (x2, y2) in segments:
            sx, sy = x2 - x1, y2 - y1
            denom = dx * sy - dy * sx
            if abs(denom) < 1e-9:
                continue
            qpx, qpy = x1 - ox, y1 - oy
            t = (qpx * sy - qpy * sx) / denom
            u = (qpx * dy - qpy * dx) / denom
            if t > 0.05 and 0.0 <= u <= 1.0 and t < best_t:
                best_t = t
        if best_t < 12.0:
            if noise_std > 0.0 and rng is not None:
                best_t += float(rng.normal(0.0, noise_std))
            ranges[i] = max(0.05, best_t)
    return scan_to_points(ranges, 0.0, 2.0 * math.pi / 360.0)


def test_icp_multi_wall_se2_recovery():
    rng = np.random.default_rng(42)
    ref = _sample_room_scan(1.0, 1.2, 0.1, noise_std=0.002, rng=rng)
    # True robot displacement in ref frame: dx=0.08 m, dy=-0.04 m, dyaw=0.09 rad
    true_pose = (0.08, -0.04, 0.09)
    c, s = math.cos(0.1), math.sin(0.1)
    wx = 1.0 + c * true_pose[0] - s * true_pose[1]
    wy = 1.2 + s * true_pose[0] + c * true_pose[1]
    wyaw = 0.1 + true_pose[2]
    src = _sample_room_scan(wx, wy, wyaw, noise_std=0.002, rng=rng)

    res = point_to_line_icp(src, ref, init_pose=(0.05, -0.02, 0.05))
    assert res.accepted, f"ICP failed: {res.reason}"
    pos_err_mm = 1000.0 * math.hypot(res.pose[0] - true_pose[0], res.pose[1] - true_pose[1])
    yaw_err_deg = abs(res.pose[2] - true_pose[2]) * 180.0 / math.pi
    assert pos_err_mm < 2.0
    assert yaw_err_deg < 0.1


def test_icp_degenerate_single_wall_rejected():
    # Pure single straight wall -> unobservable along-wall translation -> rejected!
    xs = np.linspace(-1.5, 1.5, 180)
    ref = np.column_stack((xs, np.full_like(xs, 1.2)))
    src = np.column_stack((xs, np.full_like(xs, 1.18)))
    res = point_to_line_icp(src, ref)
    assert not res.accepted
    assert res.reason == "ILL_CONDITIONED_GEOMETRY"


def test_icp_static_envelope_sequence():
    rng = np.random.default_rng(7)
    scans = [_sample_room_scan(1.0, 1.2, 0.0, noise_std=0.002, rng=rng) for _ in range(8)]
    rep = evaluate_scan_sequence(scans)
    assert rep["accepted_steps"] == 7
    assert rep["rejected_steps"] == 0
    assert rep["envelope_vs_first"]["abs_dx_m"]["max"] < 0.004
    assert rep["envelope_vs_first"]["abs_dy_m"]["max"] < 0.004
    assert rep["envelope_vs_first"]["abs_dyaw_rad"]["max"] < 0.005


def test_sysid_parameter_recovery():
    r_true = 0.0332
    l_true = 0.1385
    ppr = 4680.0
    m_per_tick = 2.0 * math.pi * r_true / ppr

    # 1) Wheel radius recovery
    dl = np.array([10000.0, 15000.0, 22000.0, 27000.0])
    dr = np.array([10020.0, 14990.0, 22010.0, 26990.0])
    dists = 0.5 * (dl + dr) * m_per_tick + np.array([0.001, -0.001, 0.0015, -0.001])
    r_fit = calibrate_wheel_radius(dl, dr, dists, pulses_per_rev=ppr)
    assert abs(r_fit["wheel_radius_m"] - r_true) / r_true < 0.01

    # 2) Effective track width recovery
    dyaw = np.array([3.14, -3.14, 6.28, -6.28])
    ds_diff = dyaw * l_true
    d_ticks = ds_diff / m_per_tick
    dl_t = -0.5 * d_ticks
    dr_t = 0.5 * d_ticks
    l_fit = calibrate_track_width(dl_t, dr_t, dyaw, r_fit["wheel_radius_m"], pulses_per_rev=ppr)
    assert abs(l_fit["track_width_m"] - l_true) / l_true < 0.01

    # 3) Deadband + FF slope recovery
    rpm = np.array([-80.0, -40.0, -15.0, 15.0, 40.0, 80.0])
    db_true, slope_true = 132.0, 0.85
    pwm = np.sign(rpm) * db_true + slope_true * rpm
    db_fit = calibrate_deadband_ff(pwm, rpm)
    assert abs(db_fit["deadband_pwm"] - db_true) / db_true < 0.01
    assert abs(db_fit["ff_pwm_per_rpm"] - slope_true) / slope_true < 0.01

    # 4) Lag + delay recovery
    t = np.arange(0.0, 2.0, 0.01)
    u = np.where(t >= 0.3, 0.2, 0.0)
    y = _simulate_first_order_delay(t, u, tau_s=0.085, delay_s=0.055)
    ld_fit = calibrate_lag_and_delay(t, u, y)
    assert abs(ld_fit["delay_s"] - 0.055) <= 0.01
    assert abs(ld_fit["tau_s"] - 0.085) <= 0.01


def test_summarize_g5_batch_single_and_multi(tmp_path):
    g5_dir = EVAL_DIR / "realcar_v2" / "scripts"
    if str(g5_dir) not in sys.path:
        sys.path.insert(0, str(g5_dir))

    from summarize_g5_batch import (
        format_markdown_table,
        load_eval_records,
        resolve_input_files,
        summarize_records,
    )

    sample1 = {
        "status": "SUCCEEDED",
        "elapsed_s": 15.0,
        "icp_end_err_mm": 40.0,
        "icp_yaw_err_deg": 2.0,
        "icp_max_lateral_detour_mm": 280.0,
        "icp_min_chassis_to_box_clearance_mm": 75.0,
    }
    sample2 = {
        "status": "FAILED",
        "elapsed_s": 16.0,
        "icp_end_err_mm": 50.0,
        "icp_yaw_err_deg": 1.0,
        "icp_max_lateral_detour_mm": 310.0,
        "icp_min_chassis_to_box_clearance_mm": 0.0,
    }

    p1 = tmp_path / "run_1_eval.json"
    p2 = tmp_path / "run_2_eval.json"
    import json
    p1.write_text(json.dumps(sample1), encoding="utf-8")
    p2.write_text(json.dumps(sample2), encoding="utf-8")

    # n = 1 compatibility (std must be 0.0, no division by zero)
    s1 = summarize_records(load_eval_records([p1]))
    assert s1["count"] == 1
    assert s1["succeeded_count"] == 1
    assert s1["zero_collision_count"] == 1
    assert s1["metrics"]["icp_end_err_mm"]["mean"] == 40.0
    assert s1["metrics"]["icp_end_err_mm"]["std"] == 0.0

    # n = 2 with ddof=1 sample std, min/max worst-case rules, and glob resolution
    paths = resolve_input_files([str(tmp_path / "run_*_eval.json")])
    assert len(paths) == 2
    s2 = summarize_records(load_eval_records(paths))
    assert s2["count"] == 2
    assert s2["succeeded_count"] == 1
    assert s2["zero_collision_count"] == 1
    clr = s2["metrics"]["icp_min_chassis_to_box_clearance_mm"]
    assert math.isclose(clr["mean"], 37.5)
    assert math.isclose(clr["std"], math.sqrt((75.0 - 37.5) ** 2 + (0.0 - 37.5) ** 2))
    assert clr["worst"] == 0.0 and clr["worst_file"] == "run_2_eval.json"

    end_err = s2["metrics"]["icp_end_err_mm"]
    assert math.isclose(end_err["mean"], 45.0)
    assert math.isclose(end_err["std"], math.sqrt(50.0))
    assert end_err["worst"] == 50.0 and end_err["worst_file"] == "run_2_eval.json"

    yaw = s2["metrics"]["icp_yaw_err_deg"]
    assert yaw["worst"] == 2.0 and yaw["worst_file"] == "run_1_eval.json"

    md = format_markdown_table(s2)
    assert "`n = 2`" in md
    assert "最小车体净距（mm）" in md
