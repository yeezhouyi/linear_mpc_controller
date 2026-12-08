#!/usr/bin/env python3
"""Evaluate Group 5 real-car C++ OSQP dynamic corridor box-bypass bag with 2D LiDAR ICP."""

import argparse
import json
import math
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle, Circle
import numpy as np


def point_to_bbox_dist(px: float, py: float, bbox) -> float:
    x0, x1, y0, y1 = bbox[0], bbox[1], bbox[2], bbox[3]
    dx = max(x0 - px, 0.0, px - x1)
    dy = max(y0 - py, 0.0, py - y1)
    return math.hypot(dx, dy)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--runner-json", required=True)
    ap.add_argument("--icp-json", required=True)
    ap.add_argument("--out-json", required=True)
    ap.add_argument("--out-fig", required=True)
    ap.add_argument("--robot-radius", type=float, default=0.11)
    args = ap.parse_args()

    run_d = json.loads(Path(args.runner_json).read_text())
    icp_d = json.loads(Path(args.icp_json).read_text())

    traj_icp = np.asarray(icp_d.get("trajectory_base_xyyaw", []), dtype=float)
    if traj_icp.ndim != 2 or traj_icp.shape[0] < 2:
        raise RuntimeError("ICP JSON missing trajectory_base_xyyaw")

    L = float(run_d["length_m"])
    bbox = run_d.get("detected_obstacle_body_bbox") or [0.70, 0.90, -0.10, 0.10, 0]

    dists_center = [point_to_bbox_dist(float(r[0]), float(r[1]), bbox) for r in traj_icp]
    min_center_m = min(dists_center)
    min_edge_mm = (min_center_m - args.robot_radius) * 1000.0
    max_lat_mm = float(np.max(np.abs(traj_icp[:, 1]))) * 1000.0
    end_x, end_y, end_yaw_rad = float(traj_icp[-1, 0]), float(traj_icp[-1, 1]), float(traj_icp[-1, 2])
    icp_end_err_mm = math.hypot(end_x - L, end_y - 0.0) * 1000.0
    icp_yaw_err_deg = abs(math.degrees((end_yaw_rad + math.pi) % (2 * math.pi) - math.pi))

    summary = {
        "status": run_d["status"],
        "elapsed_s": run_d["elapsed_s"],
        "length_m": L,
        "obstacle_bbox_body_m": bbox[:4],
        "obstacle_lidar_pts": bbox[4] if len(bbox) > 4 else 0,
        "icp_scans": icp_d.get("total_scans", len(traj_icp)),
        "icp_rejected": icp_d.get("rejected_pairs", 0),
        "icp_end_xy_deg": [round(end_x, 4), round(end_y, 4), round(math.degrees(end_yaw_rad), 3)],
        "icp_end_err_mm": round(icp_end_err_mm, 2),
        "icp_yaw_err_deg": round(icp_yaw_err_deg, 3),
        "icp_max_lateral_detour_mm": round(max_lat_mm, 2),
        "icp_min_chassis_to_box_clearance_mm": round(min_edge_mm, 2),
        "ekf_end_err_mm": run_d["ekf_endpoint_err_mm"],
        "ekf_yaw_err_deg": run_d["ekf_yaw_err_deg"],
    }
    Path(args.out_json).write_text(json.dumps(summary, indent=2))
    print(json.dumps(summary, indent=2))

    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(9.5, 6.8), dpi=180, gridspec_kw={"height_ratios": [1.5, 1.0]})
    ax1.plot([0.0, L], [0.0, 0.0], "k--", lw=1.4, label="Nominal Global Straight Reference (No Replan)")
    rect = Rectangle((bbox[0], bbox[2]), max(0.04, bbox[1] - bbox[0]), max(0.04, bbox[3] - bbox[2]),
                     facecolor="#d9534f", alpha=0.75, edgecolor="#8b0000", lw=1.5, label="On-Path Obstacle Box (LiDAR)")
    ax1.add_patch(rect)
    inf_rect = Rectangle((bbox[0] - args.robot_radius, bbox[2] - args.robot_radius),
                         max(0.04, bbox[1] - bbox[0]) + 2 * args.robot_radius,
                         max(0.04, bbox[3] - bbox[2]) + 2 * args.robot_radius,
                         facecolor="none", edgecolor="#d9534f", ls=":", lw=1.2, label="Inscribed Collision Boundary (r=0.11m)")
    ax1.add_patch(inf_rect)

    ax1.plot(traj_icp[:, 0], traj_icp[:, 1], color="#0066cc", lw=2.3, label="2D LiDAR ICP Ground-Truth Trajectory")
    min_idx = int(np.argmin(dists_center))
    footprint = Circle((traj_icp[min_idx, 0], traj_icp[min_idx, 1]), args.robot_radius,
                       facecolor="#0066cc", alpha=0.15, edgecolor="#0066cc", ls="-.")
    ax1.add_patch(footprint)
    ax1.scatter([0.0, L], [0.0, 0.0], c=["#2ca02c", "#ff7f0e"], s=55, zorder=5)
    ax1.set_aspect("equal", adjustable="box")
    ax1.set_xlim(-0.15, L + 0.20)
    ax1.set_ylim(-0.55, 0.55)
    ax1.set_xlabel("Longitudinal X in Start Body Frame (m)")
    ax1.set_ylabel("Lateral Y (m)")
    ax1.set_title(
        f"Group 5 Real-Car C++17 OSQP Soft-Corridor Local Obstacle Avoidance\n"
        f"Min Chassis Clearance = {min_edge_mm:.1f} mm | ICP Endpoint Err = {icp_end_err_mm:.1f} mm / {icp_yaw_err_deg:.2f} deg"
    )
    ax1.grid(True, alpha=0.3)
    ax1.legend(loc="upper right", fontsize=8.5)

    clearances_mm = (np.asarray(dists_center) - args.robot_radius) * 1000.0
    ax2.plot(traj_icp[:, 0], clearances_mm, color="#2b8cbe", lw=2.0, label="Chassis-Edge to Obstacle Clearance (mm)")
    ax2.axhline(0.0, color="#d9534f", ls="--", lw=1.3, label="Collision Threshold (0 mm)")
    ax2.set_xlim(-0.05, L + 0.10)
    ax2.set_xlabel("Longitudinal Progress X (m)")
    ax2.set_ylabel("Clearance (mm)")
    ax2.grid(True, alpha=0.3)
    ax2.legend(loc="upper right", fontsize=8.5)

    fig.tight_layout()
    fig.savefig(args.out_fig)
    plt.close(fig)


if __name__ == "__main__":
    main()
