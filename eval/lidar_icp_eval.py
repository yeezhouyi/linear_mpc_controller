"""2D Point-to-Line ICP trajectory & static-envelope evaluator for LEAP_ROS."""
from __future__ import annotations

import argparse
from dataclasses import dataclass
import json
import math
from typing import Any, Dict, List, Optional, Sequence, Tuple

import numpy as np
from scipy.spatial import cKDTree


def wrap_angle(angle: float) -> float:
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def compose_se2(a: Tuple[float, float, float], b: Tuple[float, float, float]) -> Tuple[float, float, float]:
    c = math.cos(a[2])
    s = math.sin(a[2])
    return (
        a[0] + c * b[0] - s * b[1],
        a[1] + s * b[0] + c * b[1],
        wrap_angle(a[2] + b[2]),
    )


def scan_to_points(
    ranges: Sequence[float],
    angle_min: float,
    angle_increment: float,
    range_min: float = 0.05,
    range_max: float = 12.0,
) -> np.ndarray:
    """Convert a 2D LaserScan range array to (N, 2) finite Cartesian points."""
    r = np.asarray(ranges, dtype=np.float64)
    angles = angle_min + np.arange(r.size, dtype=np.float64) * angle_increment
    valid = np.isfinite(r) & (r > range_min) & (r < range_max)
    rv = r[valid]
    av = angles[valid]
    if rv.size == 0:
        return np.zeros((0, 2), dtype=np.float64)
    return np.column_stack((rv * np.cos(av), rv * np.sin(av)))


def estimate_normals(pts: np.ndarray, k: int = 6, max_neighbor_dist: float = 0.35) -> Tuple[np.ndarray, np.ndarray]:
    """Estimate 2D unit normals via local PCA on k nearest neighbors."""
    n = pts.shape[0]
    if n < 3:
        return np.zeros((n, 2), dtype=np.float64), np.zeros(n, dtype=bool)
    tree = cKDTree(pts)
    k_eff = min(k, n)
    dists, idxs = tree.query(pts, k=k_eff)
    normals = np.zeros((n, 2), dtype=np.float64)
    valid = np.zeros(n, dtype=bool)
    for i in range(n):
        mask = dists[i] <= max_neighbor_dist
        nb = pts[idxs[i][mask]]
        if nb.shape[0] < 3:
            continue
        centered = nb - nb.mean(axis=0)
        cov = (centered.T @ centered) / float(nb.shape[0])
        eigvals, eigvecs = np.linalg.eigh(cov)
        if eigvals[1] <= 1e-9:
            continue
        # Smallest eigenvector is the line normal.
        nv = eigvecs[:, 0]
        norm_len = np.linalg.norm(nv)
        if norm_len > 1e-9:
            normals[i] = nv / norm_len
            valid[i] = True
    return normals, valid


@dataclass
class IcpResult:
    accepted: bool
    reason: str
    pose: Tuple[float, float, float]
    iterations: int
    inlier_count: int
    inlier_ratio: float
    rmse_m: float
    median_err_m: float
    p95_err_m: float
    condition_number: float
    min_eig_ratio: float


def point_to_line_icp(
    src_pts: np.ndarray,
    ref_pts: np.ndarray,
    init_pose: Tuple[float, float, float] = (0.0, 0.0, 0.0),
    max_iter: int = 35,
    max_corr_dist: float = 0.25,
    trim_ratio: float = 0.85,
    huber_delta: float = 0.025,
    min_points: int = 60,
    min_inliers: int = 40,
    min_inlier_ratio: float = 0.35,
    max_cond: float = 2e4,
    min_eig_ratio: float = 5e-4,
    max_rmse_m: float = 0.03,
) -> IcpResult:
    """Estimate SE(2) transform mapping src_pts into ref_pts frame."""
    if src_pts.shape[0] < min_points or ref_pts.shape[0] < min_points:
        return IcpResult(
            False, "INSUFFICIENT_VALID_POINTS", init_pose, 0, 0, 0.0, 0.0, 0.0, 0.0, float("inf"), 0.0
        )

    ref_normals, valid_norm = estimate_normals(ref_pts)
    if np.count_nonzero(valid_norm) < min_inliers:
        return IcpResult(
            False, "INSUFFICIENT_REF_NORMALS", init_pose, 0, 0, 0.0, 0.0, 0.0, 0.0, float("inf"), 0.0
        )

    ref_valid_pts = ref_pts[valid_norm]
    ref_valid_n = ref_normals[valid_norm]
    tree = cKDTree(ref_valid_pts)

    x, y, yaw = float(init_pose[0]), float(init_pose[1]), wrap_angle(float(init_pose[2]))
    iters_done = 0
    last_cond = float("inf")
    last_eig_ratio = 0.0
    last_abs_res = np.array([0.0])
    last_inlier_count = 0

    for it in range(max_iter):
        iters_done = it + 1
        c, s = math.cos(yaw), math.sin(yaw)
        rot = np.array([[c, -s], [s, c]], dtype=np.float64)
        transformed = (src_pts @ rot.T) + np.array([x, y], dtype=np.float64)

        dists, nn_idx = tree.query(transformed)
        within = dists <= max_corr_dist
        if np.count_nonzero(within) < min_inliers:
            return IcpResult(
                False, "TOO_FEW_INLIERS", (x, y, yaw), iters_done,
                int(np.count_nonzero(within)), float(np.count_nonzero(within)) / src_pts.shape[0],
                0.0, 0.0, 0.0, float("inf"), 0.0,
            )

        p_w = transformed[within]
        q_w = ref_valid_pts[nn_idx[within]]
        n_w = ref_valid_n[nn_idx[within]]
        s_w = src_pts[within]

        # Point-to-line signed residual: r_i = n_i^T (R p_i + t - q_i)
        diff = p_w - q_w
        res = np.sum(n_w * diff, axis=1)
        abs_res = np.abs(res)

        # Trimmed selection
        keep_n = max(min_inliers, int(math.floor(trim_ratio * res.size)))
        keep_n = min(keep_n, res.size)
        order = np.argpartition(abs_res, keep_n - 1)[:keep_n]

        res_k = res[order]
        abs_k = abs_res[order]
        n_k = n_w[order]
        s_k = s_w[order]

        # Huber weights
        weights = np.where(abs_k <= huber_delta, 1.0, huber_delta / np.maximum(abs_k, 1e-12))

        # Jacobian of n^T (R(yaw) * s + t) wrt [dx, dy, dyaw]:
        # d(R s)/dyaw = [-s*sx - c*sy, c*sx - s*sy] = [-py_rot, px_rot]
        rot_s = s_k @ rot.T
        j_yaw = n_k[:, 0] * (-rot_s[:, 1]) + n_k[:, 1] * rot_s[:, 0]
        J = np.column_stack((n_k[:, 0], n_k[:, 1], j_yaw))

        JW = J * weights[:, None]
        H = JW.T @ J
        b = -(JW.T @ res_k)

        # Scale normalization for observability check (1 m vs 1 rad)
        eigs = np.linalg.eigvalsh(H)
        min_eig = float(eigs[0])
        max_eig = float(eigs[-1])
        last_eig_ratio = (min_eig / max_eig) if max_eig > 1e-12 else 0.0
        last_cond = (max_eig / min_eig) if min_eig > 1e-12 else float("inf")
        last_abs_res = abs_k
        last_inlier_count = int(keep_n)

        if min_eig <= 1e-9 or last_cond > max_cond or last_eig_ratio < min_eig_ratio:
            return IcpResult(
                False, "ILL_CONDITIONED_GEOMETRY", (x, y, yaw), iters_done,
                last_inlier_count, float(last_inlier_count) / src_pts.shape[0],
                float(np.sqrt(np.mean(res_k ** 2))), float(np.median(abs_k)),
                float(np.percentile(abs_k, 95)), last_cond, last_eig_ratio,
            )

        delta = np.linalg.solve(H + 1e-9 * np.eye(3), b)
        x += float(delta[0])
        y += float(delta[1])
        yaw = wrap_angle(yaw + float(delta[2]))

        if np.hypot(delta[0], delta[1]) < 1e-5 and abs(delta[2]) < 1e-5:
            break

    inlier_ratio = float(last_inlier_count) / float(src_pts.shape[0])
    rmse = float(np.sqrt(np.mean(last_abs_res ** 2)))
    med = float(np.median(last_abs_res))
    p95 = float(np.percentile(last_abs_res, 95))

    if inlier_ratio < min_inlier_ratio:
        return IcpResult(
            False, "LOW_INLIER_RATIO", (x, y, yaw), iters_done,
            last_inlier_count, inlier_ratio, rmse, med, p95, last_cond, last_eig_ratio,
        )
    if rmse > max_rmse_m:
        return IcpResult(
            False, "HIGH_RESIDUAL", (x, y, yaw), iters_done,
            last_inlier_count, inlier_ratio, rmse, med, p95, last_cond, last_eig_ratio,
        )
    return IcpResult(
        True, "OK", (x, y, yaw), iters_done,
        last_inlier_count, inlier_ratio, rmse, med, p95, last_cond, last_eig_ratio,
    )


def evaluate_scan_sequence(
    scans: Sequence[np.ndarray],
    max_step_init: Tuple[float, float, float] = (0.0, 0.0, 0.0),
    ref_trim_ratio: float = 0.65,
) -> Dict[str, Any]:
    """Evaluate a sequence of (N_i, 2) scans sequentially and vs first scan."""
    if len(scans) < 2:
        raise ValueError("Need at least 2 scans")

    ref0 = scans[0]
    seq_pose = (0.0, 0.0, 0.0)
    prev_pts = ref0
    prev_step = max_step_init
    rows: List[Dict[str, Any]] = []
    accepted_count = 0
    rejected_count = 0

    for idx in range(1, len(scans)):
        cur = scans[idx]
        step_res = point_to_line_icp(cur, prev_pts, init_pose=prev_step)
        if step_res.accepted:
            seq_pose = compose_se2(seq_pose, step_res.pose)
            prev_step = step_res.pose
            accepted_count += 1
        else:
            rejected_count += 1
        ref_res = point_to_line_icp(cur, ref0, init_pose=seq_pose, trim_ratio=ref_trim_ratio)
        rows.append({
            "index": idx,
            "step_accepted": step_res.accepted,
            "step_reason": step_res.reason,
            "step_pose": list(step_res.pose),
            "seq_pose": list(seq_pose),
            "ref_accepted": ref_res.accepted,
            "ref_pose": list(ref_res.pose),
            "rmse_m": step_res.rmse_m,
            "condition_number": step_res.condition_number,
        })
        prev_pts = cur

    dx_vals = np.array([abs(r["ref_pose"][0]) for r in rows if r["ref_accepted"]], dtype=np.float64)
    dy_vals = np.array([abs(r["ref_pose"][1]) for r in rows if r["ref_accepted"]], dtype=np.float64)
    dyaw_vals = np.array([abs(r["ref_pose"][2]) for r in rows if r["ref_accepted"]], dtype=np.float64)

    def stats(arr: np.ndarray) -> Dict[str, float]:
        if arr.size == 0:
            return {"mean": 0.0, "p95": 0.0, "max": 0.0}
        return {
            "mean": float(np.mean(arr)),
            "p95": float(np.percentile(arr, 95)),
            "max": float(np.max(arr)),
        }

    return {
        "scan_count": len(scans),
        "accepted_steps": accepted_count,
        "rejected_steps": rejected_count,
        "final_seq_pose": list(seq_pose),
        "final_ref_pose": rows[-1]["ref_pose"],
        "envelope_vs_first": {
            "abs_dx_m": stats(dx_vals),
            "abs_dy_m": stats(dy_vals),
            "abs_dyaw_rad": stats(dyaw_vals),
        },
        "frames": rows,
    }


def load_scans_from_rosbag(bag_path: str, scan_topic: str = "/scan") -> List[np.ndarray]:
    """Load LaserScan messages from a ROS 2 bag using rosbag2_py."""
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import LaserScan

    reader = rosbag2_py.SequentialReader()
    storage_options = rosbag2_py.StorageOptions(uri=bag_path, storage_id="sqlite3")
    converter_options = rosbag2_py.ConverterOptions(
        input_serialization_format="cdr", output_serialization_format="cdr"
    )
    reader.open(storage_options, converter_options)

    scans: List[np.ndarray] = []
    while reader.has_next():
        topic, data, _ = reader.read_next()
        if topic != scan_topic:
            continue
        msg = deserialize_message(data, LaserScan)
        pts = scan_to_points(
            msg.ranges, msg.angle_min, msg.angle_increment, msg.range_min, msg.range_max
        )
        scans.append(pts)
    return scans


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = argparse.ArgumentParser(description="2D Point-to-Line ICP evaluator for LEAP_ROS.")
    parser.add_argument("--bag", required=True, help="Path to ROS 2 sqlite3 bag directory")
    parser.add_argument("--topic", default="/scan", help="LaserScan topic")
    parser.add_argument("--json-out", default="", help="Optional output JSON report path")
    args = parser.parse_args(argv)

    scans = load_scans_from_rosbag(args.bag, args.topic)
    report = evaluate_scan_sequence(scans)
    if args.json_out:
        with open(args.json_out, "w", encoding="utf-8") as f:
            json.dump(report, f, indent=2)
    else:
        print(json.dumps({k: v for k, v in report.items() if k != "frames"}, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
