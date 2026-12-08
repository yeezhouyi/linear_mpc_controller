"""Convert lidar_icp_eval.py output into the format eval_and_plot_g5_corridor.py expects.

lidar_icp_eval.py emits frames[].seq_pose (cumulative pose relative to the first
scan). eval_and_plot_g5_corridor.py needs trajectory_base_xyyaw plus scan counts.

Usable both on the VM and locally in WSL.
"""

import argparse
import json
from pathlib import Path


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--icp", required=True, help="lidar_icp_eval.py --json-out file")
    ap.add_argument("--out", required=True, help="trajectory JSON for the plot script")
    args = ap.parse_args()

    src = json.loads(Path(args.icp).read_text())
    frames = src.get("frames") or []
    if not frames:
        raise SystemExit("no frames in ICP report")

    traj = []
    for f in frames:
        if not f.get("step_accepted", True):
            continue
        pose = f.get("seq_pose")
        if not pose or len(pose) < 3:
            continue
        traj.append([float(pose[0]), float(pose[1]), float(pose[2])])

    if len(traj) < 2:
        raise SystemExit("fewer than 2 accepted poses")

    out = {
        "trajectory_base_xyyaw": traj,
        "total_scans": src.get("scan_count", len(frames)),
        "rejected_pairs": src.get("rejected_steps", 0),
        "source_icp": str(args.icp),
    }
    Path(args.out).write_text(json.dumps(out, indent=2))

    xs = [p[0] for p in traj]
    ys = [p[1] for p in traj]
    print(f"wrote {args.out}: {len(traj)} poses, "
          f"x {min(xs):.3f}..{max(xs):.3f}, y {min(ys):.3f}..{max(ys):.3f}, "
          f"max|y| {max(abs(v) for v in ys) * 1000:.1f} mm")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
