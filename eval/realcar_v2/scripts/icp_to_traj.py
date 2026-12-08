"""Convert lidar_icp_eval.py output into eval_and_plot_g5_corridor.py input.

Two pose sources exist in the ICP report:
  seq_pose  -- pairwise accumulation scan-to-scan (drifts over a long run)
  ref_pose  -- direct registration of each scan against the first scan
               (no accumulation, so it is the drift-free choice for endpoints)

Default is ref_pose; pass --pose-key seq_pose for the legacy behaviour.
"""

import argparse
import json
from pathlib import Path


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--icp", required=True, help="lidar_icp_eval.py --json-out file")
    ap.add_argument("--out", required=True, help="trajectory JSON for the plot script")
    ap.add_argument("--pose-key", default="ref_pose",
                    choices=("ref_pose", "seq_pose"))
    args = ap.parse_args()

    src = json.loads(Path(args.icp).read_text())
    frames = src.get("frames") or []
    if not frames:
        raise SystemExit("no frames in ICP report")

    traj = []
    for f in frames:
        pose = f.get(args.pose_key)
        if not pose or len(pose) < 3:
            continue
        if args.pose_key == "seq_pose" and not f.get("step_accepted", True):
            continue
        if args.pose_key == "ref_pose" and not f.get("ref_accepted", True):
            continue
        traj.append([float(pose[0]), float(pose[1]), float(pose[2])])

    if len(traj) < 2:
        raise SystemExit("fewer than 2 usable poses")

    out = {
        "trajectory_base_xyyaw": traj,
        "total_scans": src.get("scan_count", len(frames)),
        "rejected_pairs": src.get("rejected_steps", 0),
        "pose_key": args.pose_key,
        "source_icp": str(args.icp),
    }
    Path(args.out).write_text(json.dumps(out, indent=2))

    xs = [p[0] for p in traj]
    ys = [p[1] for p in traj]
    print(f"wrote {args.out} from {args.pose_key}: {len(traj)} poses, "
          f"x {min(xs):.3f}..{max(xs):.3f}, y {min(ys):.3f}..{max(ys):.3f}, "
          f"max|y| {max(abs(v) for v in ys) * 1000:.1f} mm")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
