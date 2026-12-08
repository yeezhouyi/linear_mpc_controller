import json
import math
import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist

def wrap(a): return (a + math.pi) % (2.0 * math.pi) - math.pi
def q2y(q): return math.atan2(2.0*(q.w*q.z + q.x*q.y), 1.0 - 2.0*(q.y*q.y + q.z*q.z))

def min_dist_to_polyline(px, py, poly):
    best = 1e9
    for i in range(len(poly) - 1):
        ax, ay = poly[i]
        bx, by = poly[i+1]
        vx, vy = bx - ax, by - ay
        vv = vx*vx + vy*vy
        t = 0.0 if vv <= 1e-12 else max(0.0, min(1.0, ((px - ax)*vx + (py - ay)*vy) / vv))
        d = math.hypot(px - (ax + t*vx), py - (ay + t*vy))
        if d < best: best = d
    return best

lx, ly = -0.0227, 0.000062
def laser_icp_to_base(x_l, y_l, th):
    c, s = math.cos(th), math.sin(th)
    return (lx + x_l - (c*lx - s*ly), ly + y_l - (s*lx + c*ly), th)

summary = {}
for T in ("A0", "A1", "A2", "A3"):
    with open(f"/home/yee/leap_v2_diag/phase4_g4_{T}.json") as f:
        run = json.load(f)
    with open(f"/home/yee/leap_v2_diag/phase4_g4_{T}_icp.json") as f:
        icp = json.load(f)

    ref = np.array([[p[0], p[1]] for p in run['ref_local_xyyaw']], dtype=np.float64)
    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=f"/home/yee/leap_v2_diag/phase4_g4_{T}", storage_id='sqlite3'),
        rosbag2_py.ConverterOptions(input_serialization_format='cdr', output_serialization_format='cdr'),
    )
    ekf_pts, cmd_nav, scan_ts = [], [], []
    while reader.has_next():
        topic, data, t_ns = reader.read_next()
        t = t_ns * 1e-9
        if topic == '/odometry/filtered':
            m = deserialize_message(data, Odometry)
            ekf_pts.append((t, m.pose.pose.position.x, m.pose.pose.position.y, q2y(m.pose.pose.orientation)))
        elif topic == '/cmd_vel_nav':
            m = deserialize_message(data, Twist)
            cmd_nav.append((t, m.linear.x, m.angular.z))
        elif topic == '/scan':
            scan_ts.append(t)

    nz = [c for c in cmd_nav if abs(c[1]) > 1e-4 or abs(c[2]) > 1e-4]
    t_start, t_end = nz[0][0], nz[-1][0]
    ekf0 = [e for e in ekf_pts if e[0] <= t_start][-1] if any(e[0] <= t_start for e in ekf_pts) else ekf_pts[0]
    c0, s0 = math.cos(ekf0[3]), math.sin(ekf0[3])
    moving_ekf = [((c0*(e[1]-ekf0[1]) + s0*(e[2]-ekf0[2])), (-s0*(e[1]-ekf0[1]) + c0*(e[2]-ekf0[2])), wrap(e[3]-ekf0[3])) for e in ekf_pts if t_start <= e[0] <= t_end + 0.5]
    moving_ekf_err = [min_dist_to_polyline(x, y, ref) for x, y, _ in moving_ekf]

    moving_seq_b = [laser_icp_to_base(*fr['seq_pose']) for fr, ts in zip(icp['frames'], scan_ts[1:]) if t_start <= ts <= t_end + 0.5]
    if not moving_seq_b:
        moving_seq_b = [laser_icp_to_base(*fr['seq_pose']) for fr in icp['frames']]
    moving_seq_err = [min_dist_to_polyline(x, y, ref) for x, y, _ in moving_seq_b]

    final_icp_ref = laser_icp_to_base(*icp['final_ref_pose'])
    tx, ty, tyaw_deg = run['target_rel_body']
    tyaw_rad = math.radians(tyaw_deg)
    ws = [c[2] for c in nz]
    w_diffs = [ws[i] - ws[i-1] for i in range(1, len(ws))]
    w_rms_diff = math.sqrt(float(np.mean(np.square(w_diffs)))) if w_diffs else 0.0

    summary[T] = {
        "sign": run.get("sign"),
        "status": run["status"],
        "elapsed_s": run["elapsed_s"],
        "active_dur_s": round(t_end - t_start, 2),
        "icp_scans": icp["scan_count"],
        "icp_accepted": icp["accepted_steps"],
        "icp_rejected": icp["rejected_steps"],
        "icp_ref_end_ok": icp["frames"][-1]["ref_accepted"],
        "icp_end_base_m_m_deg": [round(final_icp_ref[0],4), round(final_icp_ref[1],4), round(math.degrees(final_icp_ref[2]),3)],
        "icp_end_err_mm": round(math.hypot(final_icp_ref[0]-tx, final_icp_ref[1]-ty)*1000.0, 2),
        "icp_yaw_err_deg": round(abs(math.degrees(wrap(final_icp_ref[2] - tyaw_rad))), 3),
        "icp_crosstrack_rmse_mm": round(1000.0 * math.sqrt(float(np.mean(np.square(moving_seq_err)))), 2),
        "icp_crosstrack_max_mm": round(1000.0 * float(np.max(moving_seq_err)), 2),
        "ekf_end_err_mm": run["ekf_endpoint_err_mm"],
        "ekf_yaw_err_deg": run["ekf_yaw_err_deg"],
        "ekf_crosstrack_rmse_mm": round(1000.0 * math.sqrt(float(np.mean(np.square(moving_ekf_err)))), 2),
        "peak_v_nav": round(max(abs(c[1]) for c in nz), 4),
        "peak_w_nav": round(max(abs(c[2]) for c in nz), 4),
        "w_rms_diff": round(w_rms_diff, 4),
    }

with open('/home/yee/leap_v2_diag/phase4_g4_ablation_summary.json', 'w') as f:
    json.dump(summary, f, indent=2)
print(json.dumps(summary, indent=2))
