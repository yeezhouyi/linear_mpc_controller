#!/usr/bin/env python3
import json
import math
import os
import yaml
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import rosbag2_py
from rclpy.serialization import deserialize_message
from nav_msgs.msg import Odometry, Path
from geometry_msgs.msg import Twist
from tf2_msgs.msg import TFMessage

OUT_DIR = '/home/yee/leap_v2_diag/plots'
os.makedirs(OUT_DIR, exist_ok=True)

plt.rcParams.update({
    'font.size': 10,
    'axes.titlesize': 11.5,
    'axes.titleweight': 'bold',
    'axes.labelsize': 10,
    'legend.fontsize': 8.5,
    'axes.grid': True,
    'grid.alpha': 0.28,
    'figure.facecolor': 'white',
})

LX, LY = -0.0227, 0.000062


def wrap(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def q2y(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def laser_to_base(xl, yl, th):
    c, s = math.cos(th), math.sin(th)
    return (LX + xl - (c * LX - s * LY), LY + yl - (s * LX + c * LY), th)


def icp_xy_traj(icp_json_path):
    with open(icp_json_path) as f:
        icp = json.load(f)
    pts = [(0.0, 0.0, 0.0)] + [laser_to_base(*fr['seq_pose']) for fr in icp['frames']]
    return np.array(pts, dtype=np.float64), icp


def read_bag_streams(bag_path):
    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=bag_path, storage_id='sqlite3'),
        rosbag2_py.ConverterOptions(input_serialization_format='cdr', output_serialization_format='cdr'),
    )
    ekf, odom, cmd_nav, cmd_out, scan_ts, tf_mo, tf_ob, plans = [], [], [], [], [], [], [], []
    while reader.has_next():
        topic, data, t_ns = reader.read_next()
        t = t_ns * 1e-9
        if topic == '/odometry/filtered':
            m = deserialize_message(data, Odometry)
            ekf.append((t, m.pose.pose.position.x, m.pose.pose.position.y, q2y(m.pose.pose.orientation),
                        m.twist.twist.linear.x, m.twist.twist.angular.z))
        elif topic == '/odom':
            m = deserialize_message(data, Odometry)
            odom.append((t, m.pose.pose.position.x, m.pose.pose.position.y, q2y(m.pose.pose.orientation),
                         m.twist.twist.linear.x, m.twist.twist.angular.z))
        elif topic == '/cmd_vel_nav':
            m = deserialize_message(data, Twist)
            cmd_nav.append((t, m.linear.x, m.angular.z))
        elif topic == '/cmd_vel':
            m = deserialize_message(data, Twist)
            cmd_out.append((t, m.linear.x, m.angular.z))
        elif topic == '/scan':
            scan_ts.append(t)
        elif topic == '/plan':
            m = deserialize_message(data, Path)
            plans.append([(p.pose.position.x, p.pose.position.y) for p in m.poses])
        elif topic == '/tf':
            m = deserialize_message(data, TFMessage)
            for tr in m.transforms:
                item = (t, tr.transform.translation.x, tr.transform.translation.y, q2y(tr.transform.rotation))
                if tr.header.frame_id == 'map' and tr.child_frame_id == 'odom':
                    tf_mo.append(item)
                elif tr.header.frame_id == 'odom' and tr.child_frame_id == 'base_link':
                    tf_ob.append(item)
    return {
        'ekf': ekf, 'odom': odom, 'cmd_nav': cmd_nav, 'cmd_out': cmd_out,
        'scan_ts': scan_ts, 'tf_mo': tf_mo, 'tf_ob': tf_ob, 'plans': plans,
    }


def rel_traj(seq, t_start):
    p0 = [p for p in seq if p[0] <= t_start][-1] if any(p[0] <= t_start for p in seq) else seq[0]
    c0, s0 = math.cos(p0[3]), math.sin(p0[3])
    out = []
    for p in seq:
        if p[0] >= t_start - 0.1:
            dx, dy = p[1] - p0[1], p[2] - p0[2]
            out.append((p[0] - t_start, c0 * dx + s0 * dy, -s0 * dx + c0 * dy, wrap(p[3] - p0[3]), p[4], p[5]))
    return np.array(out, dtype=np.float64)


def active_window(cmd_nav):
    nz = [c for c in cmd_nav if abs(c[1]) > 1e-4 or abs(c[2]) > 1e-4]
    return nz[0][0], nz[-1][0], nz


# ==============================================================================
# FIG 1: Group 1 1.20 m Straight — EKF-only vs EKF + slam_toolbox
# ==============================================================================
def make_fig1():
    b_t1 = read_bag_streams('/home/yee/leap_v2_diag/phase4_g1_straight_1_2m_t1')
    b_v2 = read_bag_streams('/home/yee/leap_v2_diag/phase4_g1_slam_1_2m_v2')
    t0_t1, t1_t1, _ = active_window(b_t1['cmd_nav'])
    t0_v2, t1_v2, _ = active_window(b_v2['cmd_nav'])

    raw_t1 = rel_traj(b_t1['odom'], t0_t1)
    icp_t1, _ = icp_xy_traj('/home/yee/leap_v2_diag/phase4_g1_t1_icp.json')
    icp_v2, _ = icp_xy_traj('/home/yee/leap_v2_diag/phase4_g1_slam_1_2m_v2_icp.json')

    with open('/home/yee/leap_v2_diag/phase4_g1_t1_eval.json') as f:
        ev_t1 = json.load(f)
    with open('/home/yee/leap_v2_diag/phase4_g1_slam_1_2m_v2.json') as f:
        ev_v2 = json.load(f)
    with open('/home/yee/leap_v2_diag/phase4_g1_slam_1_2m_v2_icp.json') as f:
        icp_v2_raw = json.load(f)
    ref_v2 = laser_to_base(*icp_v2_raw['final_ref_pose'])

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(12.2, 4.8), gridspec_kw={'width_ratios': [1.35, 1.0]})

    ax1.plot([0, 1.20], [0, 0], 'k--', lw=1.8, label='Target Path (1.20 m, y = 0)')
    ax1.plot(raw_t1[:, 1], raw_t1[:, 2] * 1000.0, ':', color='#999999', lw=1.8,
             label='Raw Wheel /odom (t1: +86.5 mm, +7.39°)')
    ax1.plot(icp_t1[:, 0], icp_t1[:, 1] * 1000.0, color='#d95f02', lw=2.2,
             label='EKF-only 2D ICP (t1: +57.4 mm, +2.52°)')
    ax1.plot(icp_v2[:, 0], icp_v2[:, 1] * 1000.0, color='#1b9e77', lw=2.4,
             label=f'EKF+SLAM 2D ICP (v2: {ref_v2[1]*1000:+.1f} mm, {math.degrees(ref_v2[2]):+.2f}°)')
    ax1.scatter([1.20], [0], s=80, c='black', marker='*', zorder=6)
    ax1.scatter([ref_v2[0]], [ref_v2[1] * 1000.0], s=55, c='#1b9e77', zorder=6)
    ax1.set_xlabel('Forward X (m)')
    ax1.set_ylabel('Lateral Y Error (mm)')
    ax1.set_title('Group 1 (1.20 m Straight): Top-Down Real-Car Trajectory')
    ax1.set_xlim(-0.05, 1.28)
    ax1.set_ylim(-25, 105)
    ax1.legend(loc='upper left', framealpha=0.92)

    # Bar chart comparing ICP truth metrics
    v2_end_err = math.hypot(ref_v2[0] - 1.20, ref_v2[1]) * 1000.0
    v2_lat_rms = 1000.0 * math.sqrt(float(np.mean(icp_v2[:, 1] ** 2)))
    v2_yaw_err = abs(math.degrees(ref_v2[2]))

    labels = ['ICP Endpoint\nError (mm)', 'ICP Lateral\nRMSE (mm)', 'ICP Final Yaw\nError (deg × 10)']
    ekf_vals = [ev_t1['icp']['endpoint_err_vs_120_mm'], ev_t1['icp']['lateral_rms_mm'], ev_t1['icp']['yaw_deg'] * 10.0]
    slam_vals = [v2_end_err, v2_lat_rms, v2_yaw_err * 10.0]

    x = np.arange(len(labels))
    w = 0.34
    b1 = ax2.bar(x - w / 2, ekf_vals, w, color='#d95f02', label='EKF-only (t1)')
    b2 = ax2.bar(x + w / 2, slam_vals, w, color='#1b9e77', label='EKF + slam_toolbox (v2)')
    ax2.set_xticks(x)
    ax2.set_xticklabels(labels)
    ax2.set_ylabel('Error Metric')
    ax2.set_title('2D LiDAR ICP Ground-Truth Comparison')
    ax2.set_ylim(0, max(ekf_vals) * 1.22)
    ax2.legend(loc='upper right')
    for i, bar in enumerate(b1):
        val = ekf_vals[i] if i < 2 else ekf_vals[i] / 10.0
        unit = 'mm' if i < 2 else '°'
        ax2.text(bar.get_x() + bar.get_width() / 2, bar.get_height() + 1.2, f'{val:.1f}{unit}', ha='center', va='bottom', fontsize=8.5)
    for i, bar in enumerate(b2):
        val = slam_vals[i] if i < 2 else slam_vals[i] / 10.0
        unit = 'mm' if i < 2 else '°'
        ax2.text(bar.get_x() + bar.get_width() / 2, bar.get_height() + 1.2, f'{val:.2f}{unit}', ha='center', va='bottom', fontsize=8.5, fontweight='bold', color='#0e6b4f')

    fig.tight_layout()
    fig.savefig(os.path.join(OUT_DIR, 'fig1_group1_straight_ekf_vs_slam.png'), dpi=180)
    plt.close(fig)


# ==============================================================================
# FIG 2: Group 2 — C1 S-Curve & Smooth 90-deg Arc (XY + v(t)/omega(t))
# ==============================================================================
def make_fig2():
    with open('/home/yee/leap_v2_diag/phase4_g2_scurve_t1.json') as f:
        sc_run = json.load(f)
    with open('/home/yee/leap_v2_diag/phase4_g2_scurve_t1_eval.json') as f:
        sc_ev = json.load(f)
    with open('/home/yee/leap_v2_diag/phase4_g2_arc90_t2.json') as f:
        ar_run = json.load(f)
    with open('/home/yee/leap_v2_diag/phase4_g2_arc90_t2_eval.json') as f:
        ar_ev = json.load(f)

    b_sc = read_bag_streams('/home/yee/leap_v2_diag/phase4_g2_scurve_t1')
    b_ar = read_bag_streams('/home/yee/leap_v2_diag/phase4_g2_arc90_t2')
    t0_sc, t1_sc, nz_sc = active_window(b_sc['cmd_nav'])
    t0_ar, t1_ar, nz_ar = active_window(b_ar['cmd_nav'])

    ekf_sc = rel_traj(b_sc['ekf'], t0_sc)
    ekf_ar = rel_traj(b_ar['ekf'], t0_ar)
    icp_sc, _ = icp_xy_traj('/home/yee/leap_v2_diag/phase4_g2_scurve_t1_icp.json')
    icp_ar, _ = icp_xy_traj('/home/yee/leap_v2_diag/phase4_g2_arc90_t2_icp.json')
    ref_sc = np.array(sc_run['ref_local_xyyaw'])
    ref_ar = np.array(ar_run['ref_local_xyyaw'])

    fig, axes = plt.subplots(2, 2, figsize=(12.2, 8.2))

    # Top-Left: S-Curve XY
    ax = axes[0, 0]
    ax.plot(ref_sc[:, 0], ref_sc[:, 1], 'k--', lw=1.8, label='C1 Reference (L=1.10 m, W=0.34 m)')
    ax.plot(ekf_sc[:, 1], ekf_sc[:, 2], color='#2b8cbe', lw=2.0, label=f'EKF (RMSE {sc_ev["ekf_moving_crosstrack_rmse_mm"]} mm)')
    ax.plot(icp_sc[:, 0], icp_sc[:, 1], color='#e6550d', lw=2.2, label=f'2D LiDAR ICP (RMSE {sc_ev["icp_moving_crosstrack_rmse_mm"]} mm)')
    ax.set_title(f'Group 2A: C1 S-Curve Tracking (SUCCEEDED {sc_run["elapsed_s"]} s)')
    ax.set_xlabel('X (m)')
    ax.set_ylabel('Y (m)')
    ax.axis('equal')
    ax.legend(loc='upper right')

    # Top-Right: Arc 90 XY
    ax = axes[0, 1]
    ax.plot(ref_ar[:, 0], ref_ar[:, 1], 'k--', lw=1.8, label='Reference Arc (R=0.45 m, -90°)')
    ax.plot(ekf_ar[:, 1], ekf_ar[:, 2], color='#2b8cbe', lw=2.0, label=f'EKF (RMSE {ar_ev["ekf_moving_crosstrack_rmse_mm"]} mm, {ar_ev["ekf_pose_dyaw_deg"]:.2f}°)')
    ax.plot(icp_ar[:, 0], icp_ar[:, 1], color='#e6550d', lw=2.2, label=f'2D LiDAR ICP (RMSE {ar_ev["icp_moving_crosstrack_rmse_mm"]} mm, {ar_ev["icp_final_ref_base_m_m_deg"][2]:.2f}°)')
    ax.set_title(f'Group 2B: Smooth 90° Arc R=0.45 m (SUCCEEDED {ar_run["elapsed_s"]} s)')
    ax.set_xlabel('X (m)')
    ax.set_ylabel('Y (m)')
    ax.axis('equal')
    ax.legend(loc='upper right')

    # Bottom-Left: S-Curve velocities
    ax = axes[1, 0]
    ts_cmd_sc = np.array([c[0] - t0_sc for c in nz_sc])
    vs_cmd_sc = np.array([c[1] for c in nz_sc])
    ws_cmd_sc = np.array([c[2] for c in nz_sc])
    m_sc = ekf_sc[:, 0] <= (t1_sc - t0_sc + 0.5)
    ax.plot(ts_cmd_sc, vs_cmd_sc, color='#1b9e77', lw=1.8, label='cmd v (m/s)')
    ax.plot(ekf_sc[m_sc, 0], ekf_sc[m_sc, 4], color='#1b9e77', ls='--', alpha=0.65, lw=1.4, label='EKF v (m/s)')
    ax_w = ax.twinx()
    ax_w.plot(ts_cmd_sc, ws_cmd_sc, color='#7570b3', lw=1.8, label='cmd ω (rad/s)')
    ax_w.plot(ekf_sc[m_sc, 0], ekf_sc[m_sc, 5], color='#7570b3', ls='--', alpha=0.65, lw=1.4, label='EKF ω (rad/s)')
    ax.set_title('Group 2A Velocity & Yaw-Rate Tracking')
    ax.set_xlabel('Time (s)')
    ax.set_ylabel('Linear Velocity v (m/s)', color='#1b9e77')
    ax_w.set_ylabel('Angular Velocity ω (rad/s)', color='#7570b3')
    h1, l1 = ax.get_legend_handles_labels()
    h2, l2 = ax_w.get_legend_handles_labels()
    ax.legend(h1 + h2, l1 + l2, loc='lower left', ncol=2, fontsize=8)

    # Bottom-Right: Arc90 velocities
    ax = axes[1, 1]
    ts_cmd_ar = np.array([c[0] - t0_ar for c in nz_ar])
    vs_cmd_ar = np.array([c[1] for c in nz_ar])
    ws_cmd_ar = np.array([c[2] for c in nz_ar])
    m_ar = ekf_ar[:, 0] <= (t1_ar - t0_ar + 0.5)
    ax.plot(ts_cmd_ar, vs_cmd_ar, color='#1b9e77', lw=1.8, label='cmd v (m/s)')
    ax.plot(ekf_ar[m_ar, 0], ekf_ar[m_ar, 4], color='#1b9e77', ls='--', alpha=0.65, lw=1.4, label='EKF v (m/s)')
    ax_w2 = ax.twinx()
    ax_w2.plot(ts_cmd_ar, ws_cmd_ar, color='#7570b3', lw=1.8, label='cmd ω (rad/s)')
    ax_w2.plot(ekf_ar[m_ar, 0], ekf_ar[m_ar, 5], color='#7570b3', ls='--', alpha=0.65, lw=1.4, label='EKF ω (rad/s)')
    ax.set_title('Group 2B Smooth Arc Velocity Profile (Zero Mid-Arc Stall)')
    ax.set_xlabel('Time (s)')
    ax.set_ylabel('Linear Velocity v (m/s)', color='#1b9e77')
    ax_w2.set_ylabel('Angular Velocity ω (rad/s)', color='#7570b3')
    h1, l1 = ax.get_legend_handles_labels()
    h2, l2 = ax_w2.get_legend_handles_labels()
    ax.legend(h1 + h2, l1 + l2, loc='lower left', ncol=2, fontsize=8)

    fig.tight_layout()
    fig.savefig(os.path.join(OUT_DIR, 'fig2_group2_curves_icp.png'), dpi=180)
    plt.close(fig)


# ==============================================================================
# FIG 3: Group 3 — Saved SLAM Map + 3-Waypoint Autonomous Patrol (4.64 m)
# ==============================================================================
def load_pgm(pgm_path):
    with open(pgm_path, 'rb') as f:
        header = []
        while len(header) < 3:
            line = f.readline()
            if not line.startswith(b'#'):
                header.extend(line.decode('ascii').split())
        magic, w, h, maxval = header[0], int(header[1]), int(header[2]), int(f.readline().decode('ascii').strip() if len(header) == 3 else header[3])
        if magic == 'P5':
            data = np.frombuffer(f.read(w * h), dtype=np.uint8).reshape((h, w))
        else:
            data = np.loadtxt(f, dtype=np.uint8).reshape((h, w))
    return data


def make_fig3():
    with open('/home/yee/leap_v2_diag/leap_room_map.yaml') as f:
        meta = yaml.safe_load(f)
    img = load_pgm('/home/yee/leap_v2_diag/leap_room_map.pgm')
    res = float(meta['resolution'])
    ox, oy = float(meta['origin'][0]), float(meta['origin'][1])
    h, w = img.shape
    extent = [ox, ox + w * res, oy, oy + h * res]

    b = read_bag_streams('/home/yee/leap_v2_diag/phase4_g3_patrol_3wp')
    with open('/home/yee/leap_v2_diag/phase4_g3_patrol_3wp.json') as f:
        pjson = json.load(f)
    with open('/home/yee/leap_v2_diag/phase4_g3_patrol_3wp_eval.json') as f:
        pev = json.load(f)

    # Reconstruct SLAM trajectory map->base_link by composing latest map->odom with odom->base_link
    mo_list = b['tf_mo']
    ob_list = b['tf_ob']
    t_start = ob_list[0][0]
    j = 0
    slam_pts = []
    for ob in ob_list:
        while j + 1 < len(mo_list) and mo_list[j + 1][0] <= ob[0]:
            j += 1
        mo = mo_list[j]
        c, s = math.cos(mo[3]), math.sin(mo[3])
        mx = mo[1] + c * ob[1] - s * ob[2]
        my = mo[2] + s * ob[1] + c * ob[2]
        myaw = wrap(mo[3] + ob[3])
        slam_pts.append((ob[0] - t_start, mx, my, myaw))
    slam_arr = np.array(slam_pts, dtype=np.float64)

    # Align EKF & Raw Odom onto slam_mission_start for map overlay
    s0 = pjson['slam_mission_start']
    e0 = pjson['waypoints'][0]['ekf_start']
    r0 = pjson['waypoints'][0]['raw_odom_start']

    def map_align(seq, src_start, dst_start):
        dth = math.radians(dst_start[2] - src_start[2])
        c, s = math.cos(dth), math.sin(dth)
        out = []
        for p in seq:
            dx, dy = p[1] - src_start[0], p[2] - src_start[1]
            out.append((p[0] - t_start, dst_start[0] + c * dx - s * dy, dst_start[1] + s * dx + c * dy, wrap(p[3] + dth)))
        return np.array(out, dtype=np.float64)

    ekf_arr = map_align(b['ekf'], e0, s0)
    raw_arr = map_align(b['odom'], r0, s0)

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(12.6, 5.0), gridspec_kw={'width_ratios': [1.35, 1.0]})

    ax1.imshow(np.flipud(img), cmap='gray', origin='lower', extent=extent, alpha=0.85, vmin=0, vmax=255)
    for k, pl in enumerate(b['plans']):
        pl_arr = np.array(pl)
        ax1.plot(pl_arr[:, 0], pl_arr[:, 1], 'c--', lw=1.4, alpha=0.85, label='SmacHybrid Dubins Plans' if k == 0 else None)
    ax1.plot(raw_arr[:, 1], raw_arr[:, 2], ':', color='#888888', lw=1.6, label='Raw Wheel /odom (+9.8° net drift)')
    ax1.plot(ekf_arr[:, 1], ekf_arr[:, 2], color='#2b8cbe', lw=1.7, alpha=0.85, label='EKF Blind (+2.4° net drift)')
    ax1.plot(slam_arr[:, 1], slam_arr[:, 2], color='#1b9e77', lw=2.3, label=f'SLAM Closed-Loop (ICP match {pev["slam_vs_icp_closure_yaw_deg"]:.2f}°)')

    ax1.scatter([s0[0]], [s0[1]], c='gold', edgecolor='k', s=90, marker='s', zorder=7, label='Start')
    for wp in pjson['waypoints']:
        gx, gy, _ = wp['goal_map']
        ax1.scatter([gx], [gy], c='#e31a1c', edgecolor='w', s=90, marker='^', zorder=8)
        ax1.text(gx + 0.04, gy + 0.04, f"WP{wp['wp']}", color='#990000', fontweight='bold', fontsize=9)

    ax1.set_xlim(-1.4, 1.7)
    ax1.set_ylim(-0.9, 0.9)
    ax1.set_xlabel('Map X (m)')
    ax1.set_ylabel('Map Y (m)')
    ax1.set_title(f'Group 3: Online slam_toolbox Map & 3-WP Patrol ({pev["patrol_total_plan_len_m"]} m)')
    ax1.legend(loc='lower left', fontsize=8, framealpha=0.92)

    # Yaw over time
    ax2.plot(raw_arr[:, 0], np.degrees(raw_arr[:, 3]), ':', color='#888888', lw=1.7, label='Raw Wheel /odom Yaw')
    ax2.plot(ekf_arr[:, 0], np.degrees(ekf_arr[:, 3]), color='#2b8cbe', lw=1.8, label='EKF Yaw')
    ax2.plot(slam_arr[:, 0], np.degrees(slam_arr[:, 3]), color='#1b9e77', lw=2.0, label='SLAM map->base_link Yaw')
    ax2.set_xlabel('Patrol Time (s)')
    ax2.set_ylabel('Heading Yaw in Map Frame (deg)')
    ax2.set_title('Heading Tracking & Drift Suppression Across Two 180° U-Turns')
    ax2.legend(loc='best')

    fig.tight_layout()
    fig.savefig(os.path.join(OUT_DIR, 'fig3_group3_slam_patrol.png'), dpi=180)
    plt.close(fig)


# ==============================================================================
# FIG 4: Group 4 — 4-Tier Real-Car Ablation (A0 -> A3)
# ==============================================================================
def make_fig4():
    with open('/home/yee/leap_v2_diag/phase4_g4_ablation_summary.json') as f:
        summ = json.load(f)
    with open('/home/yee/leap_v2_diag/phase4_g4_A3.json') as f:
        a3_run = json.load(f)
    ref = np.array(a3_run['ref_local_xyyaw'])

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(12.4, 4.9), gridspec_kw={'width_ratios': [1.25, 1.0]})

    ax1.plot(ref[:, 0], ref[:, 1], 'k--', lw=1.9, label='Target C1 S-Curve (L=1.05 m, W=0.28 m)')
    styles = {
        'A0': ('#e41a1c', ':',  2.0, 'A0 Baseline [ABORTED @4.3s, mirrored]'),
        'A1': ('#ff7f00', '-.', 2.1, f'A1 +Delay [TIMEOUT, err={summ["A1"]["icp_end_err_mm"]} mm]'),
        'A2': ('#377eb8', '-',  2.1, f'A2 +Delay+Dock [SUCCEEDED, err={summ["A2"]["icp_end_err_mm"]} mm]'),
        'A3': ('#1b9e77', '-',  2.5, f'A3 Full V2+DOB [SUCCEEDED, err={summ["A3"]["icp_end_err_mm"]} mm]'),
    }
    for T in ('A0', 'A1', 'A2', 'A3'):
        pts, _ = icp_xy_traj(f'/home/yee/leap_v2_diag/phase4_g4_{T}_icp.json')
        ys = -pts[:, 1] if T == 'A0' else pts[:, 1]
        col, ls, lw, lbl = styles[T]
        ax1.plot(pts[:, 0], ys, color=col, ls=ls, lw=lw, label=lbl)
        ax1.scatter([pts[-1, 0]], [ys[-1]], c=col, s=55, zorder=6)

    ax1.scatter([1.05], [-0.28], c='black', marker='*', s=110, zorder=8, label='Goal (1.05, -0.28)')
    ax1.set_xlabel('Forward X (m)')
    ax1.set_ylabel('Lateral Y (m)')
    ax1.set_title('Group 4 Real-Car Ablation: 2D LiDAR ICP Trajectories')
    ax1.legend(loc='lower left', fontsize=8.2, framealpha=0.93)

    tiers = ['A0\n(Base)', 'A1\n(+Delay)', 'A2\n(+Dock)', 'A3\n(+DOB)']
    icp_errs = [summ[t]['icp_end_err_mm'] for t in ('A0', 'A1', 'A2', 'A3')]
    ekf_errs = [summ[t]['ekf_end_err_mm'] for t in ('A0', 'A1', 'A2', 'A3')]

    x = np.arange(len(tiers))
    w = 0.35
    b1 = ax2.bar(x - w / 2, icp_errs, w, color='#d95f02', label='2D LiDAR ICP Endpoint Error (mm)')
    b2 = ax2.bar(x + w / 2, ekf_errs, w, color='#2b8cbe', label='EKF Endpoint Error (mm)')
    ax2.set_yscale('log')
    ax2.set_ylim(3, 2500)
    ax2.set_xticks(x)
    ax2.set_xticklabels(tiers)
    ax2.set_ylabel('Endpoint Error (mm, log scale)')
    ax2.set_title('Real-Car Ablation Error Reduction (A0 -> A3: 83.7x)')
    ax2.legend(loc='upper right', fontsize=8.5)
    for bar, val in zip(b1, icp_errs):
        ax2.text(bar.get_x() + bar.get_width() / 2, val * 1.12, f'{val:.1f}', ha='center', va='bottom', fontsize=8, fontweight='bold')
    for bar, val in zip(b2, ekf_errs):
        ax2.text(bar.get_x() + bar.get_width() / 2, val * 1.12, f'{val:.1f}', ha='center', va='bottom', fontsize=8)

    fig.tight_layout()
    fig.savefig(os.path.join(OUT_DIR, 'fig4_group4_ablation_a0_a3.png'), dpi=180)
    plt.close(fig)


if __name__ == '__main__':
    make_fig1()
    make_fig2()
    make_fig3()
    make_fig4()
    print('ALL 4 PLOTS GENERATED:')
    for fn in sorted(os.listdir(OUT_DIR)):
        fp = os.path.join(OUT_DIR, fn)
        print(f'  {fn}: {os.path.getsize(fp)} bytes')
