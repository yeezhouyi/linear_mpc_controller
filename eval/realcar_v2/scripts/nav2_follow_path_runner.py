#!/usr/bin/env python3
import argparse
import json
import math
import sys
import time
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry, Path
from nav2_msgs.action import FollowPath
from sensor_msgs.msg import LaserScan


def quat_to_yaw(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def yaw_to_quat(yaw: float):
    h = 0.5 * yaw
    return (0.0, 0.0, math.sin(h), math.cos(h))


def wrap_angle(a: float) -> float:
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def make_pose(x: float, y: float, yaw: float, frame_id: str, stamp_msg) -> PoseStamped:
    ps = PoseStamped()
    ps.header.frame_id = frame_id
    ps.header.stamp = stamp_msg
    ps.pose.position.x = float(x)
    ps.pose.position.y = float(y)
    qx, qy, qz, qw = yaw_to_quat(yaw)
    ps.pose.orientation.x = qx
    ps.pose.orientation.y = qy
    ps.pose.orientation.z = qz
    ps.pose.orientation.w = qw
    return ps


def build_local_waypoints(mode: str, length: float, radius: float, width: float, sign: int):
    ds = 0.02
    local_pts = []
    if mode == 'straight':
        n = max(2, int(round(length / ds)) + 1)
        for i in range(n):
            local_pts.append((length * i / (n - 1), 0.0, 0.0))
    elif mode == 'arc90':
        arc_len = 0.5 * math.pi * radius
        n = max(10, int(round(arc_len / ds)) + 1)
        for i in range(n):
            th = (0.5 * math.pi) * i / (n - 1)
            local_pts.append((radius * math.sin(th), sign * radius * (1.0 - math.cos(th)), sign * th))
    elif mode == 'scurve':
        # C1 tangent cosine lane-change S-curve:
        # y(x) = sign * 0.5 * width * (1 - cos(pi * x / length)), x in [0, length]
        def eval_scurve(x: float):
            phase = math.pi * x / length
            y = sign * 0.5 * width * (1.0 - math.cos(phase))
            dydx = sign * 0.5 * width * (math.pi / length) * math.sin(phase)
            return (x, y, math.atan2(dydx, 1.0))

        m = 1000
        xs = [length * i / m for i in range(m + 1)]
        pts_dense = [eval_scurve(x) for x in xs]
        cum_s = [0.0]
        for i in range(1, len(pts_dense)):
            cum_s.append(cum_s[-1] + math.hypot(pts_dense[i][0] - pts_dense[i - 1][0], pts_dense[i][1] - pts_dense[i - 1][1]))
        total_s = cum_s[-1]
        n = max(10, int(round(total_s / ds)) + 1)
        local_pts.append((0.0, 0.0, 0.0))
        j = 1
        for k in range(1, n - 1):
            st = total_s * k / (n - 1)
            while j < len(cum_s) - 1 and cum_s[j] < st:
                j += 1
            s0, s1 = cum_s[j - 1], cum_s[j]
            alpha = 0.0 if s1 <= s0 else (st - s0) / (s1 - s0)
            xk = xs[j - 1] + alpha * (xs[j] - xs[j - 1])
            local_pts.append(eval_scurve(xk))
        local_pts.append((float(length), float(sign * width), 0.0))
    else:
        raise ValueError(f"Unknown mode: {mode}")
    return local_pts


def build_local_path(local_pts, x0: float, y0: float, yaw0: float, stamp_msg) -> Path:
    path = Path()
    path.header.frame_id = 'odom'
    path.header.stamp = stamp_msg
    c, s = math.cos(yaw0), math.sin(yaw0)
    for lx, ly, lyaw in local_pts:
        wx = x0 + c * lx - s * ly
        wy = y0 + s * lx + c * ly
        wyaw = wrap_angle(yaw0 + lyaw)
        path.poses.append(make_pose(wx, wy, wyaw, 'odom', stamp_msg))
    return path


def compute_swept_clearance(local_pts, scan: LaserScan):
    pts = []
    for i, r in enumerate(scan.ranges):
        if math.isfinite(r) and scan.range_min < r < scan.range_max:
            a = scan.angle_min + i * scan.angle_increment
            # laser_frame is (-0.0227, ~0) in base_link
            pts.append((r * math.cos(a) - 0.023, r * math.sin(a)))
    if not pts:
        return 0.0, 0.0, None, None
    min_approach = float('inf')
    min_overall = float('inf')
    worst_approach = None
    worst_overall = None
    for ox, oy in pts:
        d0 = math.hypot(ox, oy)
        for k, (lx, ly, _) in enumerate(local_pts):
            d = math.hypot(lx - ox, ly - oy)
            if d < min_overall:
                min_overall = d
                worst_overall = (round(lx, 3), round(ly, 3), round(ox, 3), round(oy, 3))
            if ox > -0.05 or (k >= 1 and d <= d0 + 1e-6):
                if d < min_approach:
                    min_approach = d
                    worst_approach = (round(lx, 3), round(ly, 3), round(ox, 3), round(oy, 3))
    return min_approach, min_overall, worst_approach, worst_overall


class FollowPathRunner(Node):
    def __init__(self):
        super().__init__('nav2_follow_path_runner')
        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=20,
        )
        self.ekf = None
        self.raw_odom = None
        self.scan = None
        self.create_subscription(Odometry, '/odometry/filtered', self.cb_ekf, qos)
        self.create_subscription(Odometry, '/odom', self.cb_raw, qos)
        self.create_subscription(LaserScan, '/scan', self.cb_scan, qos)
        self.stop_pub = self.create_publisher(Twist, '/cmd_vel_nav', 10)
        self.client = ActionClient(self, FollowPath, '/follow_path')

    def cb_ekf(self, msg: Odometry):
        self.ekf = (
            float(msg.pose.pose.position.x),
            float(msg.pose.pose.position.y),
            quat_to_yaw(msg.pose.pose.orientation),
        )

    def cb_raw(self, msg: Odometry):
        self.raw_odom = (
            float(msg.pose.pose.position.x),
            float(msg.pose.pose.position.y),
            quat_to_yaw(msg.pose.pose.orientation),
        )

    def cb_scan(self, msg: LaserScan):
        self.scan = msg

    def spin_for(self, sec: float):
        t_end = time.monotonic() + sec
        while time.monotonic() < t_end:
            rclpy.spin_once(self, timeout_sec=0.02)

    def send_zero(self):
        z = Twist()
        for _ in range(5):
            self.stop_pub.publish(z)
            self.spin_for(0.03)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--mode', choices=('straight', 'arc90', 'scurve'), default='straight')
    parser.add_argument('--length', type=float, default=0.60)
    parser.add_argument('--radius', type=float, default=0.45)
    parser.add_argument('--width', type=float, default=0.34)
    parser.add_argument('--sign', type=int, choices=(-1, 1), default=1)
    parser.add_argument('--min-clearance', type=float, default=0.28)
    parser.add_argument('--check-only', action='store_true')
    parser.add_argument('--allow-on-path-obstacle', action='store_true')
    parser.add_argument('--timeout', type=float, default=18.0)
    parser.add_argument('--out', default='/home/yee/leap_v2_diag/last_follow_path.json')
    args = parser.parse_args()

    rclpy.init()
    node = FollowPathRunner()
    try:
        assert node.client.wait_for_server(timeout_sec=5.0), "/follow_path action server not available"
        t0 = time.monotonic()
        while (node.ekf is None or node.raw_odom is None or node.scan is None) and (time.monotonic() - t0) < 5.0:
            rclpy.spin_once(node, timeout_sec=0.05)
        assert node.ekf is not None and node.raw_odom is not None, "No EKF/odom"
        assert node.scan is not None, "No /scan"

        # 0.8s settle before start
        node.spin_for(0.8)
        local_pts = build_local_waypoints(args.mode, args.length, args.radius, args.width, args.sign)
        min_approach, min_overall, worst_app, worst_all = compute_swept_clearance(local_pts, node.scan)
        print(f"[CLEARANCE] mode={args.mode} sign={args.sign:+d} pts={len(local_pts)} min_approach={min_approach:.3f}m (req>={args.min_clearance:.3f}m worst={worst_app}) min_overall={min_overall:.3f}m (req>=0.160m worst={worst_all})", flush=True)
        obs_bbox = None
        if args.allow_on_path_obstacle:
            # Verify immediate start (r < 0.30m) and goal landing zone (|x-L|<0.20, |y|<0.18) are clear,
            # and record the LiDAR-measured on-path obstacle cluster in body frame.
            scan = node.scan
            obs_pts = []
            for idx, r in enumerate(scan.ranges):
                if not math.isfinite(r) or r < 0.05 or r > 3.5:
                    continue
                ang = scan.angle_min + idx * scan.angle_increment
                ox = r * math.cos(ang)
                oy = r * math.sin(ang)
                if ox > -0.05 and math.hypot(ox, oy) < 0.28:
                    print(f"[ABORT] Start zone blocked at ({ox:.3f}, {oy:.3f})!", file=sys.stderr, flush=True)
                    sys.exit(2)
                if abs(ox - args.length) < 0.20 and abs(oy) < 0.18:
                    print(f"[ABORT] Goal landing zone blocked at ({ox:.3f}, {oy:.3f})!", file=sys.stderr, flush=True)
                    sys.exit(2)
                if 0.32 <= ox <= (args.length - 0.22) and abs(oy) <= 0.25:
                    obs_pts.append((ox, oy))
            if obs_pts:
                obs_bbox = [
                    round(min(pt[0] for pt in obs_pts), 4),
                    round(max(pt[0] for pt in obs_pts), 4),
                    round(min(pt[1] for pt in obs_pts), 4),
                    round(max(pt[1] for pt in obs_pts), 4),
                    len(obs_pts),
                ]
                print(f"[ON_PATH_OBSTACLE] Detected LiDAR cluster bbox(x0,x1,y0,y1,n)={obs_bbox}", flush=True)
            else:
                print("[WARN] --allow-on-path-obstacle set, but no on-path LiDAR points found in [0.32, L-0.22]!", flush=True)
        elif min_overall < 0.16 or min_approach < args.min_clearance:
            print(f"[ABORT] Swept clearance failed (overall={min_overall:.3f}m, approach={min_approach:.3f}m)! Refusing to send FollowPath goal.", file=sys.stderr, flush=True)
            sys.exit(2)
        if args.check_only:
            print("[CHECK_ONLY] Clearance passed; exiting without motion.", flush=True)
            return

        ekf_start = node.ekf
        raw_start = node.raw_odom
        stamp = node.get_clock().now().to_msg()
        path = build_local_path(local_pts, ekf_start[0], ekf_start[1], ekf_start[2], stamp)
        goal_p = path.poses[-1].pose
        goal_yaw = quat_to_yaw(goal_p.orientation)

        goal_msg = FollowPath.Goal()
        goal_msg.path = path
        goal_msg.controller_id = 'FollowPath'
        goal_msg.goal_checker_id = 'general_goal_checker'

        t_send = time.monotonic()
        send_future = node.client.send_goal_async(goal_msg)
        while not send_future.done():
            rclpy.spin_once(node, timeout_sec=0.02)
            assert (time.monotonic() - t_send) < 5.0, "Goal accept timeout"
        goal_handle = send_future.result()
        assert goal_handle.accepted, "FollowPath goal rejected"

        res_future = goal_handle.get_result_async()
        status_str = 'UNKNOWN'
        while not res_future.done():
            rclpy.spin_once(node, timeout_sec=0.02)
            if (time.monotonic() - t_send) > args.timeout:
                status_str = 'TIMEOUT_CANCELED'
                cancel_fut = goal_handle.cancel_goal_async()
                while not cancel_fut.done():
                    rclpy.spin_once(node, timeout_sec=0.02)
                break
        if res_future.done():
            st = res_future.result().status
            status_str = {4: 'SUCCEEDED', 5: 'CANCELED', 6: 'ABORTED'}.get(st, f'STATUS_{st}')

        node.send_zero()
        node.spin_for(1.0)
        ekf_end = node.ekf
        raw_end = node.raw_odom

        def rel_in_start(start, end):
            dx = end[0] - start[0]
            dy = end[1] - start[1]
            cs, ss = math.cos(start[2]), math.sin(start[2])
            return (cs * dx + ss * dy, -ss * dx + cs * dy, math.degrees(wrap_angle(end[2] - start[2])))

        target_rel = rel_in_start(ekf_start, (goal_p.position.x, goal_p.position.y, goal_yaw))
        ekf_rel = rel_in_start(ekf_start, ekf_end)
        raw_rel = rel_in_start(raw_start, raw_end)
        pos_err_mm = math.hypot(goal_p.position.x - ekf_end[0], goal_p.position.y - ekf_end[1]) * 1000.0
        yaw_err_deg = abs(math.degrees(wrap_angle(goal_yaw - ekf_end[2])))

        res = {
            'mode': args.mode,
            'sign': args.sign,
            'length_m': args.length,
            'width_m': args.width,
            'radius_m': args.radius,
            'min_approach_dist_m': round(min_approach, 4),
            'min_overall_dist_m': round(min_overall, 4),
            'status': status_str,
            'elapsed_s': round(time.monotonic() - t_send, 2),
            'target_rel_body': [round(target_rel[0], 4), round(target_rel[1], 4), round(target_rel[2], 3)],
            'ekf_rel_body': [round(ekf_rel[0], 4), round(ekf_rel[1], 4), round(ekf_rel[2], 3)],
            'raw_odom_rel_body': [round(raw_rel[0], 4), round(raw_rel[1], 4), round(raw_rel[2], 3)],
            'ekf_endpoint_err_mm': round(pos_err_mm, 2),
            'ekf_yaw_err_deg': round(yaw_err_deg, 3),
            'detected_obstacle_body_bbox': obs_bbox,
            'ref_local_xyyaw': [[round(x, 5), round(y, 5), round(yaw, 5)] for x, y, yaw in local_pts],
        }
        with open(args.out, 'w', encoding='utf-8') as f:
            json.dump(res, f, indent=2)
        summary = {k: v for k, v in res.items() if k != 'ref_local_xyyaw'}
        print(json.dumps(summary, indent=2), flush=True)
    finally:
        node.send_zero()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
