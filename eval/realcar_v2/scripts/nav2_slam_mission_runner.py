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
from nav_msgs.msg import Odometry
from nav2_msgs.action import ComputePathToPose, NavigateToPose
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener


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


def path_length(path_msg) -> float:
    pts = path_msg.poses
    total = 0.0
    for i in range(1, len(pts)):
        total += math.hypot(
            pts[i].pose.position.x - pts[i - 1].pose.position.x,
            pts[i].pose.position.y - pts[i - 1].pose.position.y,
        )
    return total


def parse_goals(goals_str: str):
    out = []
    for item in goals_str.split(';'):
        item = item.strip()
        if not item:
            continue
        parts = [float(p.strip()) for p in item.split(',')]
        if len(parts) != 3:
            raise ValueError(f"Expected x,y,yaw_deg got: {item}")
        out.append((parts[0], parts[1], math.radians(parts[2])))
    if not out:
        raise ValueError("No goals specified")
    return out


class SlamMissionRunner(Node):
    def __init__(self):
        super().__init__('nav2_slam_mission_runner')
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
        self.plan_client = ActionClient(self, ComputePathToPose, '/compute_path_to_pose')
        self.nav_client = ActionClient(self, NavigateToPose, '/navigate_to_pose')
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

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

    def lookup_map_pose(self):
        tr = self.tf_buffer.lookup_transform('map', 'base_link', rclpy.time.Time())
        t = tr.transform.translation
        r = tr.transform.rotation
        return (float(t.x), float(t.y), quat_to_yaw(r))

    def send_zero(self):
        z = Twist()
        for _ in range(5):
            self.stop_pub.publish(z)
            self.spin_for(0.03)

    def compute_path(self, start_pose, goal_pose):
        g = ComputePathToPose.Goal()
        g.start = start_pose
        g.goal = goal_pose
        g.planner_id = 'GridBased'
        g.use_start = True
        fut = self.plan_client.send_goal_async(g)
        t0 = time.monotonic()
        while not fut.done():
            rclpy.spin_once(self, timeout_sec=0.02)
            assert (time.monotonic() - t0) < 5.0, "ComputePathToPose accept timeout"
        gh = fut.result()
        assert gh.accepted, "ComputePathToPose rejected"
        rfut = gh.get_result_async()
        while not rfut.done():
            rclpy.spin_once(self, timeout_sec=0.02)
            assert (time.monotonic() - t0) < 8.0, "ComputePathToPose result timeout"
        res = rfut.result()
        return res.status, res.result.path

    def navigate_to(self, goal_pose, timeout_s: float):
        g = NavigateToPose.Goal()
        g.pose = goal_pose
        t0 = time.monotonic()
        fut = self.nav_client.send_goal_async(g)
        while not fut.done():
            rclpy.spin_once(self, timeout_sec=0.02)
            assert (time.monotonic() - t0) < 5.0, "NavigateToPose accept timeout"
        gh = fut.result()
        assert gh.accepted, "NavigateToPose rejected"
        rfut = gh.get_result_async()
        status_str = 'UNKNOWN'
        while not rfut.done():
            rclpy.spin_once(self, timeout_sec=0.02)
            if (time.monotonic() - t0) > timeout_s:
                status_str = 'TIMEOUT_CANCELED'
                cfut = gh.cancel_goal_async()
                while not cfut.done():
                    rclpy.spin_once(self, timeout_sec=0.02)
                break
        if rfut.done():
            st = rfut.result().status
            status_str = {4: 'SUCCEEDED', 5: 'CANCELED', 6: 'ABORTED'}.get(st, f'STATUS_{st}')
        return status_str, time.monotonic() - t0


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--goals', required=True, help='Semicolon-separated x,y,yaw_deg goals')
    parser.add_argument('--absolute', action='store_true', help='Interpret goals as absolute map-frame poses')
    parser.add_argument('--plan-only', action='store_true', help='Only test ComputePathToPose without moving')
    parser.add_argument('--max-path-len', type=float, default=3.5)
    parser.add_argument('--timeout', type=float, default=25.0)
    parser.add_argument('--out', default='/home/yee/leap_v2_diag/last_slam_mission.json')
    args = parser.parse_args()

    goals_parsed = parse_goals(args.goals)
    rclpy.init()
    node = SlamMissionRunner()
    try:
        assert node.plan_client.wait_for_server(timeout_sec=8.0), "/compute_path_to_pose unavailable"
        assert node.nav_client.wait_for_server(timeout_sec=8.0), "/navigate_to_pose unavailable"

        t0 = time.monotonic()
        slam_start = None
        while (time.monotonic() - t0) < 8.0:
            rclpy.spin_once(node, timeout_sec=0.05)
            if node.ekf is not None and node.raw_odom is not None and node.scan is not None:
                try:
                    slam_start = node.lookup_map_pose()
                    break
                except Exception:
                    pass
        assert node.ekf is not None and node.raw_odom is not None and slam_start is not None, "Missing EKF/odom/map TF"
        node.spin_for(0.6)
        slam_start = node.lookup_map_pose()

        # Convert goals to absolute map-frame poses
        abs_goals = []
        if args.absolute:
            abs_goals = goals_parsed
        else:
            c0, s0 = math.cos(slam_start[2]), math.sin(slam_start[2])
            for gx, gy, gyaw in goals_parsed:
                abs_goals.append((
                    slam_start[0] + c0 * gx - s0 * gy,
                    slam_start[1] + s0 * gx + c0 * gy,
                    wrap_angle(slam_start[2] + gyaw),
                ))

        if args.plan_only:
            plan_report = []
            prev_pose = slam_start
            all_ok = True
            for idx, (gx, gy, gyaw) in enumerate(abs_goals):
                stamp = node.get_clock().now().to_msg()
                sp = make_pose(prev_pose[0], prev_pose[1], prev_pose[2], 'map', stamp)
                gp = make_pose(gx, gy, gyaw, 'map', stamp)
                st, path = node.compute_path(sp, gp)
                plen = path_length(path) if path else 0.0
                npts = len(path.poses) if path else 0
                ok = (st == 4 and npts >= 2 and math.isfinite(plen) and plen <= args.max_path_len)
                if not ok:
                    all_ok = False
                plan_report.append({
                    'wp': idx + 1,
                    'start_map': [round(prev_pose[0], 3), round(prev_pose[1], 3), round(math.degrees(prev_pose[2]), 1)],
                    'goal_map': [round(gx, 3), round(gy, 3), round(math.degrees(gyaw), 1)],
                    'plan_status': st,
                    'npts': npts,
                    'path_len_m': round(plen, 3),
                    'ok': ok,
                })
                prev_pose = (gx, gy, gyaw)
            print(json.dumps({'plan_only': True, 'all_ok': all_ok, 'waypoints': plan_report}, indent=2), flush=True)
            sys.exit(0 if all_ok else 2)

        wp_results = []
        overall_ok = True
        for idx, (gx, gy, gyaw) in enumerate(abs_goals):
            wp_slam_start = node.lookup_map_pose()
            wp_ekf_start = node.ekf
            wp_raw_start = node.raw_odom
            stamp = node.get_clock().now().to_msg()
            sp = make_pose(wp_slam_start[0], wp_slam_start[1], wp_slam_start[2], 'map', stamp)
            gp = make_pose(gx, gy, gyaw, 'map', stamp)
            st_p, path = node.compute_path(sp, gp)
            plen = path_length(path) if path else 0.0
            npts = len(path.poses) if path else 0
            if st_p != 4 or npts < 2 or not math.isfinite(plen) or plen > args.max_path_len:
                print(f"[ABORT] WP {idx+1} ComputePathToPose failed: st={st_p} npts={npts} len={plen:.3f}", file=sys.stderr, flush=True)
                overall_ok = False
                wp_results.append({'wp': idx + 1, 'status': 'PLAN_FAILED', 'npts': npts, 'path_len_m': round(plen, 3)})
                break

            print(f"[WP {idx+1}/{len(abs_goals)}] Plan OK ({npts} pts, {plen:.3f} m) -> goal=({gx:.3f}, {gy:.3f}, {math.degrees(gyaw):.1f}d)", flush=True)
            nav_status, elapsed = node.navigate_to(gp, args.timeout)
            node.send_zero()
            node.spin_for(1.0)
            wp_slam_end = node.lookup_map_pose()
            wp_ekf_end = node.ekf
            wp_raw_end = node.raw_odom

            err_mm = math.hypot(gx - wp_slam_end[0], gy - wp_slam_end[1]) * 1000.0
            yaw_err_deg = abs(math.degrees(wrap_angle(gyaw - wp_slam_end[2])))
            wp_results.append({
                'wp': idx + 1,
                'goal_map': [round(gx, 4), round(gy, 4), round(math.degrees(gyaw), 3)],
                'plan_pts': npts,
                'plan_len_m': round(plen, 3),
                'status': nav_status,
                'elapsed_s': round(elapsed, 2),
                'slam_start_map': [round(wp_slam_start[0], 4), round(wp_slam_start[1], 4), round(math.degrees(wp_slam_start[2]), 3)],
                'slam_end_map': [round(wp_slam_end[0], 4), round(wp_slam_end[1], 4), round(math.degrees(wp_slam_end[2]), 3)],
                'ekf_start': [round(wp_ekf_start[0], 4), round(wp_ekf_start[1], 4), round(math.degrees(wp_ekf_start[2]), 3)],
                'ekf_end': [round(wp_ekf_end[0], 4), round(wp_ekf_end[1], 4), round(math.degrees(wp_ekf_end[2]), 3)],
                'raw_odom_start': [round(wp_raw_start[0], 4), round(wp_raw_start[1], 4), round(math.degrees(wp_raw_start[2]), 3)],
                'raw_odom_end': [round(wp_raw_end[0], 4), round(wp_raw_end[1], 4), round(math.degrees(wp_raw_end[2]), 3)],
                'slam_endpoint_err_mm': round(err_mm, 2),
                'slam_yaw_err_deg': round(yaw_err_deg, 3),
            })
            if nav_status != 'SUCCEEDED':
                overall_ok = False
                break

        report = {
            'absolute': args.absolute,
            'all_succeeded': overall_ok,
            'slam_mission_start': [round(slam_start[0], 4), round(slam_start[1], 4), round(math.degrees(slam_start[2]), 3)],
            'waypoints': wp_results,
        }
        with open(args.out, 'w', encoding='utf-8') as f:
            json.dump(report, f, indent=2)
        print(json.dumps(report, indent=2), flush=True)
        sys.exit(0 if overall_ok else 1)
    finally:
        node.send_zero()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
