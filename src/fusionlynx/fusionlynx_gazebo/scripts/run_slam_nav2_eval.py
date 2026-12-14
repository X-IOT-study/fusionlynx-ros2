#!/usr/bin/env python3
"""FusionLynx Gazebo SLAM + 2D Occupancy Grid + Nav2 Autonomous Navigation Runner & Evaluator."""

import argparse
import json
import math
import sys
import time
from pathlib import Path
from typing import Dict, List, Optional, Tuple

import numpy as np

from fusionlynx_gazebo.eval_core import (
    _round_opt,
    compute_se2_rpe,
    compute_synced_ate,
    lio_pose_to_base_in_cam,
    occupancy_grid_to_pgm_and_yaml,
    quat_from_yaw,
    recompute_from_saved_dir,
    render_eval_figure,
    se2_relative_to_origin,
    yaw_from_quat,
)


def _create_evaluator_class():
    import rclpy
    import tf2_ros
    from action_msgs.msg import GoalStatus
    from geometry_msgs.msg import PoseStamped, Twist
    from nav2_msgs.action import NavigateToPose
    from nav_msgs.msg import OccupancyGrid, Odometry
    from rclpy.action import ActionClient
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import PointCloud2
    from visualization_msgs.msg import Marker, MarkerArray

    class SlamNav2Evaluator(Node):
        def __init__(self, out_dir: Path, use_sim_time: bool = True):
            super().__init__(
                "fusionlynx_slam_nav2_evaluator",
                parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, use_sim_time)],
            )
            self.out_dir = out_dir
            self.out_dir.mkdir(parents=True, exist_ok=True)

            self.gt = None
            self.fused = None
            self.wheel = None
            self.lio = None
            self.gt_origin: Optional[Tuple[float, float, float]] = None
            self.lio_base_origin: Optional[Tuple[float, float, float]] = None
            self.lidar_to_base_xy: Optional[Tuple[float, float]] = None
            self.lidar_to_base_yaw: Optional[float] = None

            self.grid_cells = 0
            self.grid_known = 0
            self.grid_free = 0
            self.grid_occupied = 0
            self.grid_msgs = 0
            self.last_grid_msg = None
            self.cloud_points = 0

            self.gt_traj: List[Tuple[float, float, float, float]] = []
            self.fused_traj: List[Tuple[float, float, float, float]] = []
            self.wheel_traj: List[Tuple[float, float, float, float]] = []
            self.lio_traj: List[Tuple[float, float, float, float]] = []
            self.nav_results: List[Dict] = []

            self.create_subscription(Odometry, "/sim/ground_truth/odom", self._gt_cb, 30)
            self.create_subscription(Odometry, "/odom", self._fused_cb, 30)
            self.create_subscription(Odometry, "/motioncore/wheel_odom", self._wheel_cb, 30)
            self.create_subscription(Odometry, "/fast_lio/odom", self._lio_cb, 30)

            map_qos = QoSProfile(
                depth=1,
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
            )
            self.create_subscription(OccupancyGrid, "/rtabmap/map", self._grid_cb, map_qos)
            self.create_subscription(PointCloud2, "/rtabmap/cloud_map", self._cloud_cb, map_qos)

            self.cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)
            self.marker_pub = self.create_publisher(MarkerArray, "/fusionlynx/nav2_goal_markers", map_qos)
            self.nav_client = ActionClient(self, NavigateToPose, "navigate_to_pose")
            self.tf_buffer = tf2_ros.Buffer()
            self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        @staticmethod
        def _stamp_sec(stamp) -> Optional[float]:
            t = stamp.sec + stamp.nanosec * 1e-9
            return t if t > 0.0 else None

        def _try_resolve_lidar_to_base_tf(self) -> bool:
            if self.lidar_to_base_xy is not None:
                return True
            try:
                tf = self.tf_buffer.lookup_transform("lidar_link", "base_link", rclpy.time.Time())
                self.lidar_to_base_xy = (float(tf.transform.translation.x), float(tf.transform.translation.y))
                self.lidar_to_base_yaw = yaw_from_quat(tf.transform.rotation)
                return True
            except Exception:
                return False

        def _gt_cb(self, msg):
            self.gt = msg
            t = self._stamp_sec(msg.header.stamp)
            if t is None:
                return
            x, y = msg.pose.pose.position.x, msg.pose.pose.position.y
            yaw = yaw_from_quat(msg.pose.pose.orientation)
            if self.gt_origin is None:
                self.gt_origin = (x, y, yaw)
            gx, gy, gyaw = se2_relative_to_origin(x, y, yaw, self.gt_origin)
            self.gt_traj.append((t, gx, gy, gyaw))

        def _fused_cb(self, msg):
            self.fused = msg
            t = self._stamp_sec(msg.header.stamp)
            if t is not None:
                self.fused_traj.append(
                    (t, msg.pose.pose.position.x, msg.pose.pose.position.y, yaw_from_quat(msg.pose.pose.orientation))
                )

        def _wheel_cb(self, msg):
            self.wheel = msg
            t = self._stamp_sec(msg.header.stamp)
            if t is not None:
                self.wheel_traj.append(
                    (t, msg.pose.pose.position.x, msg.pose.pose.position.y, yaw_from_quat(msg.pose.pose.orientation))
                )

        def _lio_cb(self, msg):
            self.lio = msg
            t = self._stamp_sec(msg.header.stamp)
            if t is None or not self._try_resolve_lidar_to_base_tf():
                return
            bx, by, byaw = lio_pose_to_base_in_cam(
                msg.pose.pose.position.x,
                msg.pose.pose.position.y,
                yaw_from_quat(msg.pose.pose.orientation),
                self.lidar_to_base_xy,
                self.lidar_to_base_yaw,
            )
            if self.lio_base_origin is None:
                self.lio_base_origin = (bx, by, byaw)
            ax, ay, ayaw = se2_relative_to_origin(bx, by, byaw, self.lio_base_origin)
            self.lio_traj.append((t, ax, ay, ayaw))

        def _grid_cb(self, msg):
            self.grid_msgs += 1
            self.last_grid_msg = msg
            data = np.asarray(msg.data, dtype=np.int8)
            self.grid_cells = int(data.size)
            self.grid_known = int(np.count_nonzero(data >= 0))
            self.grid_free = int(np.count_nonzero((data >= 0) & (data < 50)))
            self.grid_occupied = int(np.count_nonzero(data >= 50))

        def _cloud_cb(self, msg):
            self.cloud_points = int(msg.width * msg.height)

        def publish_waypoint_markers(self, waypoints, states):
            arr = MarkerArray()
            now = self.get_clock().now().to_msg()
            palette = {
                "done": (0.15, 0.92, 0.45, " OK"),
                "active": (1.0, 0.68, 0.05, " *"),
                "failed": (0.92, 0.20, 0.20, " FAIL"),
                "pending": (0.0, 0.85, 1.0, ""),
            }
            for idx, (_label, wx, wy, _wyaw) in enumerate(waypoints):
                r, g, b, suffix = palette.get(states[idx], palette["pending"])
                cyl = Marker()
                cyl.header.frame_id, cyl.header.stamp = "map", now
                cyl.ns, cyl.id, cyl.type, cyl.action = "nav2_goals", idx * 2, Marker.CYLINDER, Marker.ADD
                cyl.pose.position.x, cyl.pose.position.y, cyl.pose.position.z = float(wx), float(wy), 0.05
                cyl.pose.orientation.w = 1.0
                cyl.scale.x, cyl.scale.y, cyl.scale.z = 0.48, 0.48, 0.08
                cyl.color.r, cyl.color.g, cyl.color.b, cyl.color.a = r, g, b, 0.88
                arr.markers.append(cyl)

                txt = Marker()
                txt.header.frame_id, txt.header.stamp = "map", now
                txt.ns, txt.id, txt.type, txt.action = "nav2_goal_labels", idx * 2 + 1, Marker.TEXT_VIEW_FACING, Marker.ADD
                txt.pose.position.x, txt.pose.position.y, txt.pose.position.z = float(wx), float(wy), 0.85
                txt.pose.orientation.w = 1.0
                txt.scale.z = 0.38
                txt.color.r, txt.color.g, txt.color.b, txt.color.a = r, g, b, 1.0
                txt.text = f"G{idx + 1}{suffix}"
                arr.markers.append(txt)
            self.marker_pub.publish(arr)

        def save_persistent_2d_map(self) -> Optional[str]:
            if self.last_grid_msg is None:
                return None
            msg = self.last_grid_msg
            w, h = int(msg.info.width), int(msg.info.height)
            if w <= 0 or h <= 0 or len(msg.data) != w * h:
                return None
            map_dir = self.out_dir / "persistent_map"
            map_dir.mkdir(parents=True, exist_ok=True)
            pgm_bytes, yaml_text = occupancy_grid_to_pgm_and_yaml(
                msg.data,
                w,
                h,
                msg.info.resolution,
                msg.info.origin.position.x,
                msg.info.origin.position.y,
                yaw_from_quat(msg.info.origin.orientation),
                map_name="warehouse_lab_map",
            )
            (map_dir / "warehouse_lab_map.pgm").write_bytes(pgm_bytes)
            yaml_path = map_dir / "warehouse_lab_map.yaml"
            yaml_path.write_text(yaml_text, encoding="utf-8")
            print(f"  Saved persistent 2D map: {yaml_path} ({w}x{h})")
            return "persistent_map/warehouse_lab_map.yaml"

        def has_tf(self, parent: str, child: str) -> bool:
            try:
                self.tf_buffer.lookup_transform(parent, child, rclpy.time.Time())
                return True
            except Exception:
                return False

        def lookup_map_base_xy(self) -> Optional[Tuple[float, float]]:
            try:
                tf = self.tf_buffer.lookup_transform("map", "base_link", rclpy.time.Time())
                return float(tf.transform.translation.x), float(tf.transform.translation.y)
            except Exception:
                return None

        def spin_for(self, sec: float):
            end = time.monotonic() + sec
            while time.monotonic() < end:
                rclpy.spin_once(self, timeout_sec=0.05)

        def _publish_cmd_for(self, msg: Twist, sim_duration: float, rate_hz: float = 20.0):
            """Publish cmd_vel for sim_duration seconds of ROS clock (with wall-clock fallback)."""
            period = 1.0 / rate_hz
            sim_start = self.get_clock().now().nanoseconds * 1e-9
            wall_deadline = time.monotonic() + max(sim_duration * 4.0, sim_duration + 4.0)
            next_pub = 0.0
            while time.monotonic() < wall_deadline:
                now_wall = time.monotonic()
                now_sim = self.get_clock().now().nanoseconds * 1e-9
                if sim_start > 0.0 and now_sim > 0.0 and (now_sim - sim_start) >= sim_duration:
                    break
                if now_wall >= next_pub:
                    self.cmd_pub.publish(msg)
                    next_pub = now_wall + period
                rclpy.spin_once(self, timeout_sec=0.02)

        def wait_ready(self, timeout: float = 40.0) -> bool:
            print("[Phase 0] Waiting for Gazebo GT, Wheel Odom, FAST-LIO, Fused /odom, /rtabmap/map, TF, and Nav2...")
            end = time.monotonic() + timeout
            while time.monotonic() < end:
                rclpy.spin_once(self, timeout_sec=0.1)
                nav_ready = self.nav_client.wait_for_server(timeout_sec=0.1)
                tf_ready = self._try_resolve_lidar_to_base_tf() and self.has_tf("odom", "base_link")
                if self.gt and self.fused and self.lio and self.wheel and self.grid_msgs > 0 and nav_ready and tf_ready:
                    print(
                        f"  Ready! GridMap={self.grid_cells} cells (known={self.grid_known}, occ={self.grid_occupied}), "
                        f"RTABMapCloud={self.cloud_points} pts, Nav2=ACTIVE"
                    )
                    return True
            print(
                f"  Timeout state: gt={self.gt is not None}, wheel={self.wheel is not None}, "
                f"fused={self.fused is not None}, lio={self.lio is not None}, "
                f"grid_msgs={self.grid_msgs}, lidar_tf={self.lidar_to_base_xy is not None}, "
                f"odom_tf={self.has_tf('odom', 'base_link')}, nav2={self.nav_client.server_is_ready()}"
            )
            return False

        def initial_mapping_sweep(self):
            print("\n[Phase 1] Sim-time initial 360-deg + forward mapping sweep...")
            tw_fwd = Twist()
            tw_fwd.linear.x = 0.35
            self._publish_cmd_for(tw_fwd, 1.4)
            tw_spin = Twist()
            tw_spin.angular.z = 0.90
            self._publish_cmd_for(tw_spin, 3.6)
            self._publish_cmd_for(Twist(), 0.6)
            print(f"  Sweep complete: GridMap known={self.grid_known} cells, RTABMapCloud={self.cloud_points} pts")

        def navigate_to(self, label: str, x: float, y: float, yaw: float, timeout: float = 30.0) -> bool:
            print(f"\n[Nav2 Goal] {label}: target=({x:+.2f}, {y:+.2f}, yaw={math.degrees(yaw):+.0f}deg)")
            goal = NavigateToPose.Goal()
            goal.pose = PoseStamped()
            goal.pose.header.frame_id = "map"
            goal.pose.header.stamp = self.get_clock().now().to_msg()
            goal.pose.pose.position.x, goal.pose.pose.position.y = float(x), float(y)
            qx, qy, qz, qw = quat_from_yaw(yaw)
            goal.pose.pose.orientation.x, goal.pose.pose.orientation.y = qx, qy
            goal.pose.pose.orientation.z, goal.pose.pose.orientation.w = qz, qw

            send_future = self.nav_client.send_goal_async(goal)
            t_start = time.monotonic()
            while not send_future.done() and time.monotonic() - t_start < 10.0:
                rclpy.spin_once(self, timeout_sec=0.05)

            if not send_future.done():
                print("  ERROR: Goal send timed out.")
                self.nav_results.append({"label": label, "target": [x, y], "success": False, "reason": "send_timeout"})
                return False

            goal_handle = send_future.result()
            if goal_handle is None or not goal_handle.accepted:
                print("  ERROR: Goal rejected by Nav2.")
                self.nav_results.append({"label": label, "target": [x, y], "success": False, "reason": "rejected"})
                return False

            result_future = goal_handle.get_result_async()
            last_log = time.monotonic()
            while not result_future.done() and time.monotonic() - t_start < timeout:
                rclpy.spin_once(self, timeout_sec=0.05)
                now = time.monotonic()
                if now - last_log >= 1.5 and self.gt and self.fused and self.gt_origin is not None:
                    last_log = now
                    gx, gy, _ = se2_relative_to_origin(
                        self.gt.pose.pose.position.x,
                        self.gt.pose.pose.position.y,
                        yaw_from_quat(self.gt.pose.pose.orientation),
                        self.gt_origin,
                    )
                    fx, fy = self.fused.pose.pose.position.x, self.fused.pose.pose.position.y
                    map_xy = self.lookup_map_base_xy()
                    mx, my = map_xy if map_xy is not None else (fx, fy)
                    print(
                        f"  t={now - t_start:4.1f}s | Fused=({fx:+5.2f},{fy:+5.2f}) | Rem={math.hypot(x - mx, y - my):4.2f}m "
                        f"| AsyncDiff={math.hypot(fx - gx, fy - gy) * 100.0:4.2f}cm "
                        f"| GridKnown={self.grid_known} | RTABMapPts={self.cloud_points}"
                    )

            if not result_future.done():
                print("  WARN: Goal timed out, canceling...")
                goal_handle.cancel_goal_async()
                self.spin_for(0.5)
                self.nav_results.append({"label": label, "target": [x, y], "success": False, "reason": "timeout"})
                return False

            ok = result_future.result().status == GoalStatus.STATUS_SUCCEEDED
            elapsed = round(time.monotonic() - t_start, 2)
            print(f"  Result: {'SUCCEEDED' if ok else 'FAILED'} in {elapsed:.1f}s")
            self.nav_results.append({"label": label, "target": [x, y], "success": ok, "elapsed_s": elapsed})
            return ok

        def compute_and_plot(self) -> Dict:
            def _to_arr(rows):
                return np.asarray(rows, dtype=np.float64) if rows else np.zeros((0, 4), dtype=np.float64)

            gt_arr = _to_arr(self.gt_traj)
            fused_arr = _to_arr(self.fused_traj)
            wheel_arr = _to_arr(self.wheel_traj)
            lio_arr = _to_arr(self.lio_traj)

            t0 = float(np.min(gt_arr[:, 0])) if len(gt_arr) else 0.0
            for arr in (gt_arr, fused_arr, wheel_arr, lio_arr):
                if len(arr):
                    arr[:, 0] -= t0

            diffs = np.diff(gt_arr[:, 1:3], axis=0) if len(gt_arr) >= 2 else np.zeros((0, 2))
            path_len = float(np.sum(np.hypot(diffs[:, 0], diffs[:, 1]))) if len(diffs) else 0.0

            fused_err_arr, (f_rmse, f_mean, f_max) = compute_synced_ate(fused_arr, gt_arr)
            wheel_err_arr, (w_rmse, _wm, _wx) = compute_synced_ate(wheel_arr, gt_arr)
            lio_err_arr, (l_rmse, _lm, _lx) = compute_synced_ate(lio_arr, gt_arr)
            rpe_rmse = compute_se2_rpe(fused_arr, gt_arr, delta_t=1.0)

            saved_map_rel = self.save_persistent_2d_map()
            metrics = {
                "scene": "warehouse_lab",
                "path_length_m": round(path_len, 3),
                "nav2_goals_succeeded": sum(1 for r in self.nav_results if r["success"]),
                "nav2_goals_total": len(self.nav_results),
                "nav2_goals": self.nav_results,
                "fused_ate_rmse_m": _round_opt(f_rmse),
                "fused_ate_mean_m": _round_opt(f_mean),
                "fused_ate_max_m": _round_opt(f_max),
                "fused_rpe_rmse_m": _round_opt(rpe_rmse),
                "wheel_ate_rmse_m": _round_opt(w_rmse),
                "fast_lio_ate_rmse_m": _round_opt(l_rmse),
                "ate_alignment": "header_stamp_interpolated",
                "rpe_method": "se2_body_1s_overlap",
                "grid_map_cells": self.grid_cells,
                "grid_map_known_cells": self.grid_known,
                "grid_map_free_cells": self.grid_free,
                "grid_map_occupied_cells": self.grid_occupied,
                "rtabmap_3d_points": self.cloud_points,
                "persistent_map_yaml": saved_map_rel,
                "tf_map_to_odom": self.has_tf("map", "odom"),
                "tf_odom_to_base_link": self.has_tf("odom", "base_link"),
            }
            (self.out_dir / "slam_metrics.json").write_text(json.dumps(metrics, indent=2), encoding="utf-8")
            np.savez(
                self.out_dir / "trajectories.npz",
                gt=gt_arr,
                fused=fused_arr,
                wheel=wheel_arr,
                lio=lio_arr,
                fused_errs=fused_err_arr,
                wheel_errs=wheel_err_arr,
                lio_errs=lio_err_arr,
            )
            pdf_path, png_path = render_eval_figure(
                self.out_dir, gt_arr, fused_arr, wheel_arr, lio_arr,
                fused_err_arr, wheel_err_arr, lio_err_arr,
                self.nav_results, w_rmse, l_rmse, f_rmse, rpe_rmse,
            )
            print("\n" + "=" * 72)
            print("FUSIONLYNX WAREHOUSE SLAM + GRIDMAP + NAV2 SUMMARY")
            print("=" * 72)
            for k, v in metrics.items():
                if k != "nav2_goals":
                    print(f"  {k:24s}: {v}")
            print(f"  PDF Figure              : {pdf_path}")
            print(f"  PNG Card (1920x1080)    : {png_path}")
            print("=" * 72)
            return metrics

    return SlamNav2Evaluator


ROUTES = {
    "default": [
        ("G1: North Center", 0.0, 2.4, 0.0),
        ("G2: North-East Mid", 3.2, 2.4, 0.0),
        ("G3: North-East Bay", 6.4, 2.4, -1.57),
        ("G4: South-East Bay", 6.4, -2.4, 3.14),
        ("G5: South-East Mid", 3.2, -2.4, 3.14),
        ("G6: South-West Mid", -3.2, -2.4, 3.14),
        ("G7: South-West Bay", -6.2, -2.4, 1.57),
        ("G8: North-West Bay", -6.2, 2.4, 0.0),
        ("G9: North-West Mid", -2.5, 2.4, -0.52),
        ("G10: Return Home", 0.0, 0.0, 0.0),
    ],
    "full_coverage": [
        ("G01: NE Entry Hub", 1.2, 2.9, 1.57),
        ("G02: NE Behind-Rack Start", 1.4, 6.6, 0.0),
        ("G03: NE Corner Bay", 7.8, 6.5, 3.14),
        ("G04: NE Behind-Rack Exit", 1.45, 6.0, -1.57),
        ("G05: East Inner Bay", 1.50, 2.2, 0.0),
        ("G06: East Flank North", 6.5, 2.4, -1.57),
        ("G07: East Flank South", 6.5, -2.4, 0.0),
        ("G08: SE Outer Passage", 8.95, -2.6, -1.57),
        ("G09: SE Corner Bay", 8.95, -6.5, 3.14),
        ("G10: South Center East", 1.4, -6.5, 1.57),
        ("G11: South Center Hub", 0.0, -2.8, -2.10),
        ("G12: SW Behind-Rack Start", -1.4, -6.6, 3.14),
        ("G13: SW Corner Bay", -7.8, -6.5, 0.0),
        ("G14: SW Behind-Rack Exit", -1.45, -6.0, 1.57),
        ("G15: West Inner Bay", -1.50, -2.2, 3.14),
        ("G16: West Flank South", -6.46, -2.4, 1.57),
        ("G17: West Flank North", -6.46, 2.4, 3.14),
        ("G18: NW Outer Passage", -8.95, 2.6, 1.57),
        ("G19: NW Corner Bay", -8.95, 6.5, 0.0),
        ("G20: NW Behind-Rack Exit", -1.4, 6.5, -1.57),
        ("G21: Return Home Closure", 0.0, 0.0, 0.0),
    ],
}


def parse_cli_args(argv: List[str]):
    parser = argparse.ArgumentParser(description="Run or recompute FusionLynx Gazebo SLAM + Nav2 evaluation.")
    parser.add_argument("out_dir", nargs="?", default="/tmp/fusionlynx_slam_eval", help="Output directory.")
    parser.add_argument("--recompute", action="store_true", help="Offline recomputation from trajectories.npz.")
    parser.add_argument(
        "--route",
        choices=sorted(ROUTES.keys()),
        default="full_coverage",
        help="Waypoint route preset (default: full_coverage).",
    )
    parser.add_argument(
        "--goal-timeout",
        type=float,
        default=35.0,
        help="Per-waypoint Nav2 timeout in seconds (default: 35.0).",
    )
    return parser.parse_args(argv)


def main():
    try:
        from rclpy.utilities import remove_ros_args

        clean_argv = remove_ros_args(sys.argv)[1:]
    except ImportError:
        clean_argv = sys.argv[1:]

    args = parse_cli_args(clean_argv)
    out_dir = Path(args.out_dir)

    if args.recompute:
        print(json.dumps(recompute_from_saved_dir(out_dir), indent=2))
        return 0

    import rclpy

    rclpy.init(args=sys.argv)
    node = _create_evaluator_class()(out_dir, use_sim_time=True)
    try:
        if not node.wait_ready(timeout=40.0):
            return 1
        node.initial_mapping_sweep()

        waypoints = ROUTES[args.route]
        states = ["pending"] * len(waypoints)
        node.publish_waypoint_markers(waypoints, states)
        for idx, (label, wx, wy, wyaw) in enumerate(waypoints):
            states[idx] = "active"
            node.publish_waypoint_markers(waypoints, states)
            ok = node.navigate_to(label, wx, wy, wyaw, timeout=float(args.goal_timeout))
            states[idx] = "done" if ok else "failed"
            node.publish_waypoint_markers(waypoints, states)
            node.spin_for(0.4)

        node.spin_for(2.5)
        metrics = node.compute_and_plot()
        return 0 if metrics["nav2_goals_succeeded"] == metrics["nav2_goals_total"] else 1
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
