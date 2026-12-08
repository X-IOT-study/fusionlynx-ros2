#!/usr/bin/env python3
"""FusionLynx Gazebo Fused-SLAM + 2D Occupancy Grid + Nav2 Autonomous Navigation Runner & Evaluator.

Phase 1: Brief initial spin/scan so RTAB-Map populates /rtabmap/map (2D occupancy grid) & /rtabmap/cloud_map.
Phase 2: Sends autonomous Nav2 NavigateToPose goals around warehouse_lab.world aisles.
Phase 3: Computes synchronized ATE/RPE metrics (Ground Truth vs Fused /odom vs FAST-LIO vs Wheel Odom)
         and exports top-journal (Nature / IEEE T-RO) publication-grade figures (PDF + 1920x1080 PNG).
"""

import json
import math
import os
import sys
import time
from pathlib import Path

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2
from visualization_msgs.msg import Marker, MarkerArray
import tf2_ros


def yaw_from_quat(q):
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def quat_from_yaw(yaw):
    return (0.0, 0.0, math.sin(yaw * 0.5), math.cos(yaw * 0.5))


class SlamNav2Evaluator(Node):
    def __init__(self, out_dir: Path):
        super().__init__("fusionlynx_slam_nav2_evaluator")
        self.out_dir = out_dir
        self.out_dir.mkdir(parents=True, exist_ok=True)

        self.gt = None
        self.fused = None
        self.wheel = None
        self.lio = None
        self.gt_origin = None

        self.grid_cells = 0
        self.grid_known = 0
        self.grid_free = 0
        self.grid_occupied = 0
        self.grid_msgs = 0
        self.last_grid_msg = None
        self.cloud_points = 0
        self.cloud_msgs = 0
        self.persistent_3d_points = 0

        # Synchronized trajectory logs: list of (t_rel, x, y, yaw)
        self.t0 = None
        self.gt_traj = []
        self.fused_traj = []
        self.wheel_traj = []
        self.lio_traj = []
        self.fused_errs = []
        self.wheel_errs = []
        self.lio_errs = []
        self.nav_results = []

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

        best_effort = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(PointCloud2, "/rtabmap/cloud_map", self._cloud_cb, best_effort)
        self.create_subscription(
            PointCloud2, "/fusionlynx/persistent_map_cloud", self._persistent_cloud_cb, map_qos
        )

        self.cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.marker_pub = self.create_publisher(MarkerArray, "/fusionlynx/nav2_goal_markers", map_qos)
        self.nav_client = ActionClient(self, NavigateToPose, "navigate_to_pose")
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        # Lidar-to-base yaw offset (+1.1693706 rad in fusionlynx_description) for aligning /fast_lio/odom
        self.lio_yaw_offset = 1.1693706

    def _rel_t(self, stamp):
        t = stamp.sec + stamp.nanosec * 1e-9
        if self.t0 is None and t > 0:
            self.t0 = t
        return (t - self.t0) if self.t0 is not None else 0.0

    def _gt_cb(self, msg):
        self.gt = msg
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        yaw = yaw_from_quat(msg.pose.pose.orientation)
        if self.gt_origin is None:
            self.gt_origin = (x, y, yaw)
        gx = x - self.gt_origin[0]
        gy = y - self.gt_origin[1]
        self.gt_traj.append((self._rel_t(msg.header.stamp), gx, gy, yaw))

    def _fused_cb(self, msg):
        self.fused = msg
        fx = msg.pose.pose.position.x
        fy = msg.pose.pose.position.y
        fyaw = yaw_from_quat(msg.pose.pose.orientation)
        t = self._rel_t(msg.header.stamp)
        self.fused_traj.append((t, fx, fy, fyaw))

    def _wheel_cb(self, msg):
        self.wheel = msg
        wx = msg.pose.pose.position.x
        wy = msg.pose.pose.position.y
        wyaw = yaw_from_quat(msg.pose.pose.orientation)
        t = self._rel_t(msg.header.stamp)
        self.wheel_traj.append((t, wx, wy, wyaw))

    def _lio_cb(self, msg):
        self.lio = msg
        # Rotate lidar-init frame back into base_link initial heading for direct trajectory comparison
        lx = msg.pose.pose.position.x
        ly = msg.pose.pose.position.y
        c, s = math.cos(self.lio_yaw_offset), math.sin(self.lio_yaw_offset)
        bx = c * lx - s * ly
        by = s * lx + c * ly
        byaw = yaw_from_quat(msg.pose.pose.orientation)
        t = self._rel_t(msg.header.stamp)
        self.lio_traj.append((t, bx, by, byaw))

    def _grid_cb(self, msg):
        self.grid_msgs += 1
        self.last_grid_msg = msg
        data = np.asarray(msg.data, dtype=np.int8)
        self.grid_cells = int(data.size)
        self.grid_known = int(np.count_nonzero(data >= 0))
        self.grid_free = int(np.count_nonzero((data >= 0) & (data < 50)))
        self.grid_occupied = int(np.count_nonzero(data >= 50))

    def _cloud_cb(self, msg):
        self.cloud_msgs += 1
        self.cloud_points = max(self.cloud_points, int(msg.width * msg.height))

    def _persistent_cloud_cb(self, msg):
        self.persistent_3d_points = max(self.persistent_3d_points, int(msg.width * msg.height))

    def publish_waypoint_markers(self, waypoints, states):
        arr = MarkerArray()
        now = self.get_clock().now().to_msg()
        for idx, (label, wx, wy, _wyaw) in enumerate(waypoints):
            state = states[idx]
            if state == "done":
                r, g, b = 0.15, 0.92, 0.45
            elif state == "active":
                r, g, b = 1.0, 0.68, 0.05
            else:
                r, g, b = 0.0, 0.85, 1.0

            cyl = Marker()
            cyl.header.frame_id = "map"
            cyl.header.stamp = now
            cyl.ns = "nav2_goals"
            cyl.id = idx * 2
            cyl.type = Marker.CYLINDER
            cyl.action = Marker.ADD
            cyl.pose.position.x = float(wx)
            cyl.pose.position.y = float(wy)
            cyl.pose.position.z = 0.05
            cyl.pose.orientation.w = 1.0
            cyl.scale.x = 0.48
            cyl.scale.y = 0.48
            cyl.scale.z = 0.08
            cyl.color.r, cyl.color.g, cyl.color.b, cyl.color.a = r, g, b, 0.88
            arr.markers.append(cyl)

            txt = Marker()
            txt.header.frame_id = "map"
            txt.header.stamp = now
            txt.ns = "nav2_goal_labels"
            txt.id = idx * 2 + 1
            txt.type = Marker.TEXT_VIEW_FACING
            txt.action = Marker.ADD
            txt.pose.position.x = float(wx)
            txt.pose.position.y = float(wy)
            txt.pose.position.z = 0.85
            txt.pose.orientation.w = 1.0
            txt.scale.z = 0.38
            txt.color.r, txt.color.g, txt.color.b, txt.color.a = r, g, b, 1.0
            txt.text = f"G{idx + 1}" + (" OK" if state == "done" else (" *" if state == "active" else ""))
            arr.markers.append(txt)
        self.marker_pub.publish(arr)

    def save_persistent_2d_map(self):
        if self.last_grid_msg is None:
            return None
        map_dir = self.out_dir / "persistent_map"
        map_dir.mkdir(parents=True, exist_ok=True)
        msg = self.last_grid_msg
        w, h = int(msg.info.width), int(msg.info.height)
        if w <= 0 or h <= 0:
            return None
        grid = np.asarray(msg.data, dtype=np.int8).reshape((h, w))
        # ROS OccupancyGrid row 0 is bottom; PGM row 0 is top
        img = np.full((h, w), 205, dtype=np.uint8)
        img[grid == 0] = 254
        known = grid > 0
        img[known] = np.clip(254 - (grid[known].astype(np.float32) * 2.54), 0, 254).astype(np.uint8)
        img = np.flipud(img)
        pgm_path = map_dir / "warehouse_lab_map.pgm"
        yaml_path = map_dir / "warehouse_lab_map.yaml"
        with open(pgm_path, "wb") as f:
            f.write(f"P5\n{w} {h}\n255\n".encode("ascii"))
            f.write(img.tobytes())
        ox = msg.info.origin.position.x
        oy = msg.info.origin.position.y
        oyaw = yaw_from_quat(msg.info.origin.orientation)
        yaml_path.write_text(
            f"image: warehouse_lab_map.pgm\n"
            f"mode: trinary\n"
            f"resolution: {msg.info.resolution:.4f}\n"
            f"origin: [{ox:.4f}, {oy:.4f}, {oyaw:.4f}]\n"
            f"negate: 0\n"
            f"occupied_thresh: 0.65\n"
            f"free_thresh: 0.25\n",
            encoding="utf-8",
        )
        print(f"  Saved persistent 2D map: {yaml_path} ({w}x{h})")
        return str(yaml_path)

    def has_tf(self, parent: str, child: str) -> bool:
        try:
            self.tf_buffer.lookup_transform(parent, child, rclpy.time.Time())
            return True
        except Exception:
            return False

    def spin_for(self, sec: float):
        end = time.monotonic() + sec
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def wait_ready(self, timeout: float = 35.0) -> bool:
        print("[Phase 0] Waiting for Gazebo GT, FAST-LIO, Fused /odom, /rtabmap/map, and Nav2...")
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.1)
            nav_ready = self.nav_client.wait_for_server(timeout_sec=0.1)
            if self.gt and self.fused and self.lio and self.wheel and self.grid_msgs > 0 and nav_ready:
                print(
                    f"  Ready! GridMap={self.grid_cells} cells (known={self.grid_known}, occ={self.grid_occupied}), "
                    f"3DMap={self.cloud_points} pts, Nav2=ACTIVE"
                )
                return True
        print(
            f"  Timeout state: gt={self.gt is not None}, fused={self.fused is not None}, "
            f"lio={self.lio is not None}, grid_msgs={self.grid_msgs}, nav2={self.nav_client.server_is_ready()}"
        )
        return False

    def initial_mapping_sweep(self):
        print("\n[Phase 1] Initial 3D LiDAR + 2D Occupancy Grid mapping sweep...")
        tw = Twist()
        tw.linear.x = 0.35
        end = time.monotonic() + 2.0
        while time.monotonic() < end:
            self.cmd_pub.publish(tw)
            rclpy.spin_once(self, timeout_sec=0.05)
        stop = Twist()
        for _ in range(8):
            self.cmd_pub.publish(stop)
            rclpy.spin_once(self, timeout_sec=0.05)
        print(f"  Sweep complete: GridMap known={self.grid_known} cells, 3DMap={self.cloud_points} pts")

    def navigate_to(self, label: str, x: float, y: float, yaw: float, timeout: float = 35.0) -> bool:
        print(f"\n[Nav2 Goal] {label}: target=({x:+.2f}, {y:+.2f}, yaw={math.degrees(yaw):+.0f}deg)")
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = "map"
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = float(x)
        goal.pose.pose.position.y = float(y)
        qx, qy, qz, qw = quat_from_yaw(yaw)
        goal.pose.pose.orientation.x = qx
        goal.pose.pose.orientation.y = qy
        goal.pose.pose.orientation.z = qz
        goal.pose.pose.orientation.w = qw

        send_future = self.nav_client.send_goal_async(goal)
        t_start = time.monotonic()
        while not send_future.done() and time.monotonic() - t_start < 10.0:
            rclpy.spin_once(self, timeout_sec=0.05)

        if not send_future.done():
            print("  ERROR: Goal send timed out.")
            self.nav_results.append({"label": label, "target": [x, y], "success": False, "reason": "send_timeout"})
            return False

        goal_handle = send_future.result()
        if not goal_handle.accepted:
            print("  ERROR: Goal rejected by Nav2.")
            self.nav_results.append({"label": label, "target": [x, y], "success": False, "reason": "rejected"})
            return False

        result_future = goal_handle.get_result_async()
        last_log = time.monotonic()
        while not result_future.done() and time.monotonic() - t_start < timeout:
            rclpy.spin_once(self, timeout_sec=0.05)
            now = time.monotonic()
            if now - last_log >= 1.5 and self.gt and self.fused:
                last_log = now
                gx = self.gt.pose.pose.position.x - self.gt_origin[0]
                gy = self.gt.pose.pose.position.y - self.gt_origin[1]
                fx = self.fused.pose.pose.position.x
                fy = self.fused.pose.pose.position.y
                rem = math.hypot(x - fx, y - fy)
                ate = math.hypot(fx - gx, fy - gy) * 100.0
                print(
                    f"  t={now - t_start:4.1f}s | Fused=({fx:+5.2f},{fy:+5.2f}) | Rem={rem:4.2f}m "
                    f"| ATE={ate:4.2f}cm | GridKnown={self.grid_known} | 3DPts={self.cloud_points}"
                )

        if not result_future.done():
            print("  WARN: Goal timed out, canceling...")
            goal_handle.cancel_goal_async()
            self.spin_for(0.5)
            self.nav_results.append({"label": label, "target": [x, y], "success": False, "reason": "timeout"})
            return False

        status = result_future.result().status
        ok = status == GoalStatus.STATUS_SUCCEEDED
        elapsed = round(time.monotonic() - t_start, 2)
        print(f"  Result: {'SUCCEEDED' if ok else f'STATUS={status}'} in {elapsed:.1f}s")
        self.nav_results.append({"label": label, "target": [x, y], "success": ok, "elapsed_s": elapsed})
        return ok

    def compute_and_plot(self):
        gt_arr = np.asarray(self.gt_traj) if self.gt_traj else np.zeros((1, 4))
        fused_arr = np.asarray(self.fused_traj) if self.fused_traj else np.zeros((1, 4))
        wheel_arr = np.asarray(self.wheel_traj) if self.wheel_traj else np.zeros((1, 4))
        lio_arr = np.asarray(self.lio_traj) if self.lio_traj else np.zeros((1, 4))

        # Path length from GT
        diffs = np.diff(gt_arr[:, 1:3], axis=0)
        path_len = float(np.sum(np.hypot(diffs[:, 0], diffs[:, 1]))) if len(diffs) else 0.0

        # Compute exact header.stamp-synchronized translational ATE against ground truth
        # (eliminates false velocity*reorder_window lag error from async callback arrival times).
        def synced_ate(est_arr, gt_ref):
            if len(est_arr) < 2 or len(gt_ref) < 2:
                return np.zeros((0, 2)), (0.0, 0.0, 0.0)
            # Sort GT by timestamp and restrict to overlapping time interval (no extrapolation)
            gt_order = np.argsort(gt_ref[:, 0])
            gt_s = gt_ref[gt_order]
            t_min, t_max = gt_s[0, 0], gt_s[-1, 0]
            mask = (est_arr[:, 0] >= t_min) & (est_arr[:, 0] <= t_max)
            e = est_arr[mask]
            if len(e) == 0:
                return np.zeros((0, 2)), (0.0, 0.0, 0.0)
            gx = np.interp(e[:, 0], gt_s[:, 0], gt_s[:, 1])
            gy = np.interp(e[:, 0], gt_s[:, 0], gt_s[:, 2])
            d = np.hypot(e[:, 1] - gx, e[:, 2] - gy)
            series = np.column_stack((e[:, 0], d))
            return series, (float(np.sqrt(np.mean(d ** 2))), float(np.mean(d)), float(np.max(d)))

        fused_err_arr, (f_rmse, f_mean, f_max) = synced_ate(fused_arr, gt_arr)
        wheel_err_arr, (w_rmse, w_mean, w_max) = synced_ate(wheel_arr, gt_arr)
        lio_err_arr, (l_rmse, l_mean, l_max) = synced_ate(lio_arr, gt_arr)
        self.fused_errs = fused_err_arr.tolist()
        self.wheel_errs = wheel_err_arr.tolist()
        self.lio_errs = lio_err_arr.tolist()

        # Compute 1s RPE on fused /odom vs GT
        rpe_vals = []
        if len(fused_arr) > 20 and len(gt_arr) > 20:
            gt_x_interp = np.interp(fused_arr[:, 0], gt_arr[:, 0], gt_arr[:, 1])
            gt_y_interp = np.interp(fused_arr[:, 0], gt_arr[:, 0], gt_arr[:, 2])
            step = max(1, int(round(len(fused_arr) / max(1.0, fused_arr[-1, 0]))))
            for i in range(0, len(fused_arr) - step):
                df = np.hypot(fused_arr[i + step, 1] - fused_arr[i, 1], fused_arr[i + step, 2] - fused_arr[i, 2])
                dg = np.hypot(gt_x_interp[i + step] - gt_x_interp[i], gt_y_interp[i + step] - gt_y_interp[i])
                rpe_vals.append(abs(df - dg))
        rpe_rmse = float(np.sqrt(np.mean(np.square(rpe_vals)))) if rpe_vals else 0.0

        metrics = {
            "scene": "warehouse_lab",
            "path_length_m": round(path_len, 3),
            "nav2_goals_succeeded": sum(1 for r in self.nav_results if r["success"]),
            "nav2_goals_total": len(self.nav_results),
            "nav2_goals": self.nav_results,
            "fused_ate_rmse_m": round(f_rmse, 4),
            "fused_ate_mean_m": round(f_mean, 4),
            "fused_ate_max_m": round(f_max, 4),
            "fused_rpe_rmse_m": round(rpe_rmse, 4),
            "wheel_ate_rmse_m": round(w_rmse, 4),
            "fast_lio_ate_rmse_m": round(l_rmse, 4),
            "grid_map_cells": self.grid_cells,
            "grid_map_known_cells": self.grid_known,
            "grid_map_free_cells": self.grid_free,
            "grid_map_occupied_cells": self.grid_occupied,
            "rtabmap_3d_points": self.cloud_points,
            "persistent_3d_points": self.persistent_3d_points,
            "persistent_map_yaml": self.save_persistent_2d_map(),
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
            fused_errs=np.asarray(self.fused_errs) if self.fused_errs else np.zeros((1, 2)),
            wheel_errs=np.asarray(self.wheel_errs) if self.wheel_errs else np.zeros((1, 2)),
            lio_errs=np.asarray(self.lio_errs) if self.lio_errs else np.zeros((1, 2)),
        )

        # Top-Journal Publication-Grade Figure (Nature / Science Robotics / IEEE T-RO standards):
        # - White background, zero suptitle, zero subplot titles, bold lowercase panel tags (a, b, c)
        # - Okabe-Ito colorblind-safe palette (#111827, #D55E00, #0072B2, #009E73)
        # - Despined top/right axes, outward ticks, subtle dashed grid, aspect='equal' on XY trajectory
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt

        plt.rcParams.update({
            "font.family": "DejaVu Sans",
            "font.size": 11,
            "axes.linewidth": 1.0,
            "xtick.direction": "out",
            "ytick.direction": "out",
        })

        fig = plt.figure(figsize=(16.0, 9.0), dpi=120, facecolor="white")
        gs = fig.add_gridspec(2, 2, width_ratios=[1.25, 1.0], height_ratios=[1.0, 1.0],
                              left=0.065, right=0.97, top=0.94, bottom=0.09, wspace=0.22, hspace=0.28)

        ax_a = fig.add_subplot(gs[:, 0])
        ax_b = fig.add_subplot(gs[0, 1])
        ax_c = fig.add_subplot(gs[1, 1])

        for ax in (ax_a, ax_b, ax_c):
            ax.set_facecolor("white")
            ax.spines["top"].set_visible(False)
            ax.spines["right"].set_visible(False)
            ax.grid(True, linestyle="--", linewidth=0.6, alpha=0.35, color="#9CA3AF")

        # Panel a: 2D Trajectory Comparison (aspect='equal')
        ax_a.plot(gt_arr[:, 1], gt_arr[:, 2], color="#111827", lw=2.4, ls="--", label="Ground Truth", zorder=4)
        ax_a.plot(wheel_arr[:, 1], wheel_arr[:, 2], color="#D55E00", lw=1.6, alpha=0.80, label="Wheel Odometry", zorder=2)
        ax_a.plot(lio_arr[:, 1], lio_arr[:, 2], color="#009E73", lw=1.6, alpha=0.85, label="FAST-LIO", zorder=3)
        ax_a.plot(fused_arr[:, 1], fused_arr[:, 2], color="#0072B2", lw=2.2, label="Fused /odom (GTSAM)", zorder=5)
        for idx, res in enumerate(self.nav_results):
            tx, ty = res["target"]
            ax_a.scatter([tx], [ty], s=70, marker="o", facecolors="none", edgecolors="#0072B2", linewidths=1.8, zorder=6)
            ax_a.annotate(f"G{idx+1}", (tx, ty), xytext=(6, 6), textcoords="offset points", fontsize=9.5, color="#111827", fontweight="bold")
        ax_a.set_aspect("equal", adjustable="datalim")
        ax_a.set_xlabel("X (m)")
        ax_a.set_ylabel("Y (m)")
        ax_a.legend(frameon=False, loc="upper right", fontsize=10)
        ax_a.text(-0.10, 1.02, "a", transform=ax_a.transAxes, fontsize=16, fontweight="bold", va="bottom")

        # Panel b: ATE Time Series (cm)
        if self.wheel_errs:
            we = np.asarray(self.wheel_errs)
            ax_b.plot(we[:, 0], we[:, 1] * 100.0, color="#D55E00", lw=1.4, alpha=0.85, label="Wheel Odom")
        if self.lio_errs:
            le = np.asarray(self.lio_errs)
            ax_b.plot(le[:, 0], le[:, 1] * 100.0, color="#009E73", lw=1.4, alpha=0.85, label="FAST-LIO")
        if self.fused_errs:
            fe = np.asarray(self.fused_errs)
            ax_b.plot(fe[:, 0], fe[:, 1] * 100.0, color="#0072B2", lw=2.0, label="Fused /odom")
        ax_b.set_xlabel("Simulation time (s)")
        ax_b.set_ylabel("Translational ATE (cm)")
        ax_b.legend(frameon=False, loc="upper right", fontsize=9.5)
        ax_b.text(-0.12, 1.04, "b", transform=ax_b.transAxes, fontsize=16, fontweight="bold", va="bottom")

        # Panel c: ATE RMSE & RPE Comparison Bar Chart (cm)
        labels = ["Wheel\nATE RMSE", "FAST-LIO\nATE RMSE", "Fused /odom\nATE RMSE", "Fused /odom\n1s RPE RMSE"]
        values_cm = [w_rmse * 100.0, l_rmse * 100.0, f_rmse * 100.0, rpe_rmse * 100.0]
        colors = ["#D55E00", "#009E73", "#0072B2", "#111827"]
        bars = ax_c.bar(labels, values_cm, color=colors, width=0.52, edgecolor="none")
        for bar, val in zip(bars, values_cm):
            ax_c.text(bar.get_x() + bar.get_width() / 2.0, val + max(0.05, max(values_cm) * 0.04),
                      f"{val:.2f} cm", ha="center", va="bottom", fontsize=10, fontweight="bold", color="#111827")
        ax_c.set_ylim(0, max(1.0, max(values_cm) * 1.28))
        ax_c.set_ylabel("Error (cm)")
        ax_c.text(-0.12, 1.04, "c", transform=ax_c.transAxes, fontsize=16, fontweight="bold", va="bottom")

        pdf_path = self.out_dir / "slam_eval_figure.pdf"
        png_path = self.out_dir / "slam_eval_card.png"
        fig.savefig(pdf_path, format="pdf")
        fig.savefig(png_path, format="png", dpi=120)
        plt.close(fig)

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


def main():
    out_dir = Path(sys.argv[1]) if len(sys.argv) > 1 else Path("/tmp/fusionlynx_slam_eval")
    rclpy.init()
    node = SlamNav2Evaluator(out_dir)
    try:
        if not node.wait_ready(timeout=40.0):
            return 1
        node.initial_mapping_sweep()

        # Full-scene 10-waypoint stepping loop across all 4 quadrants & aisles of warehouse_lab (20m x 16m).
        # Stepping <=3.5m per goal ensures RTAB-Map expands /rtabmap/map ahead of each corner target.
        waypoints = [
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
        ]
        states = ["pending"] * len(waypoints)
        node.publish_waypoint_markers(waypoints, states)
        for idx, (label, wx, wy, wyaw) in enumerate(waypoints):
            states[idx] = "active"
            node.publish_waypoint_markers(waypoints, states)
            ok = node.navigate_to(label, wx, wy, wyaw, timeout=30.0)
            states[idx] = "done" if ok else "pending"
            node.publish_waypoint_markers(waypoints, states)
            node.spin_for(0.4)

        # Brief final showcase hold so full-warehouse persistent 2D+3D map stays clearly visible
        node.spin_for(2.5)
        node.compute_and_plot()
        return 0
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
