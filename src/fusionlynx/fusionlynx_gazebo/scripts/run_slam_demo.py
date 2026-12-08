#!/usr/bin/env python3
"""Closed-loop holonomic SLAM demo & quantitative evaluation script for fusionlynx_gazebo.

Drives FusionLynx around a collision-free closed loop in fusionlynx_arena.world,
computes header.stamp-synchronized 2D ATE and SE(2) 1s RPE via eval_core, and
writes a JSON metrics report.
"""

import json
import math
import sys
import time
from pathlib import Path
from typing import List, Optional, Tuple

import numpy as np
import rclpy
import tf2_ros
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.utilities import remove_ros_args
from sensor_msgs.msg import PointCloud2

from fusionlynx_gazebo.eval_core import (
    _round_opt,
    compute_se2_rpe,
    compute_synced_ate,
    se2_relative_to_origin,
    yaw_from_quat,
)


class SlamDemoRunner(Node):
    def __init__(self, metrics_out: Path, use_sim_time: bool = True):
        super().__init__(
            "fusionlynx_slam_demo_runner",
            parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, use_sim_time)],
        )
        self.metrics_out = metrics_out

        self.gt = None
        self.fused = None
        self.wheel = None
        self.lio = None
        self.rtabmap_points = 0
        self.rtabmap_msgs = 0
        self.lio_msgs = 0
        self.fused_msgs = 0

        self.gt_origin: Optional[Tuple[float, float, float]] = None
        self.gt_traj: List[Tuple[float, float, float, float]] = []
        self.fused_traj: List[Tuple[float, float, float, float]] = []
        self.wheel_traj: List[Tuple[float, float, float, float]] = []

        self.create_subscription(Odometry, "/sim/ground_truth/odom", self._gt_cb, 20)
        self.create_subscription(Odometry, "/odom", self._fused_cb, 20)
        self.create_subscription(Odometry, "/motioncore/wheel_odom", self._wheel_cb, 20)
        self.create_subscription(Odometry, "/fast_lio/odom", self._lio_cb, 20)

        map_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(PointCloud2, "/rtabmap/cloud_map", self._map_cb, map_qos)

        self.cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

    @staticmethod
    def _stamp_sec(stamp) -> Optional[float]:
        t = stamp.sec + stamp.nanosec * 1e-9
        return t if t > 0.0 else None

    def _gt_cb(self, msg: Odometry):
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

    def _fused_cb(self, msg: Odometry):
        self.fused = msg
        self.fused_msgs += 1
        t = self._stamp_sec(msg.header.stamp)
        if t is not None:
            self.fused_traj.append(
                (t, msg.pose.pose.position.x, msg.pose.pose.position.y, yaw_from_quat(msg.pose.pose.orientation))
            )

    def _wheel_cb(self, msg: Odometry):
        self.wheel = msg
        t = self._stamp_sec(msg.header.stamp)
        if t is not None:
            self.wheel_traj.append(
                (t, msg.pose.pose.position.x, msg.pose.pose.position.y, yaw_from_quat(msg.pose.pose.orientation))
            )

    def _lio_cb(self, msg: Odometry):
        self.lio = msg
        self.lio_msgs += 1

    def _map_cb(self, msg: PointCloud2):
        self.rtabmap_msgs += 1
        self.rtabmap_points = int(msg.width * msg.height)

    def has_tf(self, parent: str, child: str) -> bool:
        try:
            self.tf_buffer.lookup_transform(parent, child, rclpy.time.Time())
            return True
        except Exception:
            return False

    def wait_ready(self, timeout: float = 25.0) -> bool:
        print("Waiting for Gazebo GT, Wheel Odom, FAST-LIO (/fast_lio/odom), and Fused (/odom)...")
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
            if self.gt and self.fused and self.lio and self.wheel:
                return True
        print(
            f"Timeout state: gt={self.gt is not None}, wheel={self.wheel is not None}, "
            f"fused={self.fused is not None}, lio={self.lio is not None}"
        )
        return False

    def drive_segment(self, label: str, vx: float, vy: float, wz: float, duration: float):
        print(f"\n>>> [{label}] cmd_vel=(vx={vx:+.2f}, vy={vy:+.2f}, wz={wz:+.2f}) for {duration:.1f}s")
        msg = Twist()
        msg.linear.x, msg.linear.y, msg.angular.z = vx, vy, wz

        t0 = time.monotonic()
        last_print = t0 - 1.0
        next_pub = 0.0
        while time.monotonic() - t0 < duration:
            now = time.monotonic()
            if now >= next_pub:
                self.cmd_pub.publish(msg)
                next_pub = now + 0.05
            rclpy.spin_once(self, timeout_sec=0.02)
            if now - last_print >= 1.0 and self.gt and self.fused and self.gt_origin is not None:
                last_print = now
                gx, gy, gyaw = se2_relative_to_origin(
                    self.gt.pose.pose.position.x,
                    self.gt.pose.pose.position.y,
                    yaw_from_quat(self.gt.pose.pose.orientation),
                    self.gt_origin,
                )
                fx, fy = self.fused.pose.pose.position.x, self.fused.pose.pose.position.y
                fyaw = yaw_from_quat(self.fused.pose.pose.orientation)
                print(
                    f"  t={now - t0:4.1f}s | GT=({gx:+5.2f},{gy:+5.2f},{math.degrees(gyaw):+6.1f}deg) "
                    f"| Fused=({fx:+5.2f},{fy:+5.2f},{math.degrees(fyaw):+6.1f}deg) "
                    f"| AsyncDiff={math.hypot(fx - gx, fy - gy) * 100:5.2f}cm "
                    f"| MapPts={self.rtabmap_points}"
                )

    def stop_robot(self, settle: float = 1.0):
        stop = Twist()
        end = time.monotonic() + settle
        next_pub = 0.0
        while time.monotonic() < end:
            now = time.monotonic()
            if now >= next_pub:
                self.cmd_pub.publish(stop)
                next_pub = now + 0.05
            rclpy.spin_once(self, timeout_sec=0.02)

    def summarize(self):
        gt_arr = np.asarray(self.gt_traj, dtype=np.float64) if self.gt_traj else np.zeros((0, 4))
        fused_arr = np.asarray(self.fused_traj, dtype=np.float64) if self.fused_traj else np.zeros((0, 4))
        wheel_arr = np.asarray(self.wheel_traj, dtype=np.float64) if self.wheel_traj else np.zeros((0, 4))

        diffs = np.diff(gt_arr[:, 1:3], axis=0) if len(gt_arr) >= 2 else np.zeros((0, 2))
        path_len = float(np.sum(np.hypot(diffs[:, 0], diffs[:, 1]))) if len(diffs) else 0.0

        _, (f_rmse, f_mean, f_max) = compute_synced_ate(fused_arr, gt_arr)
        _, (w_rmse, _wm, _wx) = compute_synced_ate(wheel_arr, gt_arr)
        rpe_rmse = compute_se2_rpe(fused_arr, gt_arr, delta_t=1.0)

        summary = {
            "path_length_m": round(path_len, 3),
            "fused_odom_msgs": self.fused_msgs,
            "fast_lio_odom_msgs": self.lio_msgs,
            "rtabmap_cloud_msgs": self.rtabmap_msgs,
            "rtabmap_3d_points": self.rtabmap_points,
            "tf_map_to_odom": self.has_tf("map", "odom"),
            "tf_odom_to_base_link": self.has_tf("odom", "base_link"),
            "fused_ate_rmse_m": _round_opt(f_rmse),
            "fused_ate_mean_m": _round_opt(f_mean),
            "fused_ate_max_m": _round_opt(f_max),
            "fused_rpe_rmse_m": _round_opt(rpe_rmse),
            "wheel_ate_rmse_m": _round_opt(w_rmse),
            "ate_alignment": "header_stamp_interpolated",
            "rpe_method": "se2_body_1s_overlap",
        }
        self.metrics_out.parent.mkdir(parents=True, exist_ok=True)
        self.metrics_out.write_text(json.dumps(summary, indent=2), encoding="utf-8")

        print("\n" + "=" * 72)
        print("FUSIONLYNX GAZEBO FUSED-SLAM EXPERIMENT SUMMARY")
        print("=" * 72)
        for k, v in summary.items():
            print(f"  {k:24s}: {v}")
        print("=" * 72)
        return summary


def main():
    clean_argv = remove_ros_args(sys.argv)[1:]
    metrics_out = Path(clean_argv[0]) if clean_argv else Path("/tmp/fusionlynx_slam_metrics.json")
    rclpy.init(args=sys.argv)
    node = SlamDemoRunner(metrics_out, use_sim_time=True)
    try:
        if not node.wait_ready(timeout=25.0):
            print("ERROR: Timed out waiting for simulation/SLAM topics.")
            return 1

        node.stop_robot(1.0)
        node.drive_segment("1/6 Forward +X (2.4 m)", vx=0.60, vy=0.00, wz=0.00, duration=4.0)
        node.drive_segment("2/6 Holonomic Strafe -Y (1.8 m)", vx=0.00, vy=-0.45, wz=0.00, duration=4.0)
        node.drive_segment("3/6 Rotate +90 deg", vx=0.00, vy=0.00, wz=0.5236, duration=3.0)
        node.drive_segment("4/6 Strafe Left (world -X, 3.6 m)", vx=0.00, vy=0.60, wz=0.00, duration=6.0)
        node.drive_segment("5/6 Forward (world +Y, 1.8 m)", vx=0.45, vy=0.00, wz=0.00, duration=4.0)
        node.drive_segment("6/6 Return to Origin & Realign", vx=0.00, vy=-0.40, wz=-0.5236, duration=3.0)
        node.stop_robot(2.0)

        node.summarize()
        return 0
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
