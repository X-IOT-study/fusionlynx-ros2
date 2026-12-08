#!/usr/bin/env python3
"""Closed-loop holonomic SLAM demo & quantitative evaluation script for fusionlynx_gazebo.

Drives FusionLynx around a collision-free closed loop in fusionlynx_arena.world,
prints real-time Ground Truth vs Fused /odom vs Wheel Odom telemetry, verifies
FAST-LIO and RTAB-Map outputs, and writes a JSON metrics report.
"""

import json
import math
import os
import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
import tf2_ros


def yaw_from_quat(q):
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def wrap_angle(a):
    return math.atan2(math.sin(a), math.cos(a))


class SlamDemoRunner(Node):
    def __init__(self, metrics_out: str):
        super().__init__("fusionlynx_slam_demo_runner")
        self.metrics_out = metrics_out

        self.gt = None
        self.fused = None
        self.wheel = None
        self.lio = None
        self.rtabmap_points = 0
        self.rtabmap_msgs = 0
        self.lio_msgs = 0
        self.fused_msgs = 0

        self.gt_origin = None
        self.fused_errors = []
        self.wheel_errors = []
        self.path_length = 0.0
        self.prev_gt_xy = None

        self.create_subscription(Odometry, "/sim/ground_truth/odom", self._gt_cb, 20)
        self.create_subscription(Odometry, "/odom", self._fused_cb, 20)
        self.create_subscription(Odometry, "/motioncore/wheel_odom", self._wheel_cb, 20)
        self.create_subscription(Odometry, "/fast_lio/odom", self._lio_cb, 20)

        best_effort = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(PointCloud2, "/rtabmap/cloud_map", self._map_cb, best_effort)
        self.create_subscription(PointCloud2, "/cloud_map", self._map_cb, best_effort)

        self.cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

    def _gt_cb(self, msg):
        self.gt = msg
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        if self.gt_origin is None:
            self.gt_origin = (x, y, yaw_from_quat(msg.pose.pose.orientation))
            self.prev_gt_xy = (x, y)
        else:
            dx = x - self.prev_gt_xy[0]
            dy = y - self.prev_gt_xy[1]
            step = math.hypot(dx, dy)
            if step > 1e-4:
                self.path_length += step
                self.prev_gt_xy = (x, y)

    def _fused_cb(self, msg):
        self.fused = msg
        self.fused_msgs += 1
        if self.gt is not None and self.gt_origin is not None:
            gx = self.gt.pose.pose.position.x - self.gt_origin[0]
            gy = self.gt.pose.pose.position.y - self.gt_origin[1]
            fx = msg.pose.pose.position.x
            fy = msg.pose.pose.position.y
            self.fused_errors.append(math.hypot(fx - gx, fy - gy))

    def _wheel_cb(self, msg):
        self.wheel = msg
        if self.gt is not None and self.gt_origin is not None:
            gx = self.gt.pose.pose.position.x - self.gt_origin[0]
            gy = self.gt.pose.pose.position.y - self.gt_origin[1]
            wx = msg.pose.pose.position.x
            wy = msg.pose.pose.position.y
            self.wheel_errors.append(math.hypot(wx - gx, wy - gy))

    def _lio_cb(self, msg):
        self.lio = msg
        self.lio_msgs += 1

    def _map_cb(self, msg):
        self.rtabmap_msgs += 1
        self.rtabmap_points = max(self.rtabmap_points, msg.width * msg.height)

    def has_tf(self, parent: str, child: str) -> bool:
        try:
            self.tf_buffer.lookup_transform(parent, child, rclpy.time.Time())
            return True
        except Exception:
            return False

    def wait_ready(self, timeout: float = 25.0) -> bool:
        print("Waiting for Gazebo GT, FAST-LIO (/fast_lio/odom), and Fused (/odom)...")
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
            if self.gt and self.fused and self.lio and self.wheel:
                return True
        return False

    def drive_segment(self, label: str, vx: float, vy: float, wz: float, duration: float):
        print(f"\n>>> [{label}] cmd_vel=(vx={vx:+.2f}, vy={vy:+.2f}, wz={wz:+.2f}) for {duration:.1f}s")
        msg = Twist()
        msg.linear.x = vx
        msg.linear.y = vy
        msg.angular.z = wz

        t0 = time.monotonic()
        last_print = t0 - 1.0
        while time.monotonic() - t0 < duration:
            self.cmd_pub.publish(msg)
            rclpy.spin_once(self, timeout_sec=0.05)
            now = time.monotonic()
            if now - last_print >= 1.0 and self.gt and self.fused:
                last_print = now
                gx = self.gt.pose.pose.position.x - self.gt_origin[0]
                gy = self.gt.pose.pose.position.y - self.gt_origin[1]
                gyaw = yaw_from_quat(self.gt.pose.pose.orientation)
                fx = self.fused.pose.pose.position.x
                fy = self.fused.pose.pose.position.y
                fyaw = yaw_from_quat(self.fused.pose.pose.orientation)
                err = math.hypot(fx - gx, fy - gy)
                map_tf = "OK" if self.has_tf("map", "odom") else "WAIT"
                odom_tf = "OK" if self.has_tf("odom", "base_link") else "WAIT"
                print(
                    f"  t={now - t0:4.1f}s | GT=({gx:+5.2f},{gy:+5.2f},{math.degrees(gyaw):+6.1f}deg) "
                    f"| Fused=({fx:+5.2f},{fy:+5.2f},{math.degrees(fyaw):+6.1f}deg) "
                    f"| ATE={err*100:5.2f}cm | TF[map:{map_tf},odom:{odom_tf}] "
                    f"| MapPts={self.rtabmap_points}"
                )

    def stop_robot(self, settle: float = 1.0):
        stop = Twist()
        end = time.monotonic() + settle
        while time.monotonic() < end:
            self.cmd_pub.publish(stop)
            rclpy.spin_once(self, timeout_sec=0.05)

    def summarize(self):
        def rmse(vals):
            return math.sqrt(sum(v * v for v in vals) / len(vals)) if vals else 0.0

        summary = {
            "path_length_m": round(self.path_length, 3),
            "fused_odom_msgs": self.fused_msgs,
            "fast_lio_odom_msgs": self.lio_msgs,
            "rtabmap_cloud_msgs": self.rtabmap_msgs,
            "rtabmap_map_points": self.rtabmap_points,
            "tf_map_to_odom": self.has_tf("map", "odom"),
            "tf_odom_to_base_link": self.has_tf("odom", "base_link"),
            "fused_ate_rmse_m": round(rmse(self.fused_errors), 4),
            "fused_ate_max_m": round(max(self.fused_errors), 4) if self.fused_errors else 0.0,
            "wheel_ate_rmse_m": round(rmse(self.wheel_errors), 4),
            "final_gt_xy": [
                round(self.gt.pose.pose.position.x - self.gt_origin[0], 3),
                round(self.gt.pose.pose.position.y - self.gt_origin[1], 3),
            ] if self.gt and self.gt_origin else None,
            "final_fused_xy": [
                round(self.fused.pose.pose.position.x, 3),
                round(self.fused.pose.pose.position.y, 3),
            ] if self.fused else None,
        }
        os.makedirs(os.path.dirname(self.metrics_out), exist_ok=True)
        with open(self.metrics_out, "w", encoding="utf-8") as f:
            json.dump(summary, f, indent=2)

        print("\n" + "=" * 72)
        print("FUSIONLYNX GAZEBO FUSED-SLAM EXPERIMENT SUMMARY")
        print("=" * 72)
        for k, v in summary.items():
            print(f"  {k:24s}: {v}")
        print("=" * 72)
        return summary


def main():
    metrics_out = sys.argv[1] if len(sys.argv) > 1 else "/tmp/fusionlynx_slam_metrics.json"
    rclpy.init()
    node = SlamDemoRunner(metrics_out)
    try:
        if not node.wait_ready(timeout=25.0):
            print("ERROR: Timed out waiting for simulation/SLAM topics.")
            return 1

        print("All SLAM & fusion topics active! Starting closed-loop holonomic trajectory...")
        node.stop_robot(1.0)

        # Collision-free closed loop in fusionlynx_arena.world (~11.6 m total)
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
        rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
