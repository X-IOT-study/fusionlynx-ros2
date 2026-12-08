#!/usr/bin/env python3
"""Automated smoke test for FusionLynx Gazebo simulation.

Verifies /clock, core sensor/odometry topics, required TF edges, and minimum
holonomic displacement response on /cmd_vel (forward +x, strafe +y, yaw +z).
"""

import sys
import time

import rclpy
import tf2_ros
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.utilities import remove_ros_args
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Image, Imu, JointState, PointCloud2

from fusionlynx_gazebo.eval_core import wrap_angle, yaw_from_quat


class SimSmokeVerifier(Node):
    def __init__(self, odom_topic: str = "/motioncore/wheel_odom", use_sim_time: bool = True):
        super().__init__(
            "fusionlynx_sim_smoke_verifier",
            parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, use_sim_time)],
        )
        self.odom_topic = odom_topic
        self.counts = {
            "/clock": 0,
            odom_topic: 0,
            "/unilidar/cloud": 0,
            "/unilidar/imu": 0,
            "/motioncore/imu/data": 0,
            "/camera/image_raw": 0,
            "/joint_states": 0,
            "/sim/ground_truth/odom": 0,
        }
        self.last_odom = None
        self.last_cloud_points = 0
        self.last_image_shape = (0, 0)

        best_effort = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Clock, "/clock", self._cb("/clock"), best_effort)
        self.create_subscription(Odometry, odom_topic, self._odom_cb, 10)
        self.create_subscription(PointCloud2, "/unilidar/cloud", self._cloud_cb, qos_profile_sensor_data)
        self.create_subscription(Imu, "/unilidar/imu", self._cb("/unilidar/imu"), qos_profile_sensor_data)
        self.create_subscription(Imu, "/motioncore/imu/data", self._cb("/motioncore/imu/data"), qos_profile_sensor_data)
        self.create_subscription(Image, "/camera/image_raw", self._img_cb, qos_profile_sensor_data)
        self.create_subscription(JointState, "/joint_states", self._cb("/joint_states"), 10)
        self.create_subscription(Odometry, "/sim/ground_truth/odom", self._cb("/sim/ground_truth/odom"), 10)

        self.cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

    def _cb(self, name: str):
        def handler(_msg):
            self.counts[name] += 1

        return handler

    def _odom_cb(self, msg: Odometry):
        self.counts[self.odom_topic] += 1
        self.last_odom = msg

    def _cloud_cb(self, msg: PointCloud2):
        self.counts["/unilidar/cloud"] += 1
        self.last_cloud_points = msg.width * msg.height

    def _img_cb(self, msg: Image):
        self.counts["/camera/image_raw"] += 1
        self.last_image_shape = (msg.width, msg.height)

    def spin_for(self, seconds: float):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def wait_for_topics(self, timeout: float = 20.0) -> bool:
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.1)
            if all(v > 0 for v in self.counts.values()):
                return True
        return False

    def check_tf_frames(self, timeout: float = 5.0):
        required_pairs = [
            ("odom", "base_link"),
            ("base_link", "lidar_link"),
            ("base_link", "unilidar_lidar"),
            ("base_link", "body"),
            ("base_link", "imu_link"),
            ("base_link", "camera_link"),
        ]
        pending = list(required_pairs)
        last_err = {}
        end = time.monotonic() + timeout
        while pending and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
            still_pending = []
            for parent, child in pending:
                try:
                    self.tf_buffer.lookup_transform(parent, child, rclpy.time.Time())
                except Exception as exc:
                    last_err[(parent, child)] = str(exc)
                    still_pending.append((parent, child))
            pending = still_pending
        return [f"{p}->{c} ({last_err.get((p, c), 'timeout')})" for p, c in pending]

    def send_vel_for(self, vx: float, vy: float, wz: float, duration: float):
        msg = Twist()
        msg.linear.x, msg.linear.y, msg.angular.z = vx, vy, wz
        end = time.monotonic() + duration
        next_pub = 0.0
        while time.monotonic() < end:
            now = time.monotonic()
            if now >= next_pub:
                self.cmd_pub.publish(msg)
                next_pub = now + 0.05
            rclpy.spin_once(self, timeout_sec=0.02)
        stop = Twist()
        stop_end = time.monotonic() + 0.25
        next_pub = 0.0
        while time.monotonic() < stop_end:
            now = time.monotonic()
            if now >= next_pub:
                self.cmd_pub.publish(stop)
                next_pub = now + 0.05
            rclpy.spin_once(self, timeout_sec=0.02)


def main():
    clean_argv = remove_ros_args(sys.argv)[1:]
    odom_topic = clean_argv[0] if clean_argv else "/motioncore/wheel_odom"
    rclpy.init(args=sys.argv)
    node = SimSmokeVerifier(odom_topic=odom_topic, use_sim_time=True)
    try:
        print(f"[1/4] Waiting for simulation topics (odom={odom_topic})...")
        ok = node.wait_for_topics(timeout=25.0)
        for k, v in node.counts.items():
            print(f"  {k}: {v} msgs")
        print(f"  /unilidar/cloud points: {node.last_cloud_points}")
        print(f"  /camera/image_raw size: {node.last_image_shape}")
        if not ok:
            print(f"FAIL: missing topics: {[k for k, v in node.counts.items() if v == 0]}")
            return 1

        print("[2/4] Checking TF tree...")
        missing_tf = node.check_tf_frames()
        if missing_tf:
            print(f"FAIL: missing TF transforms: {missing_tf}")
            return 1
        print("  All required TF transforms verified.")

        print("[3/4] Testing holonomic /cmd_vel motion (forward +X, strafe +Y, yaw +Z)...")
        x0 = node.last_odom.pose.pose.position.x
        node.send_vel_for(0.4, 0.0, 0.0, 1.5)
        node.spin_for(0.3)
        dx = node.last_odom.pose.pose.position.x - x0
        print(f"  Forward +X delta: {dx:.3f} m")

        y1 = node.last_odom.pose.pose.position.y
        node.send_vel_for(0.0, 0.3, 0.0, 1.5)
        node.spin_for(0.3)
        dy = node.last_odom.pose.pose.position.y - y1
        print(f"  Lateral +Y delta: {dy:.3f} m")

        yaw0 = yaw_from_quat(node.last_odom.pose.pose.orientation)
        node.send_vel_for(0.0, 0.0, 0.5, 1.5)
        node.spin_for(0.3)
        dyaw = wrap_angle(yaw_from_quat(node.last_odom.pose.pose.orientation) - yaw0)
        print(f"  Yaw +Z delta: {dyaw:.3f} rad")

        if dx < 0.25 or dy < 0.15 or dyaw < 0.30:
            print("FAIL: holonomic motion below expected displacement thresholds.")
            return 1

        print("[4/4] PASS: FusionLynx Gazebo simulation smoke test succeeded!")
        return 0
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
