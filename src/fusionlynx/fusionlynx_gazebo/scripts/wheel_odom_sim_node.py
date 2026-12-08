#!/usr/bin/env python3
"""Simulated mecanum wheel-odometry perturbation node for Gazebo Classic 11.

Subscribes to ideal kinematic odometry (/sim/planar_odom_raw), injects seeded
mecanum slip and motion-scaled Gaussian noise via WheelOdomNoiseModel, and
re-publishes on /motioncore/wheel_odom preserving topic/frame/covariance contracts.
"""

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node

from fusionlynx_gazebo.eval_core import quat_from_yaw, yaw_from_quat
from fusionlynx_gazebo.sim_kernels import WheelOdomNoiseModel


class WheelOdomSimNode(Node):
    def __init__(self):
        super().__init__("wheel_odom_sim_node")
        self.declare_parameter("input_topic", "/sim/planar_odom_raw")
        self.declare_parameter("output_topic", "/motioncore/wheel_odom")
        self.declare_parameter("enable_noise", True)
        self.declare_parameter("seed", 42)
        self.declare_parameter("linear_x_scale", 0.985)
        self.declare_parameter("linear_y_scale", 0.94)
        self.declare_parameter("yaw_scale", 0.990)
        self.declare_parameter("linear_x_noise_std", 0.010)
        self.declare_parameter("linear_y_noise_std", 0.020)
        self.declare_parameter("yaw_noise_std", 0.010)

        in_topic = str(self.get_parameter("input_topic").value)
        out_topic = str(self.get_parameter("output_topic").value)
        enable_noise = bool(self.get_parameter("enable_noise").value)
        seed = int(self.get_parameter("seed").value)

        self.model = WheelOdomNoiseModel(
            enable_noise=enable_noise,
            seed=seed,
            linear_x_scale=float(self.get_parameter("linear_x_scale").value),
            linear_y_scale=float(self.get_parameter("linear_y_scale").value),
            yaw_scale=float(self.get_parameter("yaw_scale").value),
            linear_x_noise_std=float(self.get_parameter("linear_x_noise_std").value),
            linear_y_noise_std=float(self.get_parameter("linear_y_noise_std").value),
            yaw_noise_std=float(self.get_parameter("yaw_noise_std").value),
        )

        self.pub = self.create_publisher(Odometry, out_topic, 30)
        self.sub = self.create_subscription(Odometry, in_topic, self._cb, 30)
        self.get_logger().info(
            f"Simulated wheel odom perturbation active: {in_topic} -> {out_topic} "
            f"(enable_noise={enable_noise}, seed={seed})"
        )

    def _cb(self, msg: Odometry):
        ex, ey, eyaw, evx, evy, ewz = self.model.step(
            msg.pose.pose.position.x,
            msg.pose.pose.position.y,
            yaw_from_quat(msg.pose.pose.orientation),
            msg.twist.twist.linear.x,
            msg.twist.twist.linear.y,
            msg.twist.twist.angular.z,
        )

        out = Odometry()
        out.header = msg.header
        out.child_frame_id = msg.child_frame_id
        out.pose.pose.position.x = ex
        out.pose.pose.position.y = ey
        out.pose.pose.position.z = msg.pose.pose.position.z
        qx, qy, qz, qw = quat_from_yaw(eyaw)
        out.pose.pose.orientation.x = qx
        out.pose.pose.orientation.y = qy
        out.pose.pose.orientation.z = qz
        out.pose.pose.orientation.w = qw
        out.pose.covariance = list(msg.pose.covariance)
        out.twist.twist.linear.x = evx
        out.twist.twist.linear.y = evy
        out.twist.twist.linear.z = msg.twist.twist.linear.z
        out.twist.twist.angular.x = msg.twist.twist.angular.x
        out.twist.twist.angular.y = msg.twist.twist.angular.y
        out.twist.twist.angular.z = ewz
        out.twist.covariance = list(msg.twist.covariance)
        self.pub.publish(out)


def main():
    rclpy.init()
    node = WheelOdomSimNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
