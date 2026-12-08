#!/usr/bin/env python3
"""UniLidar L2 PointCloud2 schema adapter for Gazebo Classic 11 simulation.

Converts Gazebo's instantaneous 3D PointXYZI stream (/unilidar/cloud_raw) into the
binary unilidar_ros::Point layout expected by FAST-LIO (lidar_type: 5, UNILIDAR):
  x, y, z, intensity (float32), ring (uint16, 0..35), time (float32, 0.0 s).
"""

import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2, PointField

from fusionlynx_gazebo.sim_kernels import (
    UNILIDAR_OUT_DTYPE,
    build_xyz_input_dtype,
    convert_unilidar_cloud,
)

UNILIDAR_4D_FIELDS = [
    PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
    PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
    PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
    PointField(name="intensity", offset=12, datatype=PointField.FLOAT32, count=1),
    PointField(name="ring", offset=16, datatype=PointField.UINT16, count=1),
    PointField(name="time", offset=18, datatype=PointField.FLOAT32, count=1),
]


class Unilidar4DSimNode(Node):
    def __init__(self):
        super().__init__("unilidar_4d_sim_node")
        self.declare_parameter("input_topic", "/unilidar/cloud_raw")
        self.declare_parameter("output_topic", "/unilidar/cloud")
        self.declare_parameter("num_rings", 36)
        self.declare_parameter("min_elev_deg", -6.0)
        self.declare_parameter("max_elev_deg", 90.0)

        in_topic = str(self.get_parameter("input_topic").value)
        out_topic = str(self.get_parameter("output_topic").value)
        self.num_rings = int(self.get_parameter("num_rings").value)
        self.min_elev = math.radians(float(self.get_parameter("min_elev_deg").value))
        self.elev_span = max(
            1e-3, math.radians(float(self.get_parameter("max_elev_deg").value)) - self.min_elev
        )

        self._in_dtype_sig = None
        self._in_dtype = None
        self._has_intensity = False

        self.pub = self.create_publisher(PointCloud2, out_topic, qos_profile_sensor_data)
        self.sub = self.create_subscription(PointCloud2, in_topic, self._cb, qos_profile_sensor_data)
        self.get_logger().info(
            f"UniLidar L2 schema adapter active: {in_topic} -> {out_topic} "
            f"(rings={self.num_rings}, time=0.0s instantaneous raycast)"
        )

    def _cb(self, msg: PointCloud2):
        n_pts = msg.width * msg.height
        if n_pts == 0:
            return

        sig = (msg.point_step, tuple((f.name, f.offset) for f in msg.fields))
        if sig != self._in_dtype_sig:
            offsets = {f.name: f.offset for f in msg.fields}
            if "x" not in offsets or "y" not in offsets or "z" not in offsets:
                return
            self._in_dtype, self._has_intensity = build_xyz_input_dtype(offsets, msg.point_step)
            self._in_dtype_sig = sig

        out_bytes, n_valid = convert_unilidar_cloud(
            msg.data,
            n_pts,
            self._in_dtype,
            self._has_intensity,
            self.min_elev,
            self.elev_span,
            self.num_rings,
        )
        if n_valid == 0:
            return

        out = PointCloud2()
        out.header = msg.header
        out.height = 1
        out.width = n_valid
        out.fields = UNILIDAR_4D_FIELDS
        out.is_bigendian = False
        out.point_step = UNILIDAR_OUT_DTYPE.itemsize
        out.row_step = out.point_step * n_valid
        out.is_dense = True
        out.data = out_bytes
        self.pub.publish(out)


def main():
    rclpy.init()
    node = Unilidar4DSimNode()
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
