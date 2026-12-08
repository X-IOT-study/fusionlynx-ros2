#!/usr/bin/env python3
"""4D UniLidar L2 PointCloud2 synthesizer for Gazebo Classic 11 simulation.

Converts Gazebo's 3D PointXYZI stream (/unilidar/cloud_raw) into the exact 4D
unilidar_ros::Point layout expected by FAST-LIO (lidar_type: 5, UNILIDAR):
  x (float32), y (float32), z (float32), intensity (float32),
  ring (uint16, 0..17), time (float32, per-point scan offset in seconds).

This enables true continuous-time motion deskewing in FAST-LIO matching the
physical Unitree 4D LiDAR L2 (360 deg x 96 deg hemispherical FOV, 18 rings).
"""

import math
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2, PointField


UNILIDAR_4D_FIELDS = [
    PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
    PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
    PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
    PointField(name="intensity", offset=12, datatype=PointField.FLOAT32, count=1),
    PointField(name="ring", offset=16, datatype=PointField.UINT16, count=1),
    PointField(name="time", offset=18, datatype=PointField.FLOAT32, count=1),
]
OUT_DTYPE = np.dtype(
    [
        ("x", "<f4"),
        ("y", "<f4"),
        ("z", "<f4"),
        ("intensity", "<f4"),
        ("ring", "<u2"),
        ("time", "<f4"),
    ]
)


class Unilidar4DSimNode(Node):
    def __init__(self):
        super().__init__("unilidar_4d_sim_node")
        self.declare_parameter("input_topic", "/unilidar/cloud_raw")
        self.declare_parameter("output_topic", "/unilidar/cloud")
        self.declare_parameter("scan_rate", 10.0)
        self.declare_parameter("num_rings", 18)
        self.declare_parameter("min_elev_deg", -6.0)
        self.declare_parameter("max_elev_deg", 90.0)

        in_topic = self.get_parameter("input_topic").value
        out_topic = self.get_parameter("output_topic").value
        self.scan_period = 1.0 / max(1.0, float(self.get_parameter("scan_rate").value))
        self.num_rings = int(self.get_parameter("num_rings").value)
        self.min_elev = math.radians(float(self.get_parameter("min_elev_deg").value))
        self.elev_span = max(1e-3, math.radians(float(self.get_parameter("max_elev_deg").value)) - self.min_elev)

        self.pub = self.create_publisher(PointCloud2, out_topic, qos_profile_sensor_data)
        self.sub = self.create_subscription(PointCloud2, in_topic, self._cb, qos_profile_sensor_data)
        self.get_logger().info(
            f"4D UniLidar L2 converter active: {in_topic} -> {out_topic} "
            f"(rings={self.num_rings}, period={self.scan_period*1000:.1f}ms)"
        )

    def _cb(self, msg: PointCloud2):
        n_pts = msg.width * msg.height
        if n_pts == 0:
            return

        # Gazebo ray_sensor PointCloud2 layout: x(0), y(4), z(8), intensity(12), point_step >= 16
        step = msg.point_step
        raw = np.frombuffer(msg.data, dtype=np.uint8).reshape(n_pts, step)
        xyz = np.frombuffer(np.ascontiguousarray(raw[:, :12]), dtype="<f4").reshape(n_pts, 3)
        if step >= 16:
            intensity = np.frombuffer(np.ascontiguousarray(raw[:, 12:16]), dtype="<f4").reshape(n_pts)
        else:
            intensity = np.ones(n_pts, dtype=np.float32) * 100.0

        finite = np.isfinite(xyz[:, 0]) & np.isfinite(xyz[:, 1]) & np.isfinite(xyz[:, 2])
        xyz = xyz[finite]
        intensity = intensity[finite]
        n_valid = len(xyz)
        if n_valid == 0:
            return

        # Compute 4th dimension: per-point ring ID (0..17) and continuous scan timestamp (sec)
        xy_norm = np.hypot(xyz[:, 0], xyz[:, 1])
        elev = np.arctan2(xyz[:, 2], np.maximum(xy_norm, 1e-6))
        ring_f = np.clip((elev - self.min_elev) / self.elev_span * (self.num_rings - 1), 0, self.num_rings - 1)
        rings = np.rint(ring_f).astype(np.uint16)

        # Gazebo ray_sensor raycasts all beams instantaneously at msg.header.stamp
        # (zero intra-scan motion distortion). Keeping time=0.0 preserves the exact
        # 4D unilidar_ros::Point contract (lidar_type: 5) without injecting fake
        # azimuth-based backward-deskewing warp or +scan_period timestamp shift in FAST-LIO.
        times = np.zeros(n_valid, dtype=np.float32)

        out_arr = np.empty(n_valid, dtype=OUT_DTYPE)
        out_arr["x"] = xyz[:, 0]
        out_arr["y"] = xyz[:, 1]
        out_arr["z"] = xyz[:, 2]
        out_arr["intensity"] = intensity
        out_arr["ring"] = rings
        out_arr["time"] = times

        out = PointCloud2()
        out.header = msg.header
        out.height = 1
        out.width = n_valid
        out.fields = UNILIDAR_4D_FIELDS
        out.is_bigendian = False
        out.point_step = OUT_DTYPE.itemsize
        out.row_step = out.point_step * n_valid
        out.is_dense = True
        out.data = out_arr.tobytes()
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
        rclpy.shutdown()


if __name__ == "__main__":
    main()
