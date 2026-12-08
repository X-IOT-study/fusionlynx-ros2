#!/usr/bin/env python3
"""RViz-Only 3D Point-Cloud & Path Visualization Overlay for FusionLynx Gazebo.

Visualization helper only (not an authoritative SLAM map; publishes no TF and no
/map; excluded from quantitative SLAM evaluation). RTAB-Map remains the single
authoritative mapper.
"""

import math
from typing import Optional, Tuple

import numpy as np
import rclpy
import tf2_ros
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2, PointField

from fusionlynx_gazebo.eval_core import (
    quat_from_yaw,
    quat_mul,
    quat_to_rot_matrix,
    se2_relative_to_origin,
    yaw_from_quat,
)
from fusionlynx_gazebo.sim_kernels import PackedVoxelMap, build_xyz_input_dtype


class PersistentMapVizNode(Node):
    def __init__(self):
        super().__init__("persistent_map_viz_node")
        self.declare_parameter("scan_topic", "/fast_lio/cloud_registered_body")
        self.declare_parameter("map_frame", "map")
        self.declare_parameter("odom_frame", "odom")
        self.declare_parameter("voxel_size", 0.04)
        self.declare_parameter("min_z", 0.08)
        self.declare_parameter("max_z", 2.50)
        self.declare_parameter("max_range", 14.0)
        self.declare_parameter("max_voxels", 250000)
        self.declare_parameter("max_wz", 0.40)

        self.scan_topic = str(self.get_parameter("scan_topic").value)
        self.map_frame = str(self.get_parameter("map_frame").value)
        self.odom_frame = str(self.get_parameter("odom_frame").value)
        self.min_z = float(self.get_parameter("min_z").value)
        self.max_z = float(self.get_parameter("max_z").value)
        self.max_range_sq = float(self.get_parameter("max_range").value) ** 2
        self.max_wz = float(self.get_parameter("max_wz").value)

        self.voxel_map = PackedVoxelMap(
            voxel_size=float(self.get_parameter("voxel_size").value),
            max_voxels=int(self.get_parameter("max_voxels").value),
        )
        self._in_dtype_sig = None
        self._in_dtype = None

        self.tf_buffer = tf2_ros.Buffer(cache_time=Duration(seconds=15.0))
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.dirty_cloud = False
        self.last_map_to_odom_key = None
        self.current_wz = 0.0

        self.fused_path = Path()
        self.fused_path.header.frame_id = self.map_frame
        self.last_fused_xy: Optional[Tuple[float, float]] = None

        self.gt_path = Path()
        self.gt_path.header.frame_id = self.map_frame
        self.gt_origin: Optional[Tuple[float, float, float]] = None
        self.last_gt_xy: Optional[Tuple[float, float]] = None

        latched_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        sensor_qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)

        self.cloud_pub = self.create_publisher(PointCloud2, "/fusionlynx/persistent_map_cloud", latched_qos)
        self.fused_path_pub = self.create_publisher(Path, "/fusionlynx/fused_path", latched_qos)
        self.gt_path_pub = self.create_publisher(Path, "/fusionlynx/gt_path", latched_qos)

        self.create_subscription(PointCloud2, self.scan_topic, self._scan_cb, sensor_qos)
        self.create_subscription(Odometry, "/odom", self._odom_cb, 30)
        self.create_subscription(Odometry, "/sim/ground_truth/odom", self._gt_cb, 30)

        self.create_timer(0.5, self._publish_cloud)
        self.create_timer(0.2, self._publish_paths)

        self.fields = [
            PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
            PointField(name="intensity", offset=12, datatype=PointField.FLOAT32, count=1),
        ]

    def _scan_cb(self, msg: PointCloud2):
        n_pts = msg.width * msg.height
        if n_pts == 0 or len(self.voxel_map) >= self.voxel_map.max_voxels:
            return
        if len(self.voxel_map) > 2000 and abs(self.current_wz) > self.max_wz:
            return

        src_frame = msg.header.frame_id or "body"
        stamp_time = rclpy.time.Time.from_msg(msg.header.stamp)
        try:
            tf = self.tf_buffer.lookup_transform(
                self.odom_frame, src_frame, stamp_time, timeout=Duration(seconds=0.0)
            )
        except Exception:
            return

        sig = (msg.point_step, tuple((f.name, f.offset) for f in msg.fields))
        if sig != self._in_dtype_sig:
            offsets = {f.name: f.offset for f in msg.fields}
            if "x" not in offsets or "y" not in offsets or "z" not in offsets:
                return
            self._in_dtype, _ = build_xyz_input_dtype(offsets, msg.point_step)
            self._in_dtype_sig = sig

        if len(msg.data) < n_pts * msg.point_step:
            return

        view = np.frombuffer(msg.data, dtype=self._in_dtype, count=n_pts)
        x, y, z = view["x"], view["y"], view["z"]
        r2 = x * x + y * y + z * z
        valid = np.isfinite(r2) & (r2 > 0.16) & (r2 < self.max_range_sq)
        if not np.any(valid):
            return

        pts = np.column_stack((x[valid], y[valid], z[valid]))
        t = tf.transform.translation
        q = tf.transform.rotation
        rot = quat_to_rot_matrix(q.x, q.y, q.z, q.w)
        trans = np.array([t.x, t.y, t.z], dtype=np.float32)

        pts_odom = pts @ rot.T + trans
        z_mask = (pts_odom[:, 2] >= self.min_z) & (pts_odom[:, 2] <= self.max_z)
        if np.any(z_mask) and self.voxel_map.insert(pts_odom[z_mask]) > 0:
            self.dirty_cloud = True

    def _odom_cb(self, msg: Odometry):
        self.current_wz = float(msg.twist.twist.angular.z)
        px, py, pz = msg.pose.pose.position.x, msg.pose.pose.position.y, msg.pose.pose.position.z
        oq = msg.pose.pose.orientation
        mq = (oq.x, oq.y, oq.z, oq.w)
        try:
            tf = self.tf_buffer.lookup_transform(
                self.map_frame, msg.header.frame_id or self.odom_frame, rclpy.time.Time()
            )
            t = tf.transform.translation
            q = tf.transform.rotation
            rot = quat_to_rot_matrix(q.x, q.y, q.z, q.w)
            p_map = rot @ np.array([px, py, pz], dtype=np.float32) + np.array([t.x, t.y, t.z], dtype=np.float32)
            mx, my, mz = float(p_map[0]), float(p_map[1]), float(p_map[2])
            mq = quat_mul((q.x, q.y, q.z, q.w), mq)
        except Exception:
            mx, my, mz = px, py, pz

        if self.last_fused_xy is None or math.hypot(mx - self.last_fused_xy[0], my - self.last_fused_xy[1]) >= 0.04:
            ps = PoseStamped()
            ps.header.frame_id = self.map_frame
            ps.header.stamp = msg.header.stamp
            ps.pose.position.x, ps.pose.position.y, ps.pose.position.z = mx, my, mz + 0.08
            ps.pose.orientation.x, ps.pose.orientation.y, ps.pose.orientation.z, ps.pose.orientation.w = mq
            self.fused_path.poses.append(ps)
            self.last_fused_xy = (mx, my)

    def _gt_cb(self, msg: Odometry):
        x, y = msg.pose.pose.position.x, msg.pose.pose.position.y
        yaw = yaw_from_quat(msg.pose.pose.orientation)
        if self.gt_origin is None:
            self.gt_origin = (x, y, yaw)
        gx, gy, gyaw = se2_relative_to_origin(x, y, yaw, self.gt_origin)
        if self.last_gt_xy is None or math.hypot(gx - self.last_gt_xy[0], gy - self.last_gt_xy[1]) >= 0.04:
            ps = PoseStamped()
            ps.header.frame_id = self.map_frame
            ps.header.stamp = msg.header.stamp
            ps.pose.position.x, ps.pose.position.y, ps.pose.position.z = gx, gy, 0.04
            qx, qy, qz, qw = quat_from_yaw(gyaw)
            ps.pose.orientation.x, ps.pose.orientation.y, ps.pose.orientation.z, ps.pose.orientation.w = qx, qy, qz, qw
            self.gt_path.poses.append(ps)
            self.last_gt_xy = (gx, gy)

    def _publish_cloud(self):
        if len(self.voxel_map) == 0:
            return
        rot = np.eye(3, dtype=np.float32)
        trans = np.zeros(3, dtype=np.float32)
        tf_key = None
        try:
            tf = self.tf_buffer.lookup_transform(self.map_frame, self.odom_frame, rclpy.time.Time())
            t = tf.transform.translation
            q = tf.transform.rotation
            rot = quat_to_rot_matrix(q.x, q.y, q.z, q.w)
            trans = np.array([t.x, t.y, t.z], dtype=np.float32)
            tf_key = (round(t.x, 3), round(t.y, 3), round(t.z, 3), round(q.z, 4), round(q.w, 4))
        except Exception:
            pass

        if not self.dirty_cloud and tf_key == self.last_map_to_odom_key:
            return

        out = self.voxel_map.transform_to_xyzi(rot, trans)
        msg = PointCloud2()
        msg.header.frame_id = self.map_frame
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.height = 1
        msg.width = int(out.shape[0])
        msg.fields = self.fields
        msg.is_bigendian = False
        msg.point_step = 16
        msg.row_step = 16 * msg.width
        msg.is_dense = True
        msg.data = out.tobytes()
        self.cloud_pub.publish(msg)
        self.dirty_cloud = False
        self.last_map_to_odom_key = tf_key

    def _publish_paths(self):
        now = self.get_clock().now().to_msg()
        if self.fused_path.poses:
            self.fused_path.header.stamp = now
            self.fused_path_pub.publish(self.fused_path)
        if self.gt_path.poses:
            self.gt_path.header.stamp = now
            self.gt_path_pub.publish(self.gt_path)


def main():
    rclpy.init()
    node = PersistentMapVizNode()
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
