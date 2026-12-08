#!/usr/bin/env python3
"""Persistent 3D Map & Full Trajectory Path Publisher for FusionLynx Gazebo SLAM.

Maintains a never-decaying, voxel-filtered 3D point cloud map in the `map` frame
(/fusionlynx/persistent_map_cloud) and complete trajectory paths
(/fusionlynx/fused_path, /fusionlynx/gt_path) with Transient Local QoS.

Key anti-ghosting guarantees:
1. Exact-timestamp TF lookup (`odom -> src_frame` at `msg.header.stamp`), never
   latest-time `Time()`, eliminating rotational lag ghosting.
2. Angular-velocity gating (`|wz| <= max_wz`) so fast in-place turns do not smear
   distant wall voxels.
3. Voxel accumulation in `odom` frame followed by a single rigid `map -> odom`
   transform on publish, so RTAB-Map graph refinements shift the entire 3D map
   rigidly without creating double-wall ghosting.
"""

import math
from typing import Dict, Tuple

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2, PointField
import tf2_ros


def _quat_to_rot_matrix(x: float, y: float, z: float, w: float) -> np.ndarray:
    xx, yy, zz = x * x, y * y, z * z
    xy, xz, yz = x * y, x * z, y * z
    wx, wy, wz = w * x, w * y, w * z
    return np.array(
        [
            [1.0 - 2.0 * (yy + zz), 2.0 * (xy - wz), 2.0 * (xz + wy)],
            [2.0 * (xy + wz), 1.0 - 2.0 * (xx + zz), 2.0 * (yz - wx)],
            [2.0 * (xz - wy), 2.0 * (yz + wx), 1.0 - 2.0 * (xx + yy)],
        ],
        dtype=np.float32,
    )


class PersistentMapVizNode(Node):
    def __init__(self):
        super().__init__("persistent_map_viz_node")
        self.declare_parameter("scan_topic", "/fast_lio/cloud_registered_body")
        self.declare_parameter("map_frame", "map")
        self.declare_parameter("odom_frame", "odom")
        self.declare_parameter("voxel_size", 0.05)
        self.declare_parameter("min_z", 0.08)
        self.declare_parameter("max_z", 2.50)
        self.declare_parameter("max_range", 14.0)
        self.declare_parameter("max_voxels", 250000)
        self.declare_parameter("max_wz", 0.40)

        self.scan_topic = str(self.get_parameter("scan_topic").value)
        self.map_frame = str(self.get_parameter("map_frame").value)
        self.odom_frame = str(self.get_parameter("odom_frame").value)
        self.voxel_size = float(self.get_parameter("voxel_size").value)
        self.min_z = float(self.get_parameter("min_z").value)
        self.max_z = float(self.get_parameter("max_z").value)
        self.max_range = float(self.get_parameter("max_range").value)
        self.max_voxels = int(self.get_parameter("max_voxels").value)
        self.max_wz = float(self.get_parameter("max_wz").value)

        self.tf_buffer = tf2_ros.Buffer(cache_time=Duration(seconds=15.0))
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        # Persistent voxel dictionary in consistent `odom` frame: (vx, vy, vz) -> (x, y, z)
        self.voxels: Dict[Tuple[int, int, int], Tuple[float, float, float]] = {}
        self.dirty_cloud = False
        self.last_map_to_odom_key = None
        self.current_wz = 0.0

        self.fused_path = Path()
        self.fused_path.header.frame_id = self.map_frame
        self.last_fused_xy = None

        self.gt_path = Path()
        self.gt_path.header.frame_id = self.map_frame
        self.gt_origin = None
        self.last_gt_xy = None

        latched_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        sensor_qos = QoSProfile(
            depth=5,
            reliability=ReliabilityPolicy.BEST_EFFORT,
        )

        self.cloud_pub = self.create_publisher(
            PointCloud2, "/fusionlynx/persistent_map_cloud", latched_qos
        )
        self.fused_path_pub = self.create_publisher(
            Path, "/fusionlynx/fused_path", latched_qos
        )
        self.gt_path_pub = self.create_publisher(
            Path, "/fusionlynx/gt_path", latched_qos
        )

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
        if n_pts == 0 or len(self.voxels) >= self.max_voxels:
            return

        # Gate fast spins (still allow initial map build when voxel count is small)
        if len(self.voxels) > 2000 and abs(self.current_wz) > self.max_wz:
            return

        src_frame = msg.header.frame_id or "body"
        stamp_time = rclpy.time.Time.from_msg(msg.header.stamp)
        try:
            # Exact-timestamp TF lookup in high-rate odom frame (eliminates rotational lag ghosting)
            tf = self.tf_buffer.lookup_transform(
                self.odom_frame, src_frame, stamp_time, timeout=Duration(seconds=0.05)
            )
        except Exception:
            return

        field_offsets = {f.name: f.offset for f in msg.fields}
        if "x" not in field_offsets or "y" not in field_offsets or "z" not in field_offsets:
            return

        step = msg.point_step
        buf = np.frombuffer(msg.data, dtype=np.uint8)
        if buf.size < n_pts * step:
            return
        rows = buf[: n_pts * step].reshape(n_pts, step)

        x = rows[:, field_offsets["x"] : field_offsets["x"] + 4].view(np.float32).ravel()
        y = rows[:, field_offsets["y"] : field_offsets["y"] + 4].view(np.float32).ravel()
        z = rows[:, field_offsets["z"] : field_offsets["z"] + 4].view(np.float32).ravel()

        r2 = x * x + y * y + z * z
        valid = np.isfinite(r2) & (r2 > 0.16) & (r2 < self.max_range * self.max_range)
        if not np.any(valid):
            return

        pts = np.stack((x[valid], y[valid], z[valid]), axis=1)
        t = tf.transform.translation
        q = tf.transform.rotation
        rot = _quat_to_rot_matrix(q.x, q.y, q.z, q.w)
        trans = np.array([t.x, t.y, t.z], dtype=np.float32)

        pts_odom = pts @ rot.T + trans
        z_mask = (pts_odom[:, 2] >= self.min_z) & (pts_odom[:, 2] <= self.max_z)
        pts_odom = pts_odom[z_mask]
        if pts_odom.shape[0] == 0:
            return

        inv_v = 1.0 / self.voxel_size
        keys = np.floor(pts_odom * inv_v).astype(np.int32)
        _, unique_idx = np.unique(keys, axis=0, return_index=True)
        added = False
        for idx in unique_idx:
            key = (int(keys[idx, 0]), int(keys[idx, 1]), int(keys[idx, 2]))
            if key not in self.voxels:
                self.voxels[key] = (
                    float(pts_odom[idx, 0]),
                    float(pts_odom[idx, 1]),
                    float(pts_odom[idx, 2]),
                )
                added = True
        if added:
            self.dirty_cloud = True

    def _odom_cb(self, msg: Odometry):
        self.current_wz = float(msg.twist.twist.angular.z)
        px = msg.pose.pose.position.x
        py = msg.pose.pose.position.y
        pz = msg.pose.pose.position.z
        try:
            tf = self.tf_buffer.lookup_transform(
                self.map_frame, msg.header.frame_id or self.odom_frame, rclpy.time.Time()
            )
            t = tf.transform.translation
            q = tf.transform.rotation
            rot = _quat_to_rot_matrix(q.x, q.y, q.z, q.w)
            p_map = rot @ np.array([px, py, pz], dtype=np.float32) + np.array(
                [t.x, t.y, t.z], dtype=np.float32
            )
            mx, my, mz = float(p_map[0]), float(p_map[1]), float(p_map[2])
        except Exception:
            mx, my, mz = px, py, pz

        if self.last_fused_xy is None or math.hypot(mx - self.last_fused_xy[0], my - self.last_fused_xy[1]) >= 0.04:
            ps = PoseStamped()
            ps.header.frame_id = self.map_frame
            ps.header.stamp = msg.header.stamp
            ps.pose.position.x = mx
            ps.pose.position.y = my
            ps.pose.position.z = mz + 0.08
            ps.pose.orientation = msg.pose.pose.orientation
            self.fused_path.poses.append(ps)
            self.last_fused_xy = (mx, my)

    def _gt_cb(self, msg: Odometry):
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        if self.gt_origin is None:
            self.gt_origin = (x, y)
        gx = x - self.gt_origin[0]
        gy = y - self.gt_origin[1]
        if self.last_gt_xy is None or math.hypot(gx - self.last_gt_xy[0], gy - self.last_gt_xy[1]) >= 0.04:
            ps = PoseStamped()
            ps.header.frame_id = self.map_frame
            ps.header.stamp = msg.header.stamp
            ps.pose.position.x = gx
            ps.pose.position.y = gy
            ps.pose.position.z = 0.04
            ps.pose.orientation = msg.pose.pose.orientation
            self.gt_path.poses.append(ps)
            self.last_gt_xy = (gx, gy)

    def _publish_cloud(self):
        if not self.voxels:
            return
        # Apply single rigid map -> odom transform so RTAB-Map updates never cause double walls
        rot = np.eye(3, dtype=np.float32)
        trans = np.zeros(3, dtype=np.float32)
        tf_key = None
        try:
            tf = self.tf_buffer.lookup_transform(
                self.map_frame, self.odom_frame, rclpy.time.Time()
            )
            t = tf.transform.translation
            q = tf.transform.rotation
            rot = _quat_to_rot_matrix(q.x, q.y, q.z, q.w)
            trans = np.array([t.x, t.y, t.z], dtype=np.float32)
            tf_key = (round(t.x, 3), round(t.y, 3), round(q.z, 4), round(q.w, 4))
        except Exception:
            pass

        if not self.dirty_cloud and tf_key == self.last_map_to_odom_key:
            return

        pts_odom = np.asarray(list(self.voxels.values()), dtype=np.float32)
        pts_map = pts_odom @ rot.T + trans
        out = np.empty((pts_map.shape[0], 4), dtype=np.float32)
        out[:, :3] = pts_map
        out[:, 3] = pts_map[:, 2]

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
        rclpy.shutdown()


if __name__ == "__main__":
    main()
