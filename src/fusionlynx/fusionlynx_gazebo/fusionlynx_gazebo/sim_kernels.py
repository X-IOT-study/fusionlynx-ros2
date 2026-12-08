"""High-throughput pure-NumPy simulation kernels for fusionlynx_gazebo.

Contains:
- PackedVoxelMap: bit-packed int64 voxel hash + pre-allocated contiguous float32 buffers
  for persistent_map_viz_node (eliminates O(V) dict->list->array copies and 2D sorts).
- convert_unilidar_cloud: strided zero-copy PointCloud2 view adapter for unilidar_4d_sim_node.
- WheelOdomNoiseModel: seeded mecanum slip and motion-scaled Gaussian noise integrator.
"""

import math
from typing import Dict, Optional, Tuple

import numpy as np

from .eval_core import wrap_angle

UNILIDAR_OUT_DTYPE = np.dtype(
    [
        ("x", "<f4"),
        ("y", "<f4"),
        ("z", "<f4"),
        ("intensity", "<f4"),
        ("ring", "<u2"),
        ("time", "<f4"),
    ]
)

_VOXEL_AXIS_BITS = 21
_VOXEL_AXIS_BIAS = np.int64(1 << (_VOXEL_AXIS_BITS - 1))
_VOXEL_AXIS_MAX = (1 << _VOXEL_AXIS_BITS) - 1


class PackedVoxelMap:
    """Contiguous float32 voxel accumulator indexed by bit-packed int64 (vx, vy, vz) keys.

    Supports integer voxel indices in [-2^20, 2^20 - 1] per axis (~+-41.9 km at 0.04 m).
    """

    def __init__(self, voxel_size: float = 0.04, max_voxels: int = 250000):
        if voxel_size <= 0.0:
            raise ValueError(f"voxel_size must be positive, got {voxel_size}")
        if max_voxels <= 0:
            raise ValueError(f"max_voxels must be positive, got {max_voxels}")
        self.voxel_size = float(voxel_size)
        self.inv_voxel_size = np.float32(1.0 / self.voxel_size)
        self.max_voxels = int(max_voxels)
        self._seen: set = set()
        self._pts_odom = np.empty((self.max_voxels, 3), dtype=np.float32)
        self._out_xyzi = np.empty((self.max_voxels, 4), dtype=np.float32)
        self._count = 0

    def __len__(self) -> int:
        return self._count

    def insert(self, pts_odom: np.ndarray) -> int:
        """Insert first-seen representative point for each novel voxel. Returns count added."""
        if self._count >= self.max_voxels or pts_odom.size == 0:
            return 0
        pts = np.asarray(pts_odom, dtype=np.float32)
        if pts.ndim != 2 or pts.shape[1] != 3:
            raise ValueError(f"Expected (N, 3) points, got shape {pts.shape}")

        grid = np.floor(pts * self.inv_voxel_size).astype(np.int64) + _VOXEL_AXIS_BIAS
        in_bounds = (
            (grid[:, 0] >= 0)
            & (grid[:, 0] <= _VOXEL_AXIS_MAX)
            & (grid[:, 1] >= 0)
            & (grid[:, 1] <= _VOXEL_AXIS_MAX)
            & (grid[:, 2] >= 0)
            & (grid[:, 2] <= _VOXEL_AXIS_MAX)
        )
        if not np.all(in_bounds):
            pts = pts[in_bounds]
            grid = grid[in_bounds]
            if len(grid) == 0:
                return 0

        packed = (
            (grid[:, 0] << (2 * _VOXEL_AXIS_BITS))
            | (grid[:, 1] << _VOXEL_AXIS_BITS)
            | grid[:, 2]
        ).tolist()

        seen = self._seen
        contains = seen.__contains__
        add = seen.add
        rem = self.max_voxels - self._count
        new_idx = []
        for idx, key in enumerate(packed):
            if not contains(key):
                add(key)
                new_idx.append(idx)
                if len(new_idx) == rem:
                    break

        n_new = len(new_idx)
        if n_new == 0:
            return 0
        self._pts_odom[self._count : self._count + n_new] = pts[new_idx]
        self._count += n_new
        return n_new

    def transform_to_xyzi(self, rot: np.ndarray, trans: np.ndarray) -> np.ndarray:
        """Rigidly transform stored odom points into map frame (intensity = map Z).

        Returns a view into the pre-allocated (count, 4) float32 buffer.
        """
        n = self._count
        if n == 0:
            return self._out_xyzi[:0]
        rot32 = np.asarray(rot, dtype=np.float32)
        trans32 = np.asarray(trans, dtype=np.float32)
        dst = self._out_xyzi[:n]
        np.matmul(self._pts_odom[:n], rot32.T, out=dst[:, :3])
        dst[:, :3] += trans32
        dst[:, 3] = dst[:, 2]
        return dst


def build_xyz_input_dtype(
    field_offsets: Dict[str, int],
    point_step: int,
) -> Tuple[np.dtype, bool]:
    """Build a zero-copy strided NumPy dtype matching PointCloud2 x/y/z/(intensity) offsets."""
    has_intensity = "intensity" in field_offsets and field_offsets["intensity"] + 4 <= point_step
    names = ["x", "y", "z"]
    formats = ["<f4", "<f4", "<f4"]
    offsets = [field_offsets["x"], field_offsets["y"], field_offsets["z"]]
    if has_intensity:
        names.append("intensity")
        formats.append("<f4")
        offsets.append(field_offsets["intensity"])
    dtype = np.dtype({"names": names, "formats": formats, "offsets": offsets, "itemsize": point_step})
    return dtype, has_intensity


def convert_unilidar_cloud(
    raw_bytes: bytes,
    n_pts: int,
    in_dtype: np.dtype,
    has_intensity: bool,
    min_elev: float,
    elev_span: float,
    num_rings: int,
) -> Tuple[bytes, int]:
    """Pack instantaneous Gazebo PointCloud2 bytes into unilidar_ros::Point (ring, time=0.0)."""
    if n_pts <= 0 or len(raw_bytes) < n_pts * in_dtype.itemsize:
        return b"", 0

    view = np.frombuffer(raw_bytes, dtype=in_dtype, count=n_pts)
    x = view["x"]
    y = view["y"]
    z = view["z"]
    finite = np.isfinite(x) & np.isfinite(y) & np.isfinite(z)
    n_valid = int(np.count_nonzero(finite))
    if n_valid == 0:
        return b"", 0

    xv = x[finite]
    yv = y[finite]
    zv = z[finite]
    iv = view["intensity"][finite] if has_intensity else np.full(n_valid, 100.0, dtype=np.float32)

    xy_norm = np.hypot(xv, yv)
    elev = np.arctan2(zv, np.maximum(xy_norm, np.float32(1e-6)))
    ring_scale = np.float32((num_rings - 1) / max(1e-6, elev_span))
    ring_f = np.clip((elev - np.float32(min_elev)) * ring_scale, 0.0, float(num_rings - 1))

    out_arr = np.empty(n_valid, dtype=UNILIDAR_OUT_DTYPE)
    out_arr["x"] = xv
    out_arr["y"] = yv
    out_arr["z"] = zv
    out_arr["intensity"] = iv
    out_arr["ring"] = np.rint(ring_f).astype(np.uint16)
    out_arr["time"] = 0.0
    return out_arr.tobytes(), n_valid


class WheelOdomNoiseModel:
    """Integrates noisy/slipped 2D wheel odometry from ideal kinematic increments."""

    def __init__(
        self,
        enable_noise: bool = True,
        seed: int = 42,
        linear_x_scale: float = 0.985,
        linear_y_scale: float = 0.94,
        yaw_scale: float = 0.990,
        linear_x_noise_std: float = 0.010,
        linear_y_noise_std: float = 0.020,
        yaw_noise_std: float = 0.010,
    ):
        self.enable_noise = bool(enable_noise)
        self.rng = np.random.default_rng(int(seed))
        self.linear_x_scale = float(linear_x_scale)
        self.linear_y_scale = float(linear_y_scale)
        self.yaw_scale = float(yaw_scale)
        self.linear_x_noise_std = float(linear_x_noise_std)
        self.linear_y_noise_std = float(linear_y_noise_std)
        self.yaw_noise_std = float(yaw_noise_std)

        self.prev_raw: Optional[Tuple[float, float, float]] = None
        self.est_x = 0.0
        self.est_y = 0.0
        self.est_yaw = 0.0

    def step(
        self,
        raw_x: float,
        raw_y: float,
        raw_yaw: float,
        vx: float,
        vy: float,
        wz: float,
    ) -> Tuple[float, float, float, float, float, float]:
        if not self.enable_noise:
            self.prev_raw = (raw_x, raw_y, raw_yaw)
            self.est_x, self.est_y, self.est_yaw = raw_x, raw_y, raw_yaw
            return raw_x, raw_y, raw_yaw, vx, vy, wz

        if self.prev_raw is None:
            self.prev_raw = (raw_x, raw_y, raw_yaw)
            self.est_x, self.est_y, self.est_yaw = raw_x, raw_y, raw_yaw
            return self.est_x, self.est_y, self.est_yaw, vx, vy, wz

        px, py, pyaw = self.prev_raw
        dx_w = raw_x - px
        dy_w = raw_y - py
        dyaw = wrap_angle(raw_yaw - pyaw)
        self.prev_raw = (raw_x, raw_y, raw_yaw)

        c0 = math.cos(pyaw)
        s0 = math.sin(pyaw)
        dx_b = c0 * dx_w + s0 * dy_w
        dy_b = -s0 * dx_w + c0 * dy_w
        ds = math.hypot(dx_b, dy_b)

        if ds > 1e-7 or abs(dyaw) > 1e-7:
            dx_noisy = dx_b * self.linear_x_scale + float(
                self.rng.normal(0.0, self.linear_x_noise_std * math.sqrt(max(ds, 1e-6)))
            ) * (1.0 if ds > 1e-7 else 0.0)
            dy_noisy = dy_b * self.linear_y_scale + float(
                self.rng.normal(0.0, self.linear_y_noise_std * math.sqrt(max(ds, 1e-6)))
            ) * (1.0 if ds > 1e-7 else 0.0)
            dyaw_noisy = dyaw * self.yaw_scale + float(
                self.rng.normal(
                    0.0,
                    self.yaw_noise_std * math.sqrt(max(abs(dyaw) + 0.5 * ds, 1e-6)),
                )
            )
            mid_yaw = self.est_yaw + 0.5 * dyaw_noisy
            cm = math.cos(mid_yaw)
            sm = math.sin(mid_yaw)
            self.est_x += cm * dx_noisy - sm * dy_noisy
            self.est_y += sm * dx_noisy + cm * dy_noisy
            self.est_yaw = wrap_angle(self.est_yaw + dyaw_noisy)

        return (
            self.est_x,
            self.est_y,
            self.est_yaw,
            vx * self.linear_x_scale,
            vy * self.linear_y_scale,
            wz * self.yaw_scale,
        )
