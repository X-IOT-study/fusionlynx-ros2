#!/usr/bin/env python3
"""Unit and randomized property/equivalence tests for fusionlynx_gazebo kernels."""

import json
import math
import sys
import tempfile
import unittest
from pathlib import Path

import numpy as np

PKG_ROOT = Path(__file__).resolve().parent.parent
if str(PKG_ROOT) not in sys.path:
    sys.path.insert(0, str(PKG_ROOT))

from fusionlynx_gazebo.eval_core import (  # noqa: E402
    compute_se2_rpe,
    compute_synced_ate,
    lio_pose_to_base_in_cam,
    occupancy_grid_to_pgm_and_yaml,
    quat_to_rot_matrix,
    recompute_from_saved_dir,
    se2_relative_to_origin,
    wrap_angle,
)
from fusionlynx_gazebo.sim_kernels import (  # noqa: E402
    UNILIDAR_OUT_DTYPE,
    PackedVoxelMap,
    WheelOdomNoiseModel,
    build_xyz_input_dtype,
    convert_unilidar_cloud,
)


def _reference_se2_rpe(est_arr: np.ndarray, gt_arr: np.ndarray, delta_t: float = 1.0):
    gt_s = gt_arr[np.argsort(gt_arr[:, 0])]
    est_s = est_arr[np.argsort(est_arr[:, 0])]
    e = est_s[(est_s[:, 0] >= gt_s[0, 0]) & (est_s[:, 0] <= gt_s[-1, 0])]
    if len(e) < 2:
        return None
    t = e[:, 0]
    gt_x = np.interp(t, gt_s[:, 0], gt_s[:, 1])
    gt_y = np.interp(t, gt_s[:, 0], gt_s[:, 2])
    gt_yaw = np.interp(t, gt_s[:, 0], np.unwrap(gt_s[:, 3]))
    sq = []
    for i in range(len(t)):
        j = int(np.searchsorted(t, t[i] + delta_t, side="left"))
        if j >= len(t):
            break
        ce, se = math.cos(e[i, 3]), math.sin(e[i, 3])
        dex, dey = e[j, 1] - e[i, 1], e[j, 2] - e[i, 2]
        cg, sg = math.cos(gt_yaw[i]), math.sin(gt_yaw[i])
        dgx, dgy = gt_x[j] - gt_x[i], gt_y[j] - gt_y[i]
        ex = (ce * dex + se * dey) - (cg * dgx + sg * dgy)
        ey = (-se * dex + ce * dey) - (-sg * dgx + cg * dgy)
        sq.append(ex * ex + ey * ey)
    return float(np.sqrt(np.mean(sq))) if sq else None


def _rigid_transform_traj(traj: np.ndarray, dx: float, dy: float, dtheta: float) -> np.ndarray:
    c, s = math.cos(dtheta), math.sin(dtheta)
    out = traj.copy()
    x, y = traj[:, 1], traj[:, 2]
    out[:, 1] = c * x - s * y + dx
    out[:, 2] = s * x + c * y + dy
    out[:, 3] = np.arctan2(np.sin(traj[:, 3] + dtheta), np.cos(traj[:, 3] + dtheta))
    return out


class TestGazeboEvalAndSim(unittest.TestCase):
    def test_se2_relative_to_origin_nonzero_spawn_yaw(self):
        origin = (2.0, -1.0, math.pi / 2.0)
        rx, ry, ryaw = se2_relative_to_origin(2.0, 2.0, math.pi, origin)
        self.assertAlmostEqual(rx, 3.0, places=9)
        self.assertAlmostEqual(ry, 0.0, places=9)
        self.assertAlmostEqual(ryaw, math.pi / 2.0, places=9)

    def test_lio_pose_to_base_removes_static_offset_and_lever_arm(self):
        lidar_to_base_xy = (-0.00312585, 0.00736404)
        lidar_to_base_yaw = -1.1693706
        t_base_lidar = np.array([0.008, 0.0])
        yaw_bl = 1.1693706
        offset_t_l_i = np.array([0.007698, 0.014655])

        def sim_fast_lio_pose(base_x: float, base_y: float, base_yaw: float):
            c0, s0 = math.cos(-yaw_bl), math.sin(-yaw_bl)
            r_ci_b0 = np.array([[c0, -s0], [s0, c0]])
            c_b, s_b = math.cos(base_yaw), math.sin(base_yaw)
            r_b0_bt = np.array([[c_b, -s_b], [s_b, c_b]])
            p_b0_lt = np.array([base_x, base_y]) + r_b0_bt @ t_base_lidar
            p_ci_lt = r_ci_b0 @ (p_b0_lt - t_base_lidar) + offset_t_l_i
            return float(p_ci_lt[0]), float(p_ci_lt[1]), base_yaw

        l0 = sim_fast_lio_pose(0.0, 0.0, 0.0)
        b0 = lio_pose_to_base_in_cam(*l0, lidar_to_base_xy, lidar_to_base_yaw)
        a0 = se2_relative_to_origin(*b0, b0)
        self.assertAlmostEqual(a0[0], 0.0, places=6)
        self.assertAlmostEqual(a0[1], 0.0, places=6)
        self.assertAlmostEqual(a0[2], 0.0, places=6)

        l1 = sim_fast_lio_pose(6.4, -2.4, math.pi)
        b1 = lio_pose_to_base_in_cam(*l1, lidar_to_base_xy, lidar_to_base_yaw)
        ax, ay, ayaw = se2_relative_to_origin(*b1, b0)
        self.assertAlmostEqual(ax, 6.4, places=5)
        self.assertAlmostEqual(ay, -2.4, places=5)
        self.assertLess(abs(wrap_angle(ayaw - math.pi)), 1e-6)

    def test_compute_synced_ate_overlap_and_empty_handling(self):
        gt = np.array([[4.0, 2.0, 0.0, 0.0], [2.0, 0.0, 0.0, 0.0], [3.0, 1.0, 0.0, 0.0]])
        est = np.array([[0.5, 99.0, 99.0, 0.0], [2.5, 0.5, 0.02, 0.0], [3.5, 1.5, 0.02, 0.0]])
        series, (rmse, mean, mx) = compute_synced_ate(est, gt)
        self.assertEqual(series.shape, (2, 2))
        self.assertAlmostEqual(rmse, 0.02, places=9)
        self.assertAlmostEqual(mean, 0.02, places=9)
        self.assertAlmostEqual(mx, 0.02, places=9)

        disjoint = np.array([[10.0, 0.0, 0.0, 0.0], [11.0, 1.0, 0.0, 0.0]])
        s_empty, stats_empty = compute_synced_ate(disjoint, gt)
        self.assertEqual(s_empty.shape, (0, 2))
        self.assertEqual(stats_empty, (None, None, None))

    def test_compute_se2_rpe_direction_sensitivity_and_randomized_equivalence(self):
        t_gt = np.linspace(2.0, 5.0, 31)
        gt = np.column_stack((t_gt, t_gt - 2.0, np.zeros_like(t_gt), np.zeros_like(t_gt)))
        pre = np.array([[0.0, 50.0, 50.0, 0.0], [1.0, 51.0, 51.0, 0.0]])
        self.assertAlmostEqual(compute_se2_rpe(np.vstack((pre, gt)), gt, delta_t=1.0), 0.0, places=9)

        est_ortho = np.column_stack((t_gt, np.zeros_like(t_gt), t_gt - 2.0, np.zeros_like(t_gt)))
        self.assertAlmostEqual(compute_se2_rpe(est_ortho, gt, delta_t=1.0), math.sqrt(2.0), places=6)

        # Property test: 40 randomized unsorted irregular trajectories -> exact match to reference
        # and invariance under arbitrary SE(2) rigid world transforms.
        rng = np.random.default_rng(2026)
        for _ in range(40):
            n_g = int(rng.integers(20, 80))
            t_g = np.cumsum(rng.uniform(0.05, 0.25, size=n_g))
            gt_r = np.column_stack(
                (t_g, np.cumsum(rng.normal(0.0, 0.1, n_g)), np.cumsum(rng.normal(0.0, 0.1, n_g)), rng.uniform(-math.pi, math.pi, n_g))
            )
            n_e = int(rng.integers(20, 80))
            t_e = np.cumsum(rng.uniform(0.05, 0.25, size=n_e)) - 0.5
            est_r = np.column_stack(
                (t_e, np.cumsum(rng.normal(0.0, 0.1, n_e)), np.cumsum(rng.normal(0.0, 0.1, n_e)), rng.uniform(-math.pi, math.pi, n_e))
            )
            gt_shuf = gt_r[rng.permutation(n_g)]
            est_shuf = est_r[rng.permutation(n_e)]

            vec_rpe = compute_se2_rpe(est_shuf, gt_shuf, delta_t=1.0)
            ref_rpe = _reference_se2_rpe(est_shuf, gt_shuf, delta_t=1.0)
            if ref_rpe is None:
                self.assertIsNone(vec_rpe)
                continue
            self.assertAlmostEqual(vec_rpe, ref_rpe, places=11)

            dx, dy, dth = float(rng.uniform(-50, 50)), float(rng.uniform(-50, 50)), float(rng.uniform(-math.pi, math.pi))
            gt_tf = _rigid_transform_traj(gt_shuf, dx, dy, dth)
            est_tf = _rigid_transform_traj(est_shuf, dx, dy, dth)
            self.assertAlmostEqual(compute_se2_rpe(est_tf, gt_tf, delta_t=1.0), vec_rpe, places=10)
            _, (ate1, _, _) = compute_synced_ate(est_shuf, gt_shuf)
            _, (ate2, _, _) = compute_synced_ate(est_tf, gt_tf)
            self.assertAlmostEqual(ate1, ate2, places=10)

    def test_packed_voxel_map_equivalence_and_cap_property(self):
        rng = np.random.default_rng(77)
        voxel_size = 0.05
        max_voxels = 1500
        vmap = PackedVoxelMap(voxel_size=voxel_size, max_voxels=max_voxels)
        ref = {}

        for _ in range(15):
            pts = rng.uniform([-8.0, -6.0, -0.5], [8.0, 6.0, 3.0], size=(400, 3)).astype(np.float32)
            vmap.insert(pts)
            inv_v = np.float32(1.0 / voxel_size)
            keys = np.floor(pts * inv_v).astype(np.int64)
            for i in range(len(pts)):
                if len(ref) >= max_voxels:
                    break
                k = (int(keys[i, 0]), int(keys[i, 1]), int(keys[i, 2]))
                if k not in ref:
                    ref[k] = pts[i]

        self.assertEqual(len(vmap), len(ref))
        self.assertLessEqual(len(vmap), max_voxels)

        # Verify rigid transform matches reference dict values exactly.
        q = rng.normal(size=4)
        q = q / np.linalg.norm(q)
        rot = quat_to_rot_matrix(float(q[0]), float(q[1]), float(q[2]), float(q[3]))
        trans = rng.uniform(-3.0, 3.0, size=3).astype(np.float32)
        out = vmap.transform_to_xyzi(rot, trans)

        ref_pts = np.asarray(list(ref.values()), dtype=np.float32)
        ref_map = ref_pts @ rot.T + trans
        np.testing.assert_allclose(out[:, :3], ref_map, atol=1e-5)
        np.testing.assert_allclose(out[:, 3], ref_map[:, 2], atol=1e-5)

    def test_convert_unilidar_cloud_padded_and_unpadded_layouts(self):
        rng = np.random.default_rng(99)
        n = 200
        # Test 24-byte padded layout with intensity at offset 16 + NaN/Inf points.
        padded_dt = np.dtype(
            {"names": ["x", "y", "z", "intensity"], "formats": ["<f4", "<f4", "<f4", "<f4"], "offsets": [0, 4, 8, 16], "itemsize": 24}
        )
        raw = np.zeros(n, dtype=padded_dt)
        raw["x"] = rng.uniform(-10, 10, n)
        raw["y"] = rng.uniform(-10, 10, n)
        raw["z"] = rng.uniform(-0.5, 5.0, n)
        raw["intensity"] = rng.uniform(0, 255, n)
        raw["x"][5] = np.nan
        raw["z"][12] = np.inf

        in_dt, has_i = build_xyz_input_dtype({"x": 0, "y": 4, "z": 8, "intensity": 16}, 24)
        self.assertTrue(has_i)
        out_bytes, n_valid = convert_unilidar_cloud(
            raw.tobytes(), n, in_dt, has_i, math.radians(-6.0), math.radians(96.0), 36
        )
        self.assertEqual(n_valid, n - 2)
        out = np.frombuffer(out_bytes, dtype=UNILIDAR_OUT_DTYPE)
        self.assertTrue(np.all(out["time"] == 0.0))
        self.assertTrue(np.all((out["ring"] >= 0) & (out["ring"] <= 35)))
        finite = np.isfinite(raw["x"]) & np.isfinite(raw["y"]) & np.isfinite(raw["z"])
        np.testing.assert_allclose(out["intensity"], raw["intensity"][finite], atol=1e-6)

        # Test 12-byte XYZ-only layout (no intensity -> default 100.0).
        xyz_dt, has_i2 = build_xyz_input_dtype({"x": 0, "y": 4, "z": 8}, 12)
        self.assertFalse(has_i2)
        xyz_raw = rng.uniform(-5, 5, size=(50, 3)).astype("<f4")
        out_b2, n_v2 = convert_unilidar_cloud(
            xyz_raw.tobytes(), 50, xyz_dt, has_i2, math.radians(-6.0), math.radians(96.0), 36
        )
        self.assertEqual(n_v2, 50)
        out2 = np.frombuffer(out_b2, dtype=UNILIDAR_OUT_DTYPE)
        self.assertTrue(np.all(out2["intensity"] == 100.0))

    def test_occupancy_grid_trinary_invariant_all_values(self):
        vals = np.array([-1] + list(range(0, 101)), dtype=np.int8)
        pgm_bytes, yaml_text = occupancy_grid_to_pgm_and_yaml(vals, width=len(vals), height=1, resolution=0.05, origin_x=0.0, origin_y=0.0, origin_yaw=0.0)
        pixels = list(pgm_bytes[pgm_bytes.index(b"255\n") + 4 :])
        yaml_lines = dict(line.split(": ", 1) for line in yaml_text.strip().splitlines())
        occ_t = float(yaml_lines["occupied_thresh"])
        free_t = float(yaml_lines["free_thresh"])

        def decode(p):
            occ = (255.0 - p) / 255.0
            if occ > occ_t:
                return 100
            if occ < free_t:
                return 0
            return -1

        self.assertEqual(decode(pixels[0]), -1)  # unknown stays unknown
        self.assertEqual(decode(pixels[1]), 0)   # free stays free
        for v in range(66, 101):
            self.assertEqual(decode(pixels[v + 1]), 100)  # occupied stays occupied

        with self.assertRaises(ValueError):
            occupancy_grid_to_pgm_and_yaml(np.zeros(2, dtype=np.int8), 3, 1, 0.05, 0.0, 0.0, 0.0)

    def test_wheel_odom_noise_model_passthrough_reproducibility_and_slip(self):
        ideal = WheelOdomNoiseModel(enable_noise=False, seed=42)
        self.assertEqual(ideal.step(1.25, -0.5, 0.3, 0.4, -0.2, 0.1), (1.25, -0.5, 0.3, 0.4, -0.2, 0.1))

        m1 = WheelOdomNoiseModel(enable_noise=True, seed=123)
        m2 = WheelOdomNoiseModel(enable_noise=True, seed=123)
        self.assertEqual(m1.step(0.0, 0.0, 0.0, 0.0, 0.0, 0.0)[:3], (0.0, 0.0, 0.0))
        self.assertEqual(m1.step(0.0, 0.0, 0.0, 0.0, 0.0, 0.0)[:3], (0.0, 0.0, 0.0))
        m2.step(0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
        m2.step(0.0, 0.0, 0.0, 0.0, 0.0, 0.0)

        p1 = None
        for k in range(1, 101):
            p1 = m1.step(0.05 * k, 0.02 * k, 0.0, 0.5, 0.2, 0.0)
            p2 = m2.step(0.05 * k, 0.02 * k, 0.0, 0.5, 0.2, 0.0)
            self.assertEqual(p1, p2)
        assert p1 is not None
        self.assertGreater(math.hypot(p1[0] - 5.0, p1[1] - 2.0), 0.05)

    def test_recompute_from_saved_dir_keeps_json_and_npz_in_sync(self):
        with tempfile.TemporaryDirectory() as td:
            tmp_path = Path(td)
            t = np.linspace(0.0, 5.0, 51)
            gt = np.column_stack((t, t * 0.5, np.zeros_like(t), np.zeros_like(t)))
            fused = np.column_stack((t, t * 0.5, np.full_like(t, 0.01), np.zeros_like(t)))
            wheel = np.column_stack((t, t * 0.5, np.full_like(t, 0.05), np.zeros_like(t)))
            lio = np.column_stack((t, t * 0.5, np.full_like(t, 0.02), np.zeros_like(t)))

            np.savez(
                tmp_path / "trajectories.npz",
                gt=gt, fused=fused, wheel=wheel, lio=lio,
                fused_errs=np.column_stack((t, np.full_like(t, 0.99))),
                wheel_errs=np.column_stack((t, np.full_like(t, 0.99))),
                lio_errs=np.column_stack((t, np.full_like(t, 0.99))),
            )
            (tmp_path / "slam_metrics.json").write_text(
                json.dumps({"scene": "warehouse_lab", "persistent_3d_points": 12345, "nav2_goals": []}),
                encoding="utf-8",
            )

            metrics = recompute_from_saved_dir(tmp_path)
            self.assertAlmostEqual(metrics["fused_ate_rmse_m"], 0.01, places=4)
            self.assertAlmostEqual(metrics["wheel_ate_rmse_m"], 0.05, places=4)
            self.assertAlmostEqual(metrics["fast_lio_ate_rmse_m"], 0.02, places=4)
            self.assertAlmostEqual(metrics["fused_rpe_rmse_m"], 0.0, places=4)
            self.assertNotIn("persistent_3d_points", metrics)
            npz_new = np.load(tmp_path / "trajectories.npz")
            self.assertAlmostEqual(float(np.sqrt(np.mean(npz_new["fused_errs"][:, 1] ** 2))), 0.01, places=6)
            self.assertTrue((tmp_path / "slam_eval_card.png").exists())
            self.assertTrue((tmp_path / "slam_eval_figure.pdf").exists())

    def test_full_coverage_route_obstacle_clearance_and_quadrants(self):
        import importlib.util

        spec = importlib.util.spec_from_file_location(
            "run_slam_nav2_demo", PKG_ROOT / "scripts" / "run_slam_nav2_demo.py"
        )
        mod = importlib.util.module_from_spec(spec)
        assert spec.loader is not None
        spec.loader.exec_module(mod)

        route = mod.ROUTES["full_coverage"]
        boxes = [
            (4.5, 4.6, 4.2, 1.1, 0.0),
            (-4.5, 4.6, 4.2, 1.1, 0.0),
            (4.5, -4.6, 4.2, 1.1, 0.0),
            (-4.5, -4.6, 4.2, 1.1, 0.0),
            (4.5, 0.0, 2.3, 1.7, 0.0),
            (-4.8, 0.0, 1.8, 2.4, 0.0),
            (8.2, 1.8, 1.2, 1.2, 0.22),
            (-8.0, -1.8, 1.3, 1.0, -0.30),
        ]
        cols = [(-7.8, 4.8), (-7.8, -4.8), (7.8, 4.8), (7.8, -4.8), (0.0, 6.2), (0.0, -6.2)]

        def clearance(x: float, y: float) -> float:
            best = min(10.0 - abs(x), 8.0 - abs(y))
            for cx, cy, sx, sy, yaw in boxes:
                dx, dy = x - cx, y - cy
                c, s = math.cos(-yaw), math.sin(-yaw)
                lx, ly = c * dx - s * dy, s * dx + c * dy
                best = min(best, math.hypot(max(abs(lx) - sx / 2, 0.0), max(abs(ly) - sy / 2, 0.0)))
            for cx, cy in cols:
                best = min(best, max(0.0, math.hypot(x - cx, y - cy) - 0.32))
            return best

        pts = [(0.0, 0.0)] + [(x, y) for _, x, y, _ in route]
        for (x0, y0), (x1, y1) in zip(pts, pts[1:]):
            steps = max(2, int(math.hypot(x1 - x0, y1 - y0) / 0.1))
            for k in range(steps + 1):
                t = k / steps
                self.assertGreaterEqual(clearance(x0 + t * (x1 - x0), y0 + t * (y1 - y0)), 0.72)

        # Verify all 4 behind-rack corridors are visited and loop closes at origin
        self.assertTrue(any(x > 6.5 and y > 6.0 for _, x, y, _ in route))   # NE behind-rack
        self.assertTrue(any(x > 6.5 and y < -6.0 for _, x, y, _ in route))  # SE behind-rack
        self.assertTrue(any(x < -6.5 and y < -6.0 for _, x, y, _ in route)) # SW behind-rack
        self.assertTrue(any(x < -6.5 and y > 6.0 for _, x, y, _ in route))  # NW behind-rack
        self.assertEqual((route[-1][1], route[-1][2]), (0.0, 0.0))


if __name__ == "__main__":
    unittest.main()
