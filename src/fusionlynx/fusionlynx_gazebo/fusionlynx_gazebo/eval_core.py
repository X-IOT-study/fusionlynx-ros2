"""Pure-NumPy geometry, trajectory alignment, ATE/RPE evaluation, map export, and plotting."""

import json
import math
from pathlib import Path
from typing import Dict, List, Optional, Tuple

import numpy as np


def yaw_from_quat(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def yaw_from_xyzw(x: float, y: float, z: float, w: float) -> float:
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def quat_from_yaw(yaw: float) -> Tuple[float, float, float, float]:
    return (0.0, 0.0, math.sin(yaw * 0.5), math.cos(yaw * 0.5))


def quat_mul(
    a: Tuple[float, float, float, float],
    b: Tuple[float, float, float, float],
) -> Tuple[float, float, float, float]:
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    )


def quat_to_rot_matrix(x: float, y: float, z: float, w: float) -> np.ndarray:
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


def wrap_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def se2_relative_to_origin(
    x: float,
    y: float,
    yaw: float,
    origin: Tuple[float, float, float],
) -> Tuple[float, float, float]:
    """Express 2D pose (x, y, yaw) in the frame of origin (x0, y0, yaw0)."""
    x0, y0, yaw0 = origin
    dx = x - x0
    dy = y - y0
    c = math.cos(yaw0)
    s = math.sin(yaw0)
    return c * dx + s * dy, -s * dx + c * dy, wrap_angle(yaw - yaw0)


def lio_pose_to_base_in_cam(
    lio_x: float,
    lio_y: float,
    lio_yaw: float,
    lidar_to_base_xy: Tuple[float, float],
    lidar_to_base_yaw: float,
) -> Tuple[float, float, float]:
    """Compose T_cam_lidar * T_lidar_base in SE(2), matching state_fusion_backend."""
    tx, ty = lidar_to_base_xy
    c = math.cos(lio_yaw)
    s = math.sin(lio_yaw)
    return (
        lio_x + c * tx - s * ty,
        lio_y + s * tx + c * ty,
        wrap_angle(lio_yaw + lidar_to_base_yaw),
    )


def compute_synced_ate(
    est_arr: np.ndarray,
    gt_arr: np.ndarray,
) -> Tuple[np.ndarray, Tuple[Optional[float], Optional[float], Optional[float]]]:
    """Compute header.stamp-synchronized 2D translational ATE over the GT overlap interval."""
    if est_arr.ndim != 2 or gt_arr.ndim != 2 or len(est_arr) < 2 or len(gt_arr) < 2:
        return np.zeros((0, 2), dtype=np.float64), (None, None, None)

    gt_s = gt_arr[np.argsort(gt_arr[:, 0])]
    est_s = est_arr[np.argsort(est_arr[:, 0])]
    t_min, t_max = gt_s[0, 0], gt_s[-1, 0]
    e = est_s[(est_s[:, 0] >= t_min) & (est_s[:, 0] <= t_max)]
    if len(e) == 0:
        return np.zeros((0, 2), dtype=np.float64), (None, None, None)

    gx = np.interp(e[:, 0], gt_s[:, 0], gt_s[:, 1])
    gy = np.interp(e[:, 0], gt_s[:, 0], gt_s[:, 2])
    d = np.hypot(e[:, 1] - gx, e[:, 2] - gy)
    return np.column_stack((e[:, 0], d)), (
        float(np.sqrt(np.mean(d * d))),
        float(np.mean(d)),
        float(np.max(d)),
    )


def compute_se2_rpe(
    est_arr: np.ndarray,
    gt_arr: np.ndarray,
    delta_t: float = 1.0,
) -> Optional[float]:
    """Vectorized SE(2) body-frame relative translation error RMSE over fixed time delta."""
    if est_arr.ndim != 2 or gt_arr.ndim != 2 or len(est_arr) < 2 or len(gt_arr) < 2:
        return None

    gt_s = gt_arr[np.argsort(gt_arr[:, 0])]
    est_s = est_arr[np.argsort(est_arr[:, 0])]
    t_min, t_max = gt_s[0, 0], gt_s[-1, 0]
    e = est_s[(est_s[:, 0] >= t_min) & (est_s[:, 0] <= t_max)]
    if len(e) < 2:
        return None

    t = e[:, 0]
    j_idx = np.searchsorted(t, t + delta_t, side="left")
    valid = j_idx < len(t)
    if not np.any(valid):
        return None

    i_idx = np.nonzero(valid)[0]
    j_idx = j_idx[valid]

    gt_x = np.interp(t, gt_s[:, 0], gt_s[:, 1])
    gt_y = np.interp(t, gt_s[:, 0], gt_s[:, 2])
    gt_yaw = np.interp(t, gt_s[:, 0], np.unwrap(gt_s[:, 3]))

    ce = np.cos(e[i_idx, 3])
    se = np.sin(e[i_idx, 3])
    dex = e[j_idx, 1] - e[i_idx, 1]
    dey = e[j_idx, 2] - e[i_idx, 2]
    rel_ex = ce * dex + se * dey
    rel_ey = -se * dex + ce * dey

    cg = np.cos(gt_yaw[i_idx])
    sg = np.sin(gt_yaw[i_idx])
    dgx = gt_x[j_idx] - gt_x[i_idx]
    dgy = gt_y[j_idx] - gt_y[i_idx]
    rel_gx = cg * dgx + sg * dgy
    rel_gy = -sg * dgx + cg * dgy

    err_x = rel_ex - rel_gx
    err_y = rel_ey - rel_gy
    return float(np.sqrt(np.mean(err_x * err_x + err_y * err_y)))


def occupancy_grid_to_pgm_and_yaml(
    data_1d: np.ndarray,
    width: int,
    height: int,
    resolution: float,
    origin_x: float,
    origin_y: float,
    origin_yaw: float,
    map_name: str = "warehouse_lab_map",
) -> Tuple[bytes, str]:
    """Serialize ROS OccupancyGrid into nav2_map_server trinary PGM + YAML.

    Unknown (-1) is encoded as pixel 205, free (0) as 254, and positive occupancy
    as clip(254 - occ * 2.54, 0, 254). Setting free_thresh=0.196 matches ROS 2
    nav2_map_server's trinary decoder because (255 - 205) / 255 = 0.19608 > 0.196.
    """
    if width <= 0 or height <= 0:
        raise ValueError(f"Invalid grid dimensions: {width}x{height}")
    arr = np.asarray(data_1d, dtype=np.int8)
    if arr.size != width * height:
        raise ValueError(f"Grid data size {arr.size} does not match {width}x{height}")

    grid = arr.reshape((height, width))
    img = np.full((height, width), 205, dtype=np.uint8)
    img[grid == 0] = 254
    known = grid > 0
    img[known] = np.clip(254.0 - (grid[known].astype(np.float32) * 2.54), 0.0, 254.0).astype(
        np.uint8
    )
    img = np.flipud(img)

    pgm_bytes = f"P5\n{width} {height}\n255\n".encode("ascii") + img.tobytes()
    yaml_text = (
        f"image: {map_name}.pgm\n"
        f"mode: trinary\n"
        f"resolution: {resolution:.4f}\n"
        f"origin: [{origin_x:.4f}, {origin_y:.4f}, {origin_yaw:.4f}]\n"
        f"negate: 0\n"
        f"occupied_thresh: 0.65\n"
        f"free_thresh: 0.196\n"
    )
    return pgm_bytes, yaml_text


def _round_opt(val: Optional[float], digits: int = 4) -> Optional[float]:
    return None if val is None else round(float(val), digits)


def render_eval_figure(
    out_dir: Path,
    gt_arr: np.ndarray,
    fused_arr: np.ndarray,
    wheel_arr: np.ndarray,
    lio_arr: np.ndarray,
    fused_err_arr: np.ndarray,
    wheel_err_arr: np.ndarray,
    lio_err_arr: np.ndarray,
    nav_results: List[Dict],
    w_rmse: Optional[float],
    l_rmse: Optional[float],
    f_rmse: Optional[float],
    rpe_rmse: Optional[float],
) -> Tuple[Path, Path]:
    """Render 3-panel evaluation figure (PDF + 1920x1080 PNG)."""
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    plt.rcParams.update(
        {
            "font.family": "DejaVu Sans",
            "font.size": 11,
            "axes.linewidth": 1.0,
            "xtick.direction": "out",
            "ytick.direction": "out",
        }
    )

    fig = plt.figure(figsize=(16.0, 9.0), dpi=120, facecolor="white")
    gs = fig.add_gridspec(
        2,
        2,
        width_ratios=[1.25, 1.0],
        height_ratios=[1.0, 1.0],
        left=0.075,
        right=0.97,
        top=0.94,
        bottom=0.09,
        wspace=0.22,
        hspace=0.28,
    )

    ax_a = fig.add_subplot(gs[:, 0])
    ax_b = fig.add_subplot(gs[0, 1])
    ax_c = fig.add_subplot(gs[1, 1])

    for ax in (ax_a, ax_b, ax_c):
        ax.set_facecolor("white")
        ax.spines["top"].set_visible(False)
        ax.spines["right"].set_visible(False)
        ax.grid(True, linestyle="--", linewidth=0.6, alpha=0.35, color="#9CA3AF")

    if len(gt_arr):
        ax_a.plot(gt_arr[:, 1], gt_arr[:, 2], color="#111827", lw=2.4, ls="--", label="Ground Truth", zorder=4)
    if len(wheel_arr):
        ax_a.plot(wheel_arr[:, 1], wheel_arr[:, 2], color="#D55E00", lw=1.6, alpha=0.80, label="Wheel Odometry", zorder=2)
    if len(lio_arr):
        ax_a.plot(lio_arr[:, 1], lio_arr[:, 2], color="#009E73", lw=1.6, alpha=0.85, label="FAST-LIO", zorder=3)
    if len(fused_arr):
        ax_a.plot(fused_arr[:, 1], fused_arr[:, 2], color="#0072B2", lw=2.2, label="Fused /odom", zorder=5)
    for idx, res in enumerate(nav_results):
        tx, ty = res["target"]
        ok = bool(res.get("success", False))
        if ok:
            ax_a.scatter([tx], [ty], s=70, marker="o", facecolors="none", edgecolors="#0072B2", linewidths=1.8, zorder=6)
        else:
            ax_a.scatter([tx], [ty], s=70, marker="x", color="#CC0000", linewidths=2.0, zorder=6)
        ax_a.annotate(
            f"G{idx + 1}",
            (tx, ty),
            xytext=(6, 6),
            textcoords="offset points",
            fontsize=9.5,
            color="#111827" if ok else "#CC0000",
            fontweight="bold",
        )
    ax_a.set_aspect("equal", adjustable="datalim")
    ax_a.set_xlabel("X (m)")
    ax_a.set_ylabel("Y (m)")
    ax_a.legend(frameon=False, loc="upper right", fontsize=10)
    ax_a.text(-0.10, 1.02, "a", transform=ax_a.transAxes, fontsize=16, fontweight="bold", va="bottom")

    if len(wheel_err_arr):
        ax_b.plot(wheel_err_arr[:, 0], wheel_err_arr[:, 1] * 100.0, color="#D55E00", lw=1.4, alpha=0.85, label="Wheel Odometry")
    if len(lio_err_arr):
        ax_b.plot(lio_err_arr[:, 0], lio_err_arr[:, 1] * 100.0, color="#009E73", lw=1.4, alpha=0.85, label="FAST-LIO")
    if len(fused_err_arr):
        ax_b.plot(fused_err_arr[:, 0], fused_err_arr[:, 1] * 100.0, color="#0072B2", lw=2.0, label="Fused /odom")
    ax_b.set_xlabel("Elapsed simulation time (s)")
    ax_b.set_ylabel("2D Translational ATE (cm)")
    ax_b.legend(frameon=False, loc="upper right", fontsize=9.5)
    ax_b.text(-0.12, 1.04, "b", transform=ax_b.transAxes, fontsize=16, fontweight="bold", va="bottom")

    labels = ["Wheel Odometry\nATE RMSE", "FAST-LIO\nATE RMSE", "Fused /odom\nATE RMSE", "Fused /odom\nSE(2) 1s RPE"]
    raw_vals = [w_rmse, l_rmse, f_rmse, rpe_rmse]
    values_cm = [0.0 if v is None else v * 100.0 for v in raw_vals]
    colors = ["#D55E00", "#009E73", "#0072B2", "#111827"]
    bars = ax_c.bar(labels, values_cm, color=colors, width=0.52, edgecolor="none")
    peak = max(values_cm) if values_cm else 1.0
    for bar, val, raw in zip(bars, values_cm, raw_vals):
        ax_c.text(
            bar.get_x() + bar.get_width() / 2.0,
            val + max(0.05, peak * 0.04),
            "N/A" if raw is None else f"{val:.2f} cm",
            ha="center",
            va="bottom",
            fontsize=10,
            fontweight="bold",
            color="#111827",
        )
    ax_c.set_ylim(0, max(1.0, peak * 1.28))
    ax_c.set_ylabel("Error (cm)")
    ax_c.text(-0.12, 1.04, "c", transform=ax_c.transAxes, fontsize=16, fontweight="bold", va="bottom")

    pdf_path = out_dir / "slam_eval_figure.pdf"
    png_path = out_dir / "slam_eval_card.png"
    fig.savefig(pdf_path, format="pdf")
    fig.savefig(png_path, format="png", dpi=120)
    plt.close(fig)
    return pdf_path, png_path


def recompute_from_saved_dir(out_dir: Path) -> Dict:
    """Recompute synced ATE, SE(2) 1s RPE, trajectories.npz error arrays, JSON, and plots."""
    npz_path = out_dir / "trajectories.npz"
    metrics_path = out_dir / "slam_metrics.json"
    data = np.load(npz_path)
    gt_arr = np.asarray(data["gt"], dtype=np.float64)
    fused_arr = np.asarray(data["fused"], dtype=np.float64)
    wheel_arr = np.asarray(data["wheel"], dtype=np.float64)
    lio_arr = np.asarray(data["lio"], dtype=np.float64)

    metrics = json.loads(metrics_path.read_text(encoding="utf-8")) if metrics_path.exists() else {}
    fused_err_arr, (f_rmse, f_mean, f_max) = compute_synced_ate(fused_arr, gt_arr)
    wheel_err_arr, (w_rmse, _w_mean, _w_max) = compute_synced_ate(wheel_arr, gt_arr)
    lio_err_arr, (l_rmse, _l_mean, _l_max) = compute_synced_ate(lio_arr, gt_arr)
    rpe_rmse = compute_se2_rpe(fused_arr, gt_arr, delta_t=1.0)

    diffs = np.diff(gt_arr[:, 1:3], axis=0) if len(gt_arr) >= 2 else np.zeros((0, 2))
    path_len = float(np.sum(np.hypot(diffs[:, 0], diffs[:, 1]))) if len(diffs) else 0.0

    metrics.update(
        {
            "path_length_m": round(path_len, 3),
            "fused_ate_rmse_m": _round_opt(f_rmse),
            "fused_ate_mean_m": _round_opt(f_mean),
            "fused_ate_max_m": _round_opt(f_max),
            "fused_rpe_rmse_m": _round_opt(rpe_rmse),
            "wheel_ate_rmse_m": _round_opt(w_rmse),
            "fast_lio_ate_rmse_m": _round_opt(l_rmse),
            "ate_alignment": "header_stamp_interpolated",
            "rpe_method": "se2_body_1s_overlap",
        }
    )
    metrics.pop("persistent_3d_points", None)

    metrics_path.write_text(json.dumps(metrics, indent=2), encoding="utf-8")
    np.savez(
        npz_path,
        gt=gt_arr,
        fused=fused_arr,
        wheel=wheel_arr,
        lio=lio_arr,
        fused_errs=fused_err_arr,
        wheel_errs=wheel_err_arr,
        lio_errs=lio_err_arr,
    )
    render_eval_figure(
        out_dir,
        gt_arr,
        fused_arr,
        wheel_arr,
        lio_arr,
        fused_err_arr,
        wheel_err_arr,
        lio_err_arr,
        metrics.get("nav2_goals", []),
        w_rmse,
        l_rmse,
        f_rmse,
        rpe_rmse,
    )
    return metrics
