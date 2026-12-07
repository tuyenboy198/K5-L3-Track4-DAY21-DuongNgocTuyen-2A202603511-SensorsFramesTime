"""CP5 · Thời gian (slide 41–50, 52).

Mỗi điểm LiDAR được đo lúc t_point = scan_stamp − tau + t_rel. Driver gắn scan_stamp lúc nhận dữ liệu,
nên scan_stamp trễ hơn thời điểm bắt đầu thật của vòng quét một khoảng tau; tau là đại lượng cần tìm.
Camera đo lúc t_meas (giữa lúc phơi sáng).
odom: dict các mảng t, x, y, yaw (100 Hz) là pose của {B} trong {W}.
"""
from __future__ import annotations

import numpy as np

from lib.metrics import line_rms
from lib.poles import scan_centers

from . import camera, frames


class ExtrapolationError(ValueError):
    """Thời điểm truy vấn nằm ngoài khoảng có dữ liệu pose (không ngoại suy, giống tf2)."""


def interp_pose(t_query, odom: dict):
    """Pose (x, y, yaw) của robot tại t_query (vô hướng hoặc mảng), nội suy tuyến tính theo timestamp.

    Phải unwrap yaw (np.unwrap) trước khi nội suy, để góc không bị nhảy 2π khi đi qua ±π.
    Ném ExtrapolationError nếu có t_query ngoài [odom["t"][0], odom["t"][-1]].
    Trả ba mảng cùng hình dạng với t_query.
    Ví dụ (slide 45): x = 1,00 tại 2,20 s; 1,30 tại 2,40 s → x(2,30) = 1,15.
    """
    tq = np.asarray(t_query, float)
    t = np.asarray(odom["t"], float)
    if np.any(tq < t[0]) or np.any(tq > t[-1]) or np.any(np.isnan(tq)):
        raise ExtrapolationError(f"t_query ngoài khoảng odom [{t[0]:.3f}, {t[-1]:.3f}] s")
    yaw = np.unwrap(np.asarray(odom["yaw"], float))
    x = np.interp(tq, t, odom["x"])
    y = np.interp(tq, t, odom["y"])
    psi = np.interp(tq, t, yaw)
    return x, y, psi


def _body_to_world(p_B, t, odom) -> np.ndarray:
    """p_W = rot_z(yaw(t))·p_B + (x(t), y(t), 0) cho từng điểm (N, 3) với pose tại t (N,)."""
    x, y, yaw = interp_pose(t, odom)
    R = lib_rot_z_batch(yaw)
    return np.einsum("nij,nj->ni", R, p_B) + np.column_stack([x, y, np.zeros_like(x)])


def _world_to_body(p_W, t, odom) -> np.ndarray:
    """p_B = rot_z(yaw(t))ᵀ·(p_W − (x(t), y(t), 0)) cho từng điểm (N, 3) với pose tại t (N,)."""
    x, y, yaw = interp_pose(t, odom)
    R = lib_rot_z_batch(yaw)
    return np.einsum("nji,nj->ni", R, p_W - np.column_stack([x, y, np.zeros_like(x)]))


def project_center_at_camera_time(c_L, t_point, t_cam, calib: dict, odom: dict) -> np.ndarray:
    """Chuỗi slide 49 cho N tâm cọc: {L} lúc t_point → {B} → {W} (pose lúc t_point) → {B} (pose lúc t_cam)
    → {C} → pixel. Trả uv (N, 2).

    c_L (N, 3); t_point, t_cam (N,). Dùng interp_pose, frames.transform, frames.inv_T, camera.project.
    Pose của {B} trong {W} ở thời điểm t là: p_W = rot_z(yaw)·p_B + (x, y, 0); chiều ngược lại
    p_B = rot_z(yaw)ᵀ·(p_W − (x, y, 0)). Có thể dùng lib_rot_z_batch(yaw) để có (N, 3, 3).
    """
    c_L = np.atleast_2d(np.asarray(c_L, float))
    n = c_L.shape[0]
    t_point = np.broadcast_to(np.asarray(t_point, float).ravel(), (n,))
    t_cam = np.broadcast_to(np.asarray(t_cam, float).ravel(), (n,))
    uv = np.full((n, 2), np.nan)
    # Điểm có thời điểm ngoài khoảng odom thì không có pose (không ngoại suy): để NaN, tau_cost sẽ bỏ qua.
    t = odom["t"]
    ok = (t_point >= t[0]) & (t_point <= t[-1]) & (t_cam >= t[0]) & (t_cam <= t[-1])
    if not ok.any():
        return uv
    p_B = frames.transform(calib["T_B_L"], c_L[ok])                 # {L} → {B} (lúc LiDAR đo)
    p_W = _body_to_world(p_B, t_point[ok], odom)                    # {B} → {W}
    p_B2 = _world_to_body(p_W, t_cam[ok], odom)                     # {W} → {B} (lúc camera chụp)
    p_C = frames.transform(frames.inv_T(calib["T_B_C"]), p_B2)      # {B} → {C}
    uv[ok], _ = camera.project(calib["K"], p_C)
    return uv


def estimate_tau(log, calib: dict, grid_ms=None, segments=("S1", "S2", "S3")) -> tuple[float, dict]:
    """Ước lượng tau (s).

    Với mỗi tau trên grid_ms (mặc định −50…250 ms, bước 2 ms): gọi tau_cost cho từng đoạn, rồi cộng tổng bình
    phương sai số của mọi đoạn, tức sum(rms² · n). Chọn tau cho tổng này nhỏ nhất. Sau đó quét mịn ±3 ms quanh
    giá trị đó, bước 0,25 ms.

    Trả (tau_s, curves) với curves = {"grid_ms": [...], "<đoạn>": [rms...], "total": [rms...]}
    (đường cost trên lưới thô, rms tính bằng px).
    """
    if grid_ms is None:
        grid_ms = np.arange(-50.0, 250.0 + 1e-9, 2.0)
    grid_ms = np.asarray(grid_ms, float)

    def total_sq(tau_s):
        """(tổng rms²·n trên mọi đoạn, tổng n, {đoạn: rms})."""
        sse, n_all, per = 0.0, 0, {}
        for seg in segments:
            rms, n = tau_cost(log, calib, tau_s, seg)
            per[seg] = rms
            if n > 0 and np.isfinite(rms):
                sse += rms ** 2 * n
                n_all += n
        return (sse if n_all else np.inf), n_all, per

    curves = {"grid_ms": grid_ms.tolist(), **{seg: [] for seg in segments}, "total": []}
    sse_grid = []
    for g in grid_ms:
        sse, n_all, per = total_sq(g / 1000.0)
        sse_grid.append(sse)
        for seg in segments:
            curves[seg].append(per[seg])
        curves["total"].append(float(np.sqrt(sse / n_all)) if n_all else float("nan"))

    best_ms = float(grid_ms[int(np.argmin(sse_grid))])
    fine = best_ms + np.arange(-3.0, 3.0 + 1e-9, 0.25)
    sse_fine = [total_sq(g / 1000.0)[0] for g in fine]
    tau_s = float(fine[int(np.argmin(sse_fine))]) / 1000.0
    return tau_s, curves


def world_shift(log, calib: dict, tau: float) -> dict:
    """Đưa tâm cọc sang {W} bằng pose tại t_point = scan_stamp − tau + t_rel, trung bình theo cọc trong mỗi đoạn
    S0, S1, S2; độ dời dọc x của S1 và S2 so với S0 (trung bình trên các cọc có ở cả hai đoạn).

    Cọc đứng yên nên nếu tau đúng thì độ dời ≈ 0. Với tau sai một lượng Δ, độ dời ≈ v·Δ (slide 44).
    Trả {"dx_S1_m", "dx_S2_m", "v_S1", "v_S2" (tốc độ trung bình từ odom = quãng đường đầu–cuối / thời gian), "ratio" = dx_S1/dx_S2,
         "tau_S1_ms" = (tau + dx_S1/v_S1)·1000, "tau_S2_ms" tương tự}.
    """
    cen = scan_centers(log.lidar, calib["pole_radius"])
    t_pt = log.lidar["scan_stamp"][cen["scan_id"]] - tau + cen["t_rel"]
    t_od = log.odom["t"]
    inside = (t_pt >= t_od[0]) & (t_pt <= t_od[-1])

    def world_means(seg):
        t0, t1 = log.segment(seg)
        m = inside & (t_pt >= t0) & (t_pt <= t1)
        p_W = _body_to_world(frames.transform(calib["T_B_L"], cen["c_L"][m]), t_pt[m], log.odom)
        ids = cen["pole_id"][m]
        return {int(k): p_W[ids == k].mean(axis=0) for k in np.unique(ids)}

    def speed(seg):
        t0, t1 = log.segment(seg)
        m = (t_od >= t0) & (t_od <= t1)
        x, y, t = log.odom["x"][m], log.odom["y"][m], t_od[m]
        return float(np.hypot(x[-1] - x[0], y[-1] - y[0]) / (t[-1] - t[0]))

    ref = world_means("S0")
    out = {}
    for seg in ("S1", "S2"):
        cur = world_means(seg)
        common = sorted(set(ref) & set(cur))
        out[seg] = float(np.mean([cur[k][0] - ref[k][0] for k in common])) if common else float("nan")
    v1, v2 = speed("S1"), speed("S2")
    dx1, dx2 = out["S1"], out["S2"]
    return {"dx_S1_m": dx1, "dx_S2_m": dx2, "v_S1": v1, "v_S2": v2,
            "ratio": dx1 / dx2 if dx2 != 0 else float("nan"),
            "tau_S1_ms": (tau + dx1 / v1) * 1000.0, "tau_S2_ms": (tau + dx2 / v2) * 1000.0}


def deskew_scan(points_L, t_rel, t0: float, calib: dict, odom: dict) -> np.ndarray:
    """Đưa mọi điểm của một vòng quét về hệ {B} tại thời điểm t0 (đầu vòng quét thật) (slide 46).

    Điểm i đo lúc t0 + t_rel[i]: {L} → {B} (calib["T_B_L"]) → {W} (pose lúc t0 + t_rel[i]) → {B} (pose lúc t0).
    Trả (N, 3).
    """
    P = np.atleast_2d(np.asarray(points_L, float))[:, :3]
    t_i = float(t0) + np.asarray(t_rel, float).ravel()
    p_B = frames.transform(calib["T_B_L"], P)                       # {L} → {B} (lúc đo điểm i)
    p_W = _body_to_world(p_B, t_i, odom)                            # {B} → {W}
    return _world_to_body(p_W, np.full(t_i.shape, float(t0)), odom)  # {W} → {B} lúc t0


# ---------------------------------------------------------------- cho sẵn
def camera_time(cam: dict) -> np.ndarray:
    """Timestamp dùng để ghép số đo camera: thời điểm đo (giữa phơi sáng), không phải lúc nhận (slide 43). (cho sẵn)"""
    # B4 (đã sửa): ghép theo t_meas; t_recv trễ hơn 30 ms (độ trễ truyền) làm τ lệch thêm 30 ms.
    return cam["t_meas"]


def lib_rot_z_batch(yaw) -> np.ndarray:
    """(N, 3, 3) ma trận xoay quanh z cho từng góc. (cho sẵn)"""
    yaw = np.atleast_1d(np.asarray(yaw, float))
    c, s = np.cos(yaw), np.sin(yaw)
    R = np.zeros((yaw.size, 3, 3))
    R[:, 0, 0], R[:, 0, 1], R[:, 1, 0], R[:, 1, 1], R[:, 2, 2] = c, -s, s, c, 1.0
    return R


def pair_frames(log, calib: dict, segment: str) -> dict:
    """Ghép mỗi phát hiện camera trong đoạn với tâm cùng cọc ở vòng quét có (scan_stamp + t_rel) gần t_cam nhất.

    Trả dict: c_L (N, 3), t_point_raw = scan_stamp + t_rel (N,), t_cam (N,), uv_cam (N, 2). Cache trong log.cache.
    """
    key = ("pairs", segment, calib["pole_radius"], id(camera_time))
    if key in log.cache:
        return log.cache[key]
    t0, t1 = log.segment(segment)
    cen = scan_centers(log.lidar, calib["pole_radius"])
    t_raw = log.lidar["scan_stamp"][cen["scan_id"]] + cen["t_rel"]
    cam = log.camera
    tc = camera_time(cam)
    m = (tc >= t0) & (tc <= t1)
    rows = {"c_L": [], "t_point_raw": [], "t_cam": [], "uv_cam": []}
    for k in np.flatnonzero(m):
        idx = np.flatnonzero(cen["pole_id"] == cam["pole_id"][k])
        if idx.size == 0:
            continue
        j = idx[np.argmin(np.abs(t_raw[idx] - tc[k]))]
        if abs(t_raw[j] - tc[k]) > 0.1:
            continue
        rows["c_L"].append(cen["c_L"][j])
        rows["t_point_raw"].append(t_raw[j])
        rows["t_cam"].append(tc[k])
        rows["uv_cam"].append([cam["u"][k], cam["v"][k]])
    out = {k: np.asarray(v, float) for k, v in rows.items()}
    log.cache[key] = out
    return out


def tau_cost(log, calib: dict, tau: float, segment: str) -> tuple[float, int]:
    """RMS pixel (px) giữa LiDAR (đưa về mốc ảnh bằng pose nội suy) và camera trên một đoạn, với tau cho trước.
    Trả (rms, số cặp)."""
    p = pair_frames(log, calib, segment)
    if len(p["t_cam"]) == 0:
        return float("nan"), 0
    uv = project_center_at_camera_time(p["c_L"], p["t_point_raw"] - tau, p["t_cam"], calib, log.odom)
    d = np.sum((uv - p["uv_cam"]) ** 2, axis=1)
    d = d[np.isfinite(d)]
    return float(np.sqrt(np.mean(d))), int(d.size)


def deskew_report(log, calib: dict, tau: float, segment: str = "S3") -> dict:
    """Độ thẳng của tường (RMS khoảng cách tới đường thẳng fit, m) trước và sau deskew, trung vị trên các vòng quét."""
    t0, t1 = log.segment(segment)
    L = log.lidar
    before, after = [], []
    for s in np.flatnonzero((L["scan_stamp"] - tau >= t0) & (L["scan_stamp"] - tau + 0.1 <= t1)):
        m = (L["scan_id"] == s) & (L["label"] == 0)
        if m.sum() < 20:
            continue
        P = L["points"][m]
        naive = frames.transform(calib["T_B_L"], P[:, :3])
        fixed = deskew_scan(P[:, :3], P[:, 3], L["scan_stamp"][s] - tau, calib, log.odom)
        before.append(line_rms(naive[:, :2]))
        after.append(line_rms(fixed[:, :2]))
    return {"segment": segment, "n_scans": len(before),
            "wall_rms_before_m": float(np.median(before)) if before else float("nan"),
            "wall_rms_after_m": float(np.median(after)) if after else float("nan")}
