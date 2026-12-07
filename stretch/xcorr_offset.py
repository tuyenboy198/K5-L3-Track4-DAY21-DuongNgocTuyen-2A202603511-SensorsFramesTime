"""Stretch ST2: ước lượng τ bằng cross-correlation yaw-rate odom ↔ LiDAR. Xem docs/STRETCH.md.

Không dùng camera. Ý tưởng:
  1. Mỗi vòng quét: lấy các điểm tường (label 0), đưa sang {B} bằng ᴮT_L (calib đã sửa ở CP4 nếu có),
     fit đường thẳng (PCA). Tường cố định trong {W} và song song trục x của {W}, nên hướng của tường
     trong {B} là α = −ψ (mod π): từ đó suy ra yaw ψ_L của robot theo LiDAR, với thời điểm thô
     t_raw = scan_stamp + trung bình t_rel của các điểm tường (chưa trừ τ).
  2. Yaw rate LiDAR: ω_L,k = Δψ_L / Δt_raw giữa hai vòng quét liên tiếp.
  3. Yaw rate odom trên đúng các khoảng đó nhưng dời đi s:
     ω_O,k(s) = [ψ_O(t_raw,k+1 − s) − ψ_O(t_raw,k − s)] / Δt_raw.
  4. τ = s làm hai chuỗi khớp nhất (cực đại hệ số tương quan; quét thô 1 ms rồi mịn 0,1 ms).
Chỉ phần đổi tốc độ quay (lúc bắt đầu/kết thúc quay ở S3) mang thông tin thời gian; khi robot đứng yên hay chạy
thẳng, cả hai chuỗi ≈ 0 nên tương quan không xác định được s.

Chạy: python stretch/xcorr_offset.py [--log data/my_log] [--calib results/calib_corrected.json] [--no-save]
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import numpy as np

LAB = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(LAB))

from lib.io import load_calib, load_log, write_json  # noqa: E402
from starter import frames  # noqa: E402


def lidar_heading(log, calib, min_points: int = 30):
    """(t_raw (K,), ψ_L (K,)) từ hướng của tường trong từng vòng quét; ψ_L đã unwrap (chu kỳ π)."""
    L = log.lidar
    wall = L["label"] == 0
    t_raw, ang = [], []
    for s in range(len(L["scan_stamp"])):
        m = wall & (L["scan_id"] == s)
        if m.sum() < min_points:
            continue
        P = L["points"][m]
        xy = frames.transform(calib["T_B_L"], P[:, :3])[:, :2]
        d = xy - xy.mean(axis=0)
        _, _, vt = np.linalg.svd(d, full_matrices=False)
        a = np.arctan2(vt[0, 1], vt[0, 0])          # hướng tường trong {B}, xác định tới ±π
        t_raw.append(L["scan_stamp"][s] + P[:, 3].mean())
        ang.append(-a)                               # ψ = −α (mod π)
    t_raw = np.asarray(t_raw)
    psi = np.unwrap(2.0 * np.asarray(ang)) / 2.0     # unwrap với chu kỳ π
    return t_raw, psi


def rates_for_shift(t_raw, t_od, psi_od, s):
    """Yaw rate odom trên các khoảng [t_raw,k − s, t_raw,k+1 − s]."""
    a = np.interp(t_raw[:-1] - s, t_od, psi_od)
    b = np.interp(t_raw[1:] - s, t_od, psi_od)
    return (b - a) / np.diff(t_raw)


def _corr(x, y):
    return float(np.corrcoef(x, y)[0, 1]) if np.std(x) > 0 and np.std(y) > 0 else float("nan")


def xcorr_tau(log, calib, grid_ms=None, window=None):
    t_raw, psi_L = lidar_heading(log, calib)
    t_od, psi_od = log.odom["t"], np.unwrap(log.odom["yaw"])
    w_L = np.diff(psi_L) / np.diff(t_raw)
    t_mid = 0.5 * (t_raw[1:] + t_raw[:-1])
    if grid_ms is None:
        grid_ms = np.arange(-50.0, 250.0 + 1e-9, 1.0)
    grid_ms = np.asarray(grid_ms, float)
    lo, hi = grid_ms.min() / 1000, grid_ms.max() / 1000

    def intervals(t0, t1):
        """Chỉ số các khoảng nằm trong [t0, t1] và vẫn có odom với mọi dời s trên lưới."""
        return np.flatnonzero((t_raw[:-1] >= t0) & (t_raw[1:] <= t1)
                              & (t_raw[:-1] - hi >= t_od[0]) & (t_raw[1:] - lo <= t_od[-1]))

    if window is None:                               # quanh đoạn quay S3, có cả lúc tăng và giảm tốc độ quay
        t0, t1 = log.segment("S3")
        window = (t0 - 1.0, t1 + 1.0)
    i0 = intervals(*window)

    def score(s_ms, idx):
        w_O = rates_for_shift(t_raw, t_od, psi_od, s_ms / 1000.0)[idx]
        return _corr(w_L[idx], w_O), float(np.sqrt(np.mean((w_L[idx] - w_O) ** 2)))

    corr, rmse = np.array([score(g, i0) for g in grid_ms]).T
    best = float(grid_ms[int(np.nanargmax(corr))])
    fine = best + np.arange(-2.0, 2.0 + 1e-9, 0.1)
    corr_f = np.array([score(g, i0)[0] for g in fine])
    tau_ms = float(fine[int(np.nanargmax(corr_f))])

    # Đối chứng: cùng thuật toán trên cửa sổ chỉ có chạy thẳng (S1).
    j0 = intervals(*log.segment("S1"))
    corr_s1 = [score(g, j0)[0] for g in grid_ms]
    return {
        "tau_ms": tau_ms, "grid_ms": grid_ms.tolist(), "corr": corr.tolist(), "rmse_rad_s": rmse.tolist(),
        "corr_peak": float(np.nanmax(corr_f)), "window_s": list(window), "n_intervals": int(i0.size),
        "corr_S1_straight": [None if not np.isfinite(c) else c for c in corr_s1],
        "series": {"t_mid": t_mid[i0], "w_lidar": w_L[i0],
                   "w_odom_best": rates_for_shift(t_raw, t_od, psi_od, tau_ms / 1000)[i0],
                   "w_odom_shift0": rates_for_shift(t_raw, t_od, psi_od, 0.0)[i0]},
    }


def plot(res, tau_cam_ms, path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(1, 2, figsize=(11, 3.8))
    s = res["series"]
    ax[0].plot(s["t_mid"], np.degrees(s["w_lidar"]), "o", ms=3, label="LiDAR (hướng tường)")
    ax[0].plot(s["t_mid"], np.degrees(s["w_odom_shift0"]), "-", lw=1, label="odom, dời 0 ms")
    ax[0].plot(s["t_mid"], np.degrees(s["w_odom_best"]), "-", lw=1.5, label=f"odom, dời {res['tau_ms']:.1f} ms")
    ax[0].set_xlabel("t_raw (s, theo scan_stamp)")
    ax[0].set_ylabel("yaw rate (°/s)")
    ax[0].legend(fontsize=8)
    ax[0].set_title("ST2 · yaw rate quanh đoạn quay S3")
    ax[1].plot(res["grid_ms"], res["corr"], label="cửa sổ quanh S3 (quay)")
    ax[1].plot(res["grid_ms"], [np.nan if c is None else c for c in res["corr_S1_straight"]],
               label="cửa sổ S1 (chạy thẳng)")
    ax[1].axvline(res["tau_ms"], ls=":", c="k", lw=1, label=f"xcorr τ = {res['tau_ms']:.1f} ms")
    if tau_cam_ms is not None:
        ax[1].axvline(tau_cam_ms, ls="--", c="r", lw=1, label=f"estimate_tau = {tau_cam_ms:.1f} ms")
    ax[1].set_xlabel("dời thời gian s (ms)")
    ax[1].set_ylabel("hệ số tương quan")
    ax[1].legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--log", default=str(LAB / "data" / "my_log"))
    ap.add_argument("--calib", default=str(LAB / "results" / "calib_corrected.json"))
    ap.add_argument("--no-save", action="store_true")
    a = ap.parse_args(argv)
    log = load_log(a.log)
    use_file = Path(a.calib).exists()
    cal = load_calib(a.calib) if use_file else log.calib
    res = xcorr_tau(log, cal)
    tau_cam = None
    cp5 = LAB / "results" / "cp5_time.json"
    if Path(a.log).resolve() == (LAB / "data" / "my_log").resolve() and cp5.exists():
        tau_cam = json.loads(cp5.read_text(encoding="utf-8"))["tau_ms"]
    out = {"mshv": log.meta.get("mshv"), "tau_xcorr_ms": res["tau_ms"], "tau_estimate_tau_ms": tau_cam,
           "diff_ms": None if tau_cam is None else res["tau_ms"] - tau_cam,
           "corr_peak": res["corr_peak"], "n_intervals": res["n_intervals"], "window_s": res["window_s"],
           "calib": Path(a.calib).name if use_file else "calib.json",
           "curve": {"grid_ms": res["grid_ms"], "corr": res["corr"], "corr_S1_straight": res["corr_S1_straight"]}}
    print(f"τ (xcorr yaw rate) = {res['tau_ms']:.1f} ms; estimate_tau = {tau_cam}; "
          f"tương quan cực đại {res['corr_peak']:.4f} trên {res['n_intervals']} khoảng")
    if not a.no_save:
        write_json(LAB / "results" / "stretch_ST2.json", out)
        plot(res, tau_cam, LAB / "results" / "stretch_ST2.png")
    return 0


if __name__ == "__main__":
    sys.exit(main())
