"""Stretch ST3: RMS tái chiếu so với sai số f khi bàn cờ phủ ít hoặc phủ đều ảnh. Xem docs/STRETCH.md.

Mô phỏng hiệu chuẩn camera kiểu Zhang bằng bàn cờ, rồi giải bài toán bình phương tối thiểu phi tuyến
(Levenberg–Marquardt viết bằng numpy, Jacobian số) cho tham số trong (fx, fy, cx, cy, k1) và pose từng ảnh.

Camera thật: ảnh 1280×720, fx = fy = 800, (cx, cy) = (640, 360), méo xuyên tâm k1 = −0,12 (dùng starter.camera.distort).
Nhiễu phát hiện góc bàn cờ: 0,3 px. Hai kịch bản, mỗi kịch bản 12 ảnh:
  center: bàn cờ chỉ nằm ở vùng giữa ảnh, gần như song song mặt ảnh (nghiêng ≤ 5°), cùng khoảng cách.
  full  : bàn cờ phủ cả ảnh (tới các góc), nghiêng tới 40°, khoảng cách 0,8–2,0 m.
Chạy nhiều lần thử (seed khác nhau, f khởi tạo lệch ±10 %) và so: RMS tái chiếu trên chính các ảnh hiệu chuẩn,
sai số f, sai số k1, và RMS trên một bộ ảnh kiểm tra độc lập phủ đều toàn ảnh.

Chạy: python stretch/calib_coverage.py [--trials 20] [--no-save]
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

import numpy as np

LAB = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(LAB))

from lib.io import write_json  # noqa: E402
from starter import camera  # noqa: E402

W, H = 1280, 720
TRUE = np.array([800.0, 800.0, 640.0, 360.0, -0.12])     # fx, fy, cx, cy, k1
NOISE_PX = 0.3
NX, NY, SQ = 9, 6, 0.05                                   # 9×6 góc trong, ô 5 cm
BOARD = np.array([[i * SQ, j * SQ, 0.0] for j in range(NY) for i in range(NX)])
BOARD -= BOARD.mean(axis=0)


def rodrigues(r):
    th = np.linalg.norm(r)
    if th < 1e-12:
        return np.eye(3)
    k = r / th
    Kx = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + np.sin(th) * Kx + (1 - np.cos(th)) * Kx @ Kx


def project(intr, rvec, tvec, X=BOARD):
    fx, fy, cx, cy, k1 = intr
    P = X @ rodrigues(rvec).T + tvec
    xy = P[:, :2] / P[:, 2:3]
    xy = camera.distort(xy, k1)
    return np.column_stack([fx * xy[:, 0] + cx, fy * xy[:, 1] + cy])


def unproject_center(intr, u, v, Z):
    """Điểm ở độ sâu Z nhìn thấy tại (u, v), bỏ qua méo (chỉ dùng để đặt bàn cờ khi mô phỏng)."""
    fx, fy, cx, cy, _ = intr
    return np.array([(u - cx) / fx * Z, (v - cy) / fy * Z, Z])


def sample_views(rng, kind, n):
    views = []
    while len(views) < n:
        if kind == "center":
            u, v = rng.uniform(560, 720), rng.uniform(300, 420)
            Z = rng.uniform(2.4, 2.6)
            tilt = np.radians(5.0)
        else:  # full
            u, v = rng.uniform(80, W - 80), rng.uniform(60, H - 60)
            Z = rng.uniform(0.8, 2.0)
            tilt = np.radians(40.0)
        rvec = np.array([rng.uniform(-tilt, tilt), rng.uniform(-tilt, tilt), rng.uniform(-0.3, 0.3)])
        tvec = unproject_center(TRUE, u, v, Z)
        uv = project(TRUE, rvec, tvec)
        if np.all((uv[:, 0] > 0) & (uv[:, 0] < W) & (uv[:, 1] > 0) & (uv[:, 1] < H)):
            views.append((rvec, tvec, uv + rng.normal(0, NOISE_PX, uv.shape)))
    return views


def residuals(theta, obs):
    intr = theta[:5]
    out = []
    for i, uv in enumerate(obs):
        p = theta[5 + 6 * i: 11 + 6 * i]
        out.append((project(intr, p[:3], p[3:]) - uv).ravel())
    return np.concatenate(out)


def levenberg_marquardt(theta, obs, iters=100):
    lam = 1e-3
    r = residuals(theta, obs)
    cost = r @ r
    for _ in range(iters):
        J = np.empty((r.size, theta.size))
        for k in range(theta.size):
            h = 1e-6 * max(1.0, abs(theta[k]))
            tp = theta.copy()
            tp[k] += h
            J[:, k] = (residuals(tp, obs) - r) / h
        A, g = J.T @ J, J.T @ r
        improved = False
        for _ in range(10):
            step = np.linalg.solve(A + lam * np.diag(np.diag(A) + 1e-12), -g)
            tn = theta + step
            rn = residuals(tn, obs)
            cn = rn @ rn
            if cn < cost:
                theta, r, lam, improved = tn, rn, lam / 3, True
                break
            lam *= 4
        if not improved or abs(cost - cn) < 1e-10 * cost:
            cost = r @ r
            break
        cost = cn
    # Độ lệch chuẩn ước lượng của f từ ma trận hiệp phương sai (JᵀJ)⁻¹·σ², để thấy f bị xác định kém.
    sigma2 = (r @ r) / max(r.size - theta.size, 1)
    cov = np.linalg.pinv(J.T @ J) * sigma2
    rms = float(np.sqrt(np.mean(np.sum(r.reshape(-1, 2) ** 2, axis=1))))   # như camera.reprojection_rmse
    return theta, rms, float(np.sqrt(cov[0, 0]))


def calibrate(views, rng):
    f0 = TRUE[0] * (1 + rng.choice([-1, 1]) * rng.uniform(0.05, 0.10))
    intr0 = np.array([f0, f0, W / 2, H / 2, 0.0])
    theta0 = [intr0]
    for rvec, tvec, _ in views:   # pose khởi tạo: pose thật cộng nhiễu (thay cho bước homography của Zhang)
        theta0.append(np.concatenate([rvec + rng.normal(0, np.radians(2), 3),
                                      tvec * (f0 / TRUE[0]) + rng.normal(0, 0.03, 3)]))
    obs = [uv for *_, uv in views]
    theta, rms, sd_f = levenberg_marquardt(np.concatenate(theta0), obs)
    return theta[:5], rms, sd_f


def test_rms(intr, test_views):
    """RMS trên ảnh kiểm tra phủ đều: pose được tối ưu lại với tham số trong cố định (giống dùng calib cho ảnh mới)."""
    errs = []
    for rvec, tvec, uv in test_views:
        p = np.concatenate([rvec, tvec])
        for _ in range(30):                                   # Gauss–Newton chỉ cho 6 tham số pose
            r = (project(intr, p[:3], p[3:]) - uv).ravel()
            J = np.empty((r.size, 6))
            for k in range(6):
                q = p.copy()
                q[k] += 1e-6
                J[:, k] = ((project(intr, q[:3], q[3:]) - uv).ravel() - r) / 1e-6
            step = np.linalg.lstsq(J, -r, rcond=None)[0]
            p = p + step
            if np.linalg.norm(step) < 1e-10:
                break
        errs.append(np.sum((project(intr, p[:3], p[3:]) - uv) ** 2, axis=1))
    return float(np.sqrt(np.mean(np.concatenate(errs))))


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--trials", type=int, default=20)
    ap.add_argument("--views", type=int, default=12)
    ap.add_argument("--no-save", action="store_true")
    a = ap.parse_args(argv)
    out = {"true": {"fx": TRUE[0], "fy": TRUE[1], "cx": TRUE[2], "cy": TRUE[3], "k1": TRUE[4]},
           "noise_px": NOISE_PX, "views_per_trial": a.views, "trials": a.trials, "cases": {}}
    rows = {}
    for kind in ("center", "full"):
        rec = {"rms_train_px": [], "rms_test_px": [], "f_err_px": [], "f_err_pct": [], "k1_err": [],
               "c_err_px": [], "sd_f_px": []}
        for t in range(a.trials):
            rng = np.random.default_rng(1000 + t)
            views = sample_views(rng, kind, a.views)
            intr, rms, sd_f = calibrate(views, rng)
            test = sample_views(np.random.default_rng(5000 + t), "full", 6)
            rec["rms_train_px"].append(rms)
            rec["rms_test_px"].append(test_rms(intr, test))
            rec["f_err_px"].append(float(intr[0] - TRUE[0]))
            rec["f_err_pct"].append(float(100 * (intr[0] - TRUE[0]) / TRUE[0]))
            rec["k1_err"].append(float(intr[4] - TRUE[4]))
            rec["c_err_px"].append(float(np.hypot(intr[2] - TRUE[2], intr[3] - TRUE[3])))
            rec["sd_f_px"].append(sd_f)
        summ = {"median_rms_train_px": float(np.median(rec["rms_train_px"])),
                "median_rms_test_full_image_px": float(np.median(rec["rms_test_px"])),
                "median_abs_f_err_px": float(np.median(np.abs(rec["f_err_px"]))),
                "max_abs_f_err_px": float(np.max(np.abs(rec["f_err_px"]))),
                "median_abs_f_err_pct": float(np.median(np.abs(rec["f_err_pct"]))),
                "median_abs_k1_err": float(np.median(np.abs(rec["k1_err"]))),
                "median_c_err_px": float(np.median(rec["c_err_px"])),
                "median_sd_f_px": float(np.median(rec["sd_f_px"]))}
        out["cases"][kind] = {"summary": summ, "per_trial": rec}
        rows[kind] = rec
        print(f"{kind:6s}: RMS train {summ['median_rms_train_px']:.3f} px | RMS test (phủ đều) "
              f"{summ['median_rms_test_full_image_px']:.2f} px | |Δf| trung vị {summ['median_abs_f_err_px']:.1f} px "
              f"(max {summ['max_abs_f_err_px']:.1f}) | |Δk1| {summ['median_abs_k1_err']:.4f} | σ_f {summ['median_sd_f_px']:.1f} px")
    if not a.no_save:
        write_json(LAB / "results" / "stretch_ST3.json", out)
        plot(rows, LAB / "results" / "stretch_ST3.png")
    return 0


def plot(rows, path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(1, 2, figsize=(10, 3.8))
    for kind, c in (("center", "tab:red"), ("full", "tab:blue")):
        r = rows[kind]
        ax[0].scatter(r["rms_train_px"], np.abs(r["f_err_px"]), c=c, s=18,
                      label="bàn cờ ở giữa ảnh" if kind == "center" else "bàn cờ phủ đều")
        ax[1].scatter(r["rms_train_px"], r["rms_test_px"], c=c, s=18)
    ax[0].set_xlabel("RMS tái chiếu trên ảnh hiệu chuẩn (px)")
    ax[0].set_ylabel("|f ước lượng − f thật| (px)")
    ax[0].set_yscale("symlog", linthresh=1)
    ax[0].legend(fontsize=8)
    ax[0].set_title("ST3 · RMS thấp chưa chắc f đúng")
    ax[1].set_xlabel("RMS trên ảnh hiệu chuẩn (px)")
    ax[1].set_ylabel("RMS trên ảnh kiểm tra phủ đều (px)")
    ax[1].set_yscale("log")
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)


if __name__ == "__main__":
    sys.exit(main())
