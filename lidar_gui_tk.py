import sys
import os
import time
import math
import csv
import shutil
import subprocess
import signal
import random
import re
from datetime import datetime

import tkinter as tk
from tkinter import ttk, simpledialog, messagebox

import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.gridspec import GridSpec

# Font monospace có đủ dấu tiếng Việt (DejaVu Sans Mono đi kèm matplotlib thiếu ổ, ố, ẫ...)
matplotlib.rcParams['font.monospace'] = ['Liberation Mono', 'Noto Sans Mono', 'DejaVu Sans Mono']

try:
    import rclpy
    from rclpy.node import Node
    from sensor_msgs.msg import LaserScan
    from rclpy.qos import qos_profile_sensor_data
except ImportError:   # cho phép chạy --selftest (không cần ROS)
    rclpy = None
    Node = object

try:
    from scipy import signal as sps
    HAVE_SCIPY = True
except ImportError:
    sps = None
    HAVE_SCIPY = False

# Khóa ROS 2 chạy nội bộ để không bị treo DDS khi VMware mất mạng
os.environ["ROS_LOCALHOST_ONLY"] = "1"

# =====================================================================
# BẢNG MÀU CYBERPUNK NIGHT CITY (LED NEON PALETTE)
# =====================================================================
BG_DEEP = "#070913"
BG_PANEL = "#0f1428"
BG_CARD = "#161d38"
NEON_CYAN = "#00f3ff"
NEON_PINK = "#ff00a0"
NEON_PURPLE = "#9d00ff"
NEON_GREEN = "#00ff9d"
NEON_YELLOW = "#ffe600"
NEON_RED = "#ff2a6d"
TEXT_MAIN = "#e2f1ff"
TEXT_MUTED = "#6c809a"

PALETTE_10 = [
    "#00f3ff", "#ff00a0", "#00ff9d", "#ffe600", "#9d00ff",
    "#ff6b00", "#0088ff", "#ff2a6d", "#a6ff00", "#ffffff"
]


# =====================================================================
# 1. ĐO 3 KÊNH THEO GÓC (MỖI RAY CỐ ĐỊNH = 1 KÊNH)
# =====================================================================
NUM_CHANNELS = 3

# Hướng 3 ray theo bản vẽ đế (day.step, SolidWorks): các cặp rãnh gắn ray nằm ở
# 0°, 110°, -90° quanh tâm đế (góc tính cùng chiều kim đồng hồ khi nhìn từ trên, giống
# driver với inverted: false). Lidar lệch tâm đế ~20 mm về phía đối diện ray K1, nên
# góc nhìn từ lidar tới K2/K3 lệch vài độ. K1 = -3° đo thực tế (tia ngắn nhất tới tấm chắn).
RAIL_CAD_ANGLES = (0.0, 110.0, -90.0)
DEFAULT_CH_ANGLES = (-3.0, 104.0, -90.0)
# Khoảng cách chuẩn đo độc lập (m) cho K1, K2, K3 — dùng làm d_exact ở Tab 2 và Tab 5
REF_DIST_M = (0.2667, 0.3365, 0.1337)
RAIL_SEARCH_TOL_DEG = 15.0   # Auto-detect chỉ tìm vật trong ±15° quanh hướng dự kiến
SETUP_SCANS = 12             # số vòng quét kiểm tra trước khi ghi
SETUP_MIN_HIT_RATIO = 0.7    # kênh phải thấy vật ở >= 70% số vòng này, nếu không thì không ghi


def _wrap_deg(a):
    """Quy góc (độ) về [-180, 180)."""
    return (np.asarray(a) + 180.0) % 360.0 - 180.0


def measure_channels(angles_rad, ranges, channels, window_half_deg, gate_min, gate_max):
    """Mỗi kênh: lấy các tia trong [θk ± window] và trong vùng [gate_min, gate_max],
    trả về trung vị khoảng cách. Kênh tắt hoặc không có tia hợp lệ -> NaN."""
    ranges = np.asarray(ranges, dtype=float)
    ang_deg = np.degrees(angles_rad)
    valid = np.isfinite(ranges) & (ranges >= gate_min) & (ranges <= gate_max)
    out = []
    for ch in channels:
        if not ch["enabled"]:
            out.append(float("nan"))
            continue
        m = valid & (np.abs(_wrap_deg(ang_deg - ch["angle"])) <= window_half_deg)
        out.append(float(np.median(ranges[m])) if np.any(m) else float("nan"))
    return out


def detect_rays(scans, gate_min, gate_max, max_rays=NUM_CHANNELS, bin_deg=1.0, min_hit_ratio=0.5):
    """Tìm hướng các tấm chắn: chia 360° thành các ô 1°, ô nào có tia trong vùng gate
    ở >= 50% số vòng quét thì coi là bị chiếm; gom các ô liền nhau thành cụm.
    Trả về danh sách cụm (lớn nhất trước): angle, dist, half_width."""
    nb = int(round(360.0 / bin_deg))
    hits = np.zeros(nb)
    rsum = [[] for _ in range(nb)]
    for angles_rad, ranges in scans:
        ranges = np.asarray(ranges, dtype=float)
        ok = np.isfinite(ranges) & (ranges >= gate_min) & (ranges <= gate_max)
        idx = (np.floor((_wrap_deg(np.degrees(angles_rad)) + 180.0) / bin_deg).astype(int)) % nb
        occ = np.zeros(nb, dtype=bool)
        occ[idx[ok]] = True
        hits += occ
        for i, r in zip(idx[ok], ranges[ok]):
            rsum[i].append(r)
    occupied = hits >= max(1, min_hit_ratio * len(scans))
    if not np.any(occupied):
        return []
    if np.all(occupied):
        return []
    # Bắt đầu duyệt từ một ô trống để cụm vắt qua ±180° không bị tách đôi
    start = int(np.argmin(occupied))
    clusters, cur = [], []
    for k in range(1, nb + 1):
        i = (start + k) % nb
        if occupied[i]:
            cur.append(i)
        elif cur:
            clusters.append(cur)
            cur = []
    if cur:
        clusters.append(cur)

    result = []
    for c in clusters:
        centers = -180.0 + (np.array(c) + 0.5) * bin_deg
        w = hits[c]
        ang = math.degrees(math.atan2(np.sum(w * np.sin(np.radians(centers))),
                                      np.sum(w * np.cos(np.radians(centers)))))
        rs = [r for i in c for r in rsum[i]]
        result.append({"angle": ang, "dist": float(np.median(rs)),
                       "half_width": len(c) * bin_deg / 2.0, "bins": len(c)})
    result.sort(key=lambda x: -x["bins"])
    result = result[:max_rays]
    result.sort(key=lambda x: x["angle"])
    return result


def run_csv_header(channels):
    """Tiêu đề CSV: chỉ gồm các kênh đang bật (kênh không thấy vật cản thì không ghi)."""
    return ["Thời gian (s)"] + [
        f"Kênh {i + 1} @{ch['angle']:.1f}° (m)" for i, ch in enumerate(channels) if ch["enabled"]
    ]


def run_csv_rows(data, channels):
    """Bỏ các cột của kênh tắt; ô trống nếu vòng quét đó kênh không có giá trị."""
    cols = [i for i, ch in enumerate(channels) if ch["enabled"]]
    out = []
    for row in data:
        vals = [row[1 + i] for i in cols]
        out.append([f"{row[0]:.6f}"] + ["" if math.isnan(v) else f"{v:.6f}" for v in vals])
    return out


def read_run_csv(path):
    """Đọc file CSV của một lần đo. Trả về (t, D, labels): D có dạng N x 3, cột k-1 là
    kênh k (NaN nếu kênh đó không được ghi). File cũ 1 kênh (t, dist, angle, motor) -> kênh 1."""
    with open(path, "r") as f:
        rows = list(csv.reader(f))
    labels = [f"Kênh {i + 1} (không ghi)" for i in range(NUM_CHANNELS)]
    if not rows:
        return np.array([]), np.zeros((0, NUM_CHANNELS)), labels
    header = rows[0]
    colmap = {}  # chỉ số cột trong file -> chỉ số kênh (0..2)
    for j, h in enumerate(header[1:], start=1):
        m = re.match(r"Kênh\s*(\d+)", h)
        if m and 1 <= int(m.group(1)) <= NUM_CHANNELS and "(tắt)" not in h:
            colmap[j] = int(m.group(1)) - 1
            labels[int(m.group(1)) - 1] = h
    if not colmap:  # định dạng cũ
        colmap = {1: 0}
        labels[0] = "Kênh 1 (file cũ) (m)"
    t_l, d_l = [], []
    for r in rows[1:]:
        if not r:
            continue
        try:
            t = float(r[0])
            vals = [float("nan")] * NUM_CHANNELS
            for j, k in colmap.items():
                if j < len(r) and r[j] not in ("", "nan"):
                    vals[k] = float(r[j])
        except ValueError:
            continue
        t_l.append(t)
        d_l.append(vals)
    return np.array(t_l), np.array(d_l, dtype=float).reshape(-1, NUM_CHANNELS), labels


# =====================================================================
# 1B. XỬ LÝ TÍN HIỆU CHO TAB 5 (FFT / PSD / LỌC) — hàm thuần, không cần ROS/Tk
# =====================================================================
def fft_prepare_run(name, t, y):
    """5B: bỏ NaN, thống kê Δt, nội suy lên lưới đều của chính lần đo (bước = Δt TB),
    trừ trung bình."""
    t = np.asarray(t, dtype=float)
    y = np.asarray(y, dtype=float)
    ok = ~np.isnan(y) & ~np.isnan(t)
    t, y = t[ok], y[ok]
    if len(t) < 16:
        raise ValueError(f"'{name}': chỉ có {len(t)} mẫu hợp lệ (cần ≥ 16).")
    order = np.argsort(t)
    t, y = t[order], y[order]
    dt = np.diff(t)
    dt_mean = float(np.mean(dt))
    dt_std = float(np.std(dt, ddof=1)) if len(dt) > 1 else 0.0
    # Lưới đều khớp với các mẫu: t ≈ a·k + b (k = chỉ số vòng quét, tính cả chỗ mất mẫu).
    # Jitter của timestamp không tích luỹ nên lưới này nằm sát các mẫu → nội suy gần như
    # không làm suy giảm tần số cao (neo lưới ở t[0] sẽ lệch cả lưới theo jitter của mẫu đầu).
    k = np.round((t - t[0]) / dt_mean).astype(int)
    if len(np.unique(k)) == len(k):
        a_fit, b_fit = np.polyfit(k, t, 1)
    else:
        a_fit, b_fit = dt_mean, t[0]
    dt_mean = float(a_fit)
    t_u = b_fit + np.arange(k[-1] + 1) * dt_mean
    t_u = t_u[(t_u >= t[0]) & (t_u <= t[-1])]
    y_u = np.interp(t_u, t, y)                       # tín hiệu trên lưới đều (đầu vào FFT / bộ lọc)
    mean = float(np.mean(y_u))
    return {
        "name": name, "t_raw": t, "y_raw": y, "dt": dt,
        "dt_mean": dt_mean, "dt_std": dt_std, "jitter_pct": 100.0 * dt_std / dt_mean,
        "grid_dev_ms": float(np.std(t - (b_fit + k * dt_mean))) * 1000.0,
        "fs": 1.0 / dt_mean, "t": t_u, "y_u": y_u, "mean": mean,
        "resid": y_u - mean,                         # chỉ trừ trung bình → dùng cho PSD
    }


def psd_onesided(x, fs):
    """PSD một phía (x²/Hz) bằng FFT thường của TOÀN BỘ bản ghi:
    X[k] = rfft(x),  P[k] = 2·|X[k]|² / (fs·N)  (k = 0 và Nyquist khi N chẵn không nhân 2),
    f[k] = k·fs/N, độ phân giải Δf = fs/N."""
    x = np.asarray(x, dtype=float)
    n = len(x)
    p = (np.abs(np.fft.rfft(x)) ** 2) / (fs * n)
    if n % 2 == 0:
        p[1:-1] *= 2
    else:
        p[1:] *= 2
    return np.fft.rfftfreq(n, 1.0 / fs), p


def parseval_terms(x, fs):
    """Parseval cho tín hiệu x đưa vào FFT: a = Σ P_k·Δf (Δf = fs/N, mọi k), d = σ² (ddof = 0)."""
    x = np.asarray(x, dtype=float)
    _, P = psd_onesided(x, fs)
    return {"a": float(np.sum(P) * fs / len(x)), "d": float(np.var(x))}


def psd_average(preps, key="resid", signals=None):
    """PSD (mm²/Hz) từng lần đo rồi lấy trung bình trên một lưới tần số chung
    (các lần đo có fs và N hơi khác nhau). signals: list mảng thay cho preps[i][key]."""
    curves = []
    for i, p in enumerate(preps):
        x = (signals[i] if signals is not None else p[key]) * 1000.0
        x = x - np.mean(x)
        curves.append(psd_onesided(x, p["fs"]))
    nf = min(len(f) for f, _ in curves)
    fmax = min(f[-1] for f, _ in curves)
    f_c = np.linspace(0.0, fmax, nf)
    P_c = np.mean([np.interp(f_c, f, P) for f, P in curves], axis=0)
    return f_c, P_c


def psd_suggestions(f, P, df):
    """Gợi ý dựa trên hình dạng phổ (chỉ là gợi ý)."""
    out = {"lf_rise_db": 0.0, "flat": False, "texts": []}
    m = f > 0
    if np.count_nonzero(m) < 8:
        out["texts"].append("Phổ quá ngắn để đánh giá.")
        return out
    f1, P1 = f[m], np.maximum(P[m], 1e-12)
    lf_edge = max(3.0 * df, 0.05 * f1[-1])
    lf = f1 <= lf_edge
    rest = ~lf
    bg = float(np.median(P1[rest])) if np.any(rest) else float(np.median(P1))
    if np.any(lf):
        out["lf_rise_db"] = float(10 * np.log10(np.mean(P1[lf]) / bg))
        if out["lf_rise_db"] > 6.0:
            out["texts"].append(
                f"Năng lượng dâng ở tần số thấp (+{out['lf_rise_db']:.1f} dB dưới {lf_edge:.2f} Hz) "
                "→ drift / nhiễu 1/f, không lọc được vì trùng tín hiệu DC (phổ chồng lấp).")
    bands = np.array_split(P1[rest], 4) if np.count_nonzero(rest) >= 8 else [P1]
    bm = [np.mean(b) for b in bands if len(b)]
    spread = 10 * np.log10(max(bm) / min(bm))
    if out["lf_rise_db"] <= 6.0 and spread < 6.0:
        out["flat"] = True
        out["texts"].insert(0, f"Phổ gần phẳng (chênh lệch giữa các dải {spread:.1f} dB) "
                               "→ nhiễu trắng, dùng lọc thông thấp.")
    return out


def design_filter(fs, order, fc):
    """Butterworth thông thấp dạng SOS."""
    if not HAVE_SCIPY:
        raise RuntimeError("Thiếu thư viện scipy: không thiết kế được bộ lọc (pip install scipy).")
    nyq = fs / 2.0
    if not (1 <= order <= 6):
        raise ValueError("Bậc bộ lọc phải từ 1 đến 6.")
    if not (0 < fc < nyq):
        raise ValueError(f"Tần số cắt fc phải trong (0, {nyq:.2f}) Hz (Nyquist).")
    return sps.butter(order, fc, btype="low", fs=fs, output="sos")


def filter_response(sos, f, fs):
    """|H(f)|² hiệu dụng: filtfilt áp bộ lọc 2 lần (thuận + ngược) nên biên độ bình phương, pha 0."""
    _, h = sps.sosfreqz(sos, worN=np.asarray(f), fs=fs)
    return np.abs(h) ** 2


def apply_filter(sos, y):
    """Lọc 2 chiều (sosfiltfilt) tín hiệu đã nội suy: trừ trung bình, lọc, cộng lại trung bình."""
    m = float(np.mean(y))
    padlen = min(len(y) - 1, 3 * (2 * len(sos) + 1))
    return sps.sosfiltfilt(sos, y - m, padlen=padlen) + m


def fft_pipeline(runs, d_exact, order=4, fc=0.3):
    """Chạy 5B → 5E cho danh sách runs [(tên, t, y_m)]. Trả về dict kết quả."""
    preps = [fft_prepare_run(n, t, y) for n, t, y in runs]
    f, P = psd_average(preps, "resid")
    fs_mean = float(np.mean([p["fs"] for p in preps]))
    n_min = min(len(p["t"]) for p in preps)
    df = fs_mean / n_min
    # Parseval trên lưới FFT riêng của từng lần đo, rồi lấy trung bình
    pv = [parseval_terms(p["resid"] * 1000.0, p["fs"]) for p in preps]
    area = float(np.mean([q["a"] for q in pv]))
    var_data = float(np.mean([q["d"] for q in pv]))

    res = {"preps": preps, "method": "FFT", "n_fft": n_min, "f": f, "P": P, "df": df, "fs": fs_mean,
           "var_data_mm2": var_data, "psd_area_mm2": area, "white_level": 2 * var_data / fs_mean,
           "suggest": psd_suggestions(f, P, df), "d_exact": d_exact}
    if not HAVE_SCIPY:
        return res

    per_run = []
    for p in preps:
        yf = apply_filter(design_filter(p["fs"], order, fc), p["y_u"])
        D = float(np.mean(yf))
        yo = yf - (D - d_exact)                          # bù sai số hệ thống
        s_b = float(np.std(p["y_u"], ddof=1))
        s_a = float(np.std(yf, ddof=1))
        per_run.append({
            "yf": yf, "yo": yo, "D": D,
            "sigma_before": s_b, "sigma_after": s_a,
            "mean_shift_mm": abs(D - p["mean"]) * 1000.0,
            "snr_before": p["mean"] / max(s_b, 1e-12),
            "snr_after": float(np.mean(yo)) / max(s_a, 1e-12),
        })
    f_raw, P_raw = psd_average(preps, "y_u")
    _, P_flt = psd_average(preps, None, signals=[r["yf"] for r in per_run])
    pool = lambda k: float(np.sqrt(np.mean([r[k] ** 2 for r in per_run])))
    res.update({
        "per_run": per_run,
        "H": filter_response(design_filter(fs_mean, order, fc), f, fs_mean),
        "f_cmp": f_raw, "P_before": P_raw, "P_after": P_flt,
        "sigma_before": pool("sigma_before"), "sigma_after": pool("sigma_after"),
        "offset_before": float(np.mean([r["D"] for r in per_run])) - d_exact,
        "offset_after": float(np.mean([np.mean(r["yo"]) for r in per_run])) - d_exact,
        "snr_before": float(np.mean([r["snr_before"] for r in per_run])),
        "snr_after": float(np.mean([r["snr_after"] for r in per_run])),
        "max_mean_shift_mm": max(r["mean_shift_mm"] for r in per_run),
        "order": order, "fc": fc,
    })
    res["reduction_db"] = 20 * math.log10(res["sigma_before"] / max(res["sigma_after"], 1e-12))
    return res


# =====================================================================
# 1C. PHÂN TÍCH MỘT BẢN GHI DÀI (TAB 2–4) — hàm thuần, không cần ROS/Tk
# =====================================================================
QUANT_STEP_M = 0.0005      # bước lượng tử của dữ liệu khoảng cách (0,5 mm)
MIN_CHANNEL_SAMPLES = 20   # kênh cần ≥ 20 mẫu không NaN mới được phân tích


def plot_samples(ax, t, y, color, label=None, ms=2.5, alpha=0.55, zorder=2):
    """Quy ước chung mọi tab: MẪU ĐO RỜI RẠC vẽ bằng chấm, không nối (mỗi vòng quét = 1 phép đo,
    giữa hai mẫu không có giá trị; nối điểm sẽ vẽ cả nhiễu lượng tử thành răng cưa giả).
    Đường liền chỉ dành cho đại lượng đã xử lý: D̄, d_trend, tín hiệu sau lọc."""
    return ax.plot(t, y, linestyle="none", marker=".", ms=ms, color=color, alpha=alpha,
                   label=label, zorder=zorder)


def moving_trend(t, y, window_s):
    """Xu hướng chậm theo THỜI GIAN: trung bình các mẫu trong [t_i − W/2, t_i + W/2].
    Ở biên cửa sổ bị cắt một phía nên dùng hồi quy tuyến tính cục bộ trong cửa sổ
    (ở giữa bản ghi kết quả trùng với trung bình trượt, ở biên không bị lệch theo độ dốc)."""
    t = np.asarray(t, float)
    y = np.asarray(y, float)
    half = window_s / 2.0
    lo = np.searchsorted(t, t - half, side="left")
    hi = np.searchsorted(t, t + half, side="right")
    out = np.empty_like(y)
    for i in range(len(t)):
        tw, yw = t[lo[i]:hi[i]], y[lo[i]:hi[i]]
        full = (t[i] - t[0] >= half) and (t[-1] - t[i] >= half)
        if full or len(tw) < 3:
            out[i] = np.mean(yw)
        else:
            b, a = np.polyfit(tw - t[i], yw, 1)
            out[i] = a
    return out


def step2_analyze(t, y, d_exact, window_s=10.0, name=""):
    """2A–2B cho một kênh của một bản ghi. d_exact=None → d_exact = D̄ ('Auto')."""
    t = np.asarray(t, float)
    y = np.asarray(y, float)
    ok = ~np.isnan(t) & ~np.isnan(y)
    t, y = t[ok], y[ok]
    if len(t) < MIN_CHANNEL_SAMPLES:
        raise ValueError(f"{name}: chỉ có {len(t)} mẫu hợp lệ (cần ≥ {MIN_CHANNEL_SAMPLES}).")
    order = np.argsort(t)
    t, y = t[order], y[order]
    dt = np.diff(t)
    D = float(np.mean(y))
    if d_exact is None:
        d_exact = D
    trend = moving_trend(t, y, window_s)            # 2B. xu hướng chậm d_trend(t)
    x = y - trend
    return {"name": name, "t": t, "y": y, "N": len(y), "duration": float(t[-1] - t[0]),
            "fs": 1.0 / float(np.mean(dt)),
            "jitter_pct": 100.0 * float(np.std(dt, ddof=1)) / float(np.mean(dt)),
            "mean": D, "sigma": float(np.std(y, ddof=1)), "d_exact": float(d_exact),
            "offset": D - d_exact, "offset_pct": 100.0 * (D - d_exact) / d_exact,
            "window_s": float(window_s), "trend": trend, "sys_curve": trend - d_exact,
            "x": x, "sigma_x": float(np.std(x, ddof=1))}


def step2_npz_dict(r, channel):
    """Gói Step 2: các khoá Tab 3/4 đọc."""
    return {
        "common_t": r["t"], "baseline_curve": r["trend"], "systematic_curve": r["sys_curve"],
        "random_error_series": r["x"], "all_random_errors": r["x"], "overall_mean": r["mean"],
        "d_exact": r["d_exact"], "mean_sys_error": r["offset"], "std": r["sigma_x"],
        "var": r["sigma_x"] ** 2, "channel": channel, "window_s": r["window_s"],
    }


def write_step2_package(base_path, r, channel):
    """Ghi <base>.npz và <base>.csv (CSV cùng 6 cột như trước)."""
    pkg = step2_npz_dict(r, channel)
    np.savez(base_path + ".npz", **pkg)
    with open(base_path + ".csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(['Time (s)', 'Baseline Distance (m)', 'Systematic Error (m)',
                    'Random Error Series (m)', 'Overall Mean (m)', 'Std Sigma (m)'])
        for i in range(len(r["t"])):
            w.writerow([r["t"][i], r["trend"][i], r["sys_curve"][i], r["x"][i], r["mean"], r["sigma_x"]])
    return pkg


def load_step2_package(npz_path, csv_path=None, name=None):
    """Đọc gói Step 2 (mới hoặc cũ). Khoá thừa trong file cũ (Allan, độ dốc…) được bỏ qua."""
    name = name or os.path.splitext(os.path.basename(npz_path))[0]
    m = re.match(r"K(\d)", name)
    ch_from_name = int(m.group(1)) if m else None
    if os.path.exists(npz_path):
        d = np.load(npz_path)
        std_v = max(float(d["std"]), 1e-9)
        ch = int(d["channel"]) if "channel" in d.files else ch_from_name
        return {
            "name": name, "t": d["common_t"], "baseline": d["baseline_curve"],
            "rand_series": d["random_error_series"], "rand_all": d["all_random_errors"],
            "mean": float(d["overall_mean"]), "std": std_v, "var": float(d["var"]),
            "h": 1.0 / (std_v * math.sqrt(2.0)), "channel": ch,
            "d_exact": float(d["d_exact"]) if "d_exact" in d.files else None,
        }
    if csv_path and os.path.exists(csv_path):
        t_l, b_l, r_l = [], [], []
        with open(csv_path, "r") as f:
            reader = csv.reader(f)
            next(reader, None)
            for row in reader:
                if len(row) >= 4:
                    t_l.append(float(row[0]))
                    b_l.append(float(row[1]))
                    r_l.append(float(row[3]))
        r_arr = np.array(r_l)
        std_v = max(float(np.std(r_arr, ddof=1)), 1e-9)
        return {
            "name": name, "t": np.array(t_l), "baseline": np.array(b_l),
            "rand_series": r_arr, "rand_all": r_arr, "mean": float(np.mean(b_l)), "std": std_v, "var": std_v ** 2,
            "h": 1.0 / (std_v * math.sqrt(2.0)), "channel": ch_from_name, "d_exact": None,
        }
    return None


def random_error_stats(x):
    """σ (ddof = 1) và tỷ lệ x_i nằm trong ±σ, ±2σ, ±3σ."""
    x = np.asarray(x, float)
    s = float(np.std(x, ddof=1))
    xc = x - np.mean(x)
    return {"sigma": s, "within": [float(np.mean(np.abs(xc) <= k * s)) * 100.0 for k in (1, 2, 3)]}


def quantized_hist_edges(x, mean_d, q=QUANT_STEP_M, target_bins=14):
    """Biên cột histogram: độ rộng = bội số của q, tâm cột trùng các mức lượng tử
    (d_i chỉ nhận giá trị k·q nên x_i = d_i − d_trend tụ quanh k·q − D̄)."""
    x = np.asarray(x, float)
    c0 = round(mean_d / q) * q - mean_d                  # tâm cột gần 0
    span = max(float(np.max(np.abs(x))), q)
    mult = max(1, int(math.ceil(2 * span / q / target_bins)))
    if mult % 2 == 0:
        mult += 1            # bội số lẻ: biên cột không trùng mức lượng tử
    w = mult * q
    k = int(math.ceil((span + w) / w))
    return c0 + (np.arange(-k, k + 2) - 0.5) * w, w


class LidarMonitorNode(Node):
    def __init__(self):
        super().__init__('lidar_gui_monitor')
        self.sub_scan = self.create_subscription(
            LaserScan, '/scan', self.scan_callback, qos_profile_sensor_data
        )
        self.is_recording = False
        self.start_time = None
        self.last_msg_walltime = 0.0
        self.data = []  # mỗi dòng: [t, d1, d2, d3] (m), NaN nếu kênh không có giá trị
        self.channels = [{"enabled": True, "angle": a} for a in DEFAULT_CH_ANGLES]
        self.window_half_deg = 3.0
        self.gate_min = 0.20
        self.gate_max = 0.50
        self.calib_scans = None  # list khi đang dò hướng ray (Auto-detect)

    def start_recording(self):
        self.data = []
        self.start_time = None
        self.last_msg_walltime = 0.0
        self.is_recording = True

    def stop_recording(self):
        self.is_recording = False

    def scan_callback(self, msg):
        ranges = np.array(msg.ranges, dtype=float)
        angles = msg.angle_min + np.arange(len(ranges)) * msg.angle_increment

        if self.calib_scans is not None:
            self.calib_scans.append((angles, ranges))

        if not self.is_recording:
            return

        now_wall = time.time()
        if now_wall - self.last_msg_walltime < 0.03:
            return
        self.last_msg_walltime = now_wall

        dists = measure_channels(angles, ranges, self.channels,
                                 self.window_half_deg, self.gate_min, self.gate_max)
        if all(math.isnan(d) for d in dists):
            return
        if self.start_time is None:
            self.start_time = now_wall
        self.data.append([now_wall - self.start_time] + dists)


# =====================================================================
# 2. GIAO DIỆN NGƯỜI DÙNG CYBERPUNK ĐA CHẾ ĐỘ (5 TABS - ME4511)
# =====================================================================
class LidarApp:
    def __init__(self, root, ros_node):
        self.root = root
        self.ros_node = ros_node
        self.root.title("CYBER-LIDAR X4 // ME4511 SIGNAL PROCESSING SUITE (ROS 2)")
        self.root.geometry("1400x860")
        self.root.configure(bg=BG_DEEP)

        self.base_dir = os.path.expanduser("~/ydlidar_ws")
        self.temp_dir = os.path.join(self.base_dir, "temp_runs")
        self.saved_dir = os.path.join(self.base_dir, "saved_graphs")
        self.step2_dir = os.path.join(self.base_dir, "step2_results")
        self.analysis_dir = os.path.join(self.base_dir, "analysis_plots")
        for d in (self.temp_dir, self.saved_dir, self.step2_dir, self.analysis_dir):
            os.makedirs(d, exist_ok=True)

        self.state = "Not connected"
        self.driver_process = None
        self.target_duration = 0
        self.boot_wait_start = 0.0
        self.timer_job = None
        self.resize_job = None
        self.current_progress = 0.0
        self.anim_frame = 0

        self.latest_temp_plot = None
        self.latest_temp_csv = None
        self.current_photo = None
        self.current_displayed_file = None
        self.active_plot_data = None

        self.photo_cache = {}
        self.last_render_fn = {}

        self.setup_styles()
        self.setup_ui()
        self.refresh_all_file_lists()

        self.check_hardware_connection()
        self.animate_cyber_effects()

    def setup_styles(self):
        style = ttk.Style()
        style.theme_use('default')
        style.configure('Cyber.TNotebook', background=BG_DEEP, borderwidth=0)
        style.configure(
            'Cyber.TNotebook.Tab',
            background=BG_PANEL, foreground=NEON_CYAN,
            font=('Consolas', 10, 'bold'), padding=[14, 6], borderwidth=1
        )
        style.map(
            'Cyber.TNotebook.Tab',
            background=[('selected', NEON_PINK), ('active', BG_CARD)],
            foreground=[('selected', 'white'), ('active', NEON_GREEN)]
        )
        style.configure(
            "Cyber.Treeview",
            background="#0b1021", foreground=NEON_GREEN, fieldbackground="#0b1021",
            font=("Consolas", 9), rowheight=20, borderwidth=0
        )
        style.configure(
            "Cyber.Treeview.Heading",
            background=BG_CARD, foreground=NEON_CYAN,
            font=("Consolas", 9, "bold"), borderwidth=1
        )
        style.map("Cyber.Treeview", background=[("selected", NEON_PINK)], foreground=[("selected", "white")])

    def create_neon_card(self, parent, title, border_color=NEON_CYAN, expand=False):
        outer = tk.Frame(
            parent, bg=BG_PANEL,
            highlightbackground=border_color, highlightcolor=border_color,
            highlightthickness=2, bd=0
        )
        outer.pack(fill=tk.BOTH if expand else tk.X, expand=expand, pady=(0, 10))

        header = tk.Frame(outer, bg=border_color, height=22)
        header.pack(fill=tk.X)
        tk.Label(
            header, text=f" ◈ {title.upper()}", font=("Consolas", 9, "bold"),
            bg=border_color, fg=BG_DEEP
        ).pack(side=tk.LEFT)

        body = tk.Frame(outer, bg=BG_PANEL, padx=8, pady=6)
        body.pack(fill=tk.BOTH, expand=True)
        return outer, body

    def create_right_screen(self, parent, screen_title, tab_key):
        right_panel = tk.Frame(
            parent, bg=BG_PANEL,
            highlightbackground=NEON_CYAN, highlightcolor=NEON_CYAN,
            highlightthickness=2
        )
        right_panel.pack(side=tk.RIGHT, fill=tk.BOTH, expand=True)

        right_header = tk.Frame(right_panel, bg=BG_CARD, pady=5, padx=10)
        right_header.pack(fill=tk.X)
        tk.Label(
            right_header, text=f"❖ {screen_title}",
            font=("Consolas", 10, "bold"), fg=NEON_CYAN, bg=BG_CARD
        ).pack(side=tk.LEFT)

        lbl_led = tk.Label(
            right_header, text="● LED MATRIX ONLINE", font=("Consolas", 9, "bold"),
            fg=NEON_PINK, bg=BG_CARD
        )
        lbl_led.pack(side=tk.RIGHT)

        lbl_preview = tk.Label(
            right_panel,
            text="⚡ READY FOR ANALYSIS ⚡\n\nSelect files on the left panel and click the step buttons\nto render full-screen Cyberpunk telemetry graphs here...",
            fg=TEXT_MUTED, bg="#090d1c", font=("Consolas", 11), justify="center",
            bd=0, highlightthickness=0
        )
        lbl_preview.pack(fill=tk.BOTH, expand=True, padx=0, pady=0)
        lbl_preview.bind("<Configure>", lambda e, k=tab_key: self.on_tab_screen_resize(e, k))
        return right_panel, lbl_preview, lbl_led

    def setup_ui(self):
        self.banner_canvas = tk.Canvas(
            self.root, height=64, bg="#050711", highlightthickness=0
        )
        self.banner_canvas.pack(fill=tk.X, side=tk.TOP)
        self.banner_canvas.bind("<Configure>", self.draw_cyber_city_banner)

        self.notebook = ttk.Notebook(self.root, style='Cyber.TNotebook')
        self.notebook.pack(fill=tk.BOTH, expand=True, padx=8, pady=6)

        self.tab1 = tk.Frame(self.notebook, bg=BG_DEEP)
        self.tab2 = tk.Frame(self.notebook, bg=BG_DEEP)
        self.tab3 = tk.Frame(self.notebook, bg=BG_DEEP)
        self.tab4 = tk.Frame(self.notebook, bg=BG_DEEP)
        self.tab5 = tk.Frame(self.notebook, bg=BG_DEEP)

        self.notebook.add(self.tab1, text="⚡ TAB 1: RAW SCAN & SAVE")
        self.notebook.add(self.tab2, text="△ TAB 2: STEP 2 (BASELINE & ERRORS)")
        self.notebook.add(self.tab3, text="▥ TAB 3: STEP 3 (HISTOGRAM & GAUSS)")
        self.notebook.add(self.tab4, text="◎ TAB 4: STEP 4 (SNR ANALYSIS)")
        self.notebook.add(self.tab5, text="⚙ TAB 5: STEP 5 (FFT & FILTER)")

        self.build_tab1_scan()
        self.build_tab2_step2()
        self.build_tab3_step3()
        self.build_tab4_step4()
        self.build_tab5_step5()

    def build_tab1_scan(self):
        main_body = tk.Frame(self.tab1, bg=BG_DEEP, padx=6, pady=6)
        main_body.pack(fill=tk.BOTH, expand=True)

        left_panel = tk.Frame(main_body, width=350, bg=BG_DEEP)
        left_panel.pack(side=tk.LEFT, fill=tk.Y, padx=(0, 10))
        left_panel.pack_propagate(False)

        _, status_body = self.create_neon_card(left_panel, "1. SYSTEM STATUS", NEON_CYAN)
        self.lbl_status = tk.Label(
            status_body, text="NOT CONNECTED", font=("Consolas", 14, "bold"),
            fg="white", bg=NEON_RED, pady=5
        )
        self.lbl_status.pack(fill=tk.X)

        self.lbl_port_hint = tk.Label(
            status_body, text="⚡ Scanning for /dev/ttyUSB0...",
            font=("Consolas", 9), fg=TEXT_MUTED, bg=BG_PANEL
        )
        self.lbl_port_hint.pack(anchor="w", pady=(5, 0))

        _, ctrl_body = self.create_neon_card(left_panel, "2. LIDAR CONTROL & PROGRESS", NEON_PINK)

        time_row = tk.Frame(ctrl_body, bg=BG_PANEL)
        time_row.pack(fill=tk.X, pady=2)
        tk.Label(
            time_row, text="Run Duration (s):", font=("Arial", 10, "bold"),
            fg=TEXT_MAIN, bg=BG_PANEL
        ).pack(side=tk.LEFT)

        self.entry_duration = tk.Entry(
            time_row, width=7, font=("Consolas", 12, "bold"), justify="center",
            bg=BG_DEEP, fg=NEON_CYAN, insertbackground=NEON_CYAN,
            highlightbackground=NEON_CYAN, highlightthickness=1, relief=tk.FLAT
        )
        self.entry_duration.insert(0, "120")  # một bản ghi dài
        self.entry_duration.pack(side=tk.RIGHT)

        def _small_entry(parent, default, width=4, fg=NEON_CYAN):
            e = tk.Entry(
                parent, width=width, font=("Consolas", 11, "bold"), justify="center",
                bg=BG_DEEP, fg=fg, insertbackground=fg,
                highlightbackground=fg, highlightthickness=1, relief=tk.FLAT
            )
            e.insert(0, default)
            return e

        def _lbl(parent, text, size=9):
            return tk.Label(parent, text=text, font=("Arial", size, "bold"), fg=TEXT_MAIN, bg=BG_PANEL)

        # Vùng khoảng cách hợp lệ (range gate) và nửa độ rộng cửa sổ góc
        gate_row = tk.Frame(ctrl_body, bg=BG_PANEL)
        gate_row.pack(fill=tk.X, pady=2)
        _lbl(gate_row, "Gate (cm):").pack(side=tk.LEFT)
        self.entry_gate_min = _small_entry(gate_row, "20", 3)
        self.entry_gate_min.pack(side=tk.LEFT, padx=(3, 0))
        _lbl(gate_row, "–").pack(side=tk.LEFT, padx=2)
        self.entry_gate_max = _small_entry(gate_row, "50", 3)
        self.entry_gate_max.pack(side=tk.LEFT)
        self.entry_window_half = _small_entry(gate_row, "3", 3)
        self.entry_window_half.pack(side=tk.RIGHT)
        _lbl(gate_row, "Window ±(°):").pack(side=tk.RIGHT, padx=(0, 3))

        # 3 kênh: mỗi ray cố định ứng với một góc θk
        ch_row = tk.Frame(ctrl_body, bg=BG_PANEL)
        ch_row.pack(fill=tk.X, pady=2)
        self.ch_enabled_vars = []
        self.entry_ch_angles = []
        for i, default in enumerate(f"{a:g}" for a in DEFAULT_CH_ANGLES):
            var = tk.BooleanVar(value=True)
            tk.Checkbutton(
                ch_row, text=f"K{i + 1}", variable=var, font=("Arial", 9, "bold"),
                fg=PALETTE_10[i], bg=BG_PANEL, selectcolor=BG_DEEP,
                activebackground=BG_PANEL, activeforeground=PALETTE_10[i],
                highlightthickness=0, bd=0
            ).pack(side=tk.LEFT)
            e = _small_entry(ch_row, default, 5, PALETTE_10[i])
            e.pack(side=tk.LEFT, padx=(0, 6))
            self.ch_enabled_vars.append(var)
            self.entry_ch_angles.append(e)

        self.btn_detect = tk.Button(
            ctrl_body, text="◉ AUTO-DETECT RAY ANGLES", bg="#2b3868", fg=NEON_YELLOW,
            activebackground=BG_CARD, activeforeground=NEON_YELLOW,
            font=("Consolas", 9, "bold"), relief=tk.FLAT, pady=2,
            command=self.auto_detect_rays, state=tk.DISABLED
        )
        self.btn_detect.pack(fill=tk.X, pady=(2, 0))

        self.lbl_countdown = tk.Label(
            ctrl_body, text="Remaining time: -- s",
            font=("Consolas", 9, "italic"), fg=NEON_YELLOW, bg=BG_PANEL
        )
        self.lbl_countdown.pack(pady=(4, 2))

        self.prog_canvas = tk.Canvas(
            ctrl_body, width=316, height=62, bg=BG_DEEP,
            highlightbackground="#2b3868", highlightthickness=1
        )
        self.prog_canvas.pack(fill=tk.X, pady=6)
        self.draw_progress_and_robot(0.0)

        btn_row = tk.Frame(ctrl_body, bg=BG_PANEL)
        btn_row.pack(fill=tk.X, pady=(4, 2))

        self.btn_start = tk.Button(
            btn_row, text="⚡ START LIDAR", bg=NEON_GREEN, fg=BG_DEEP,
            activebackground="#80ffce", activeforeground=BG_DEEP,
            font=("Consolas", 10, "bold"), relief=tk.FLAT, pady=5,
            command=self.start_lidar, state=tk.DISABLED
        )
        self.btn_start.pack(side=tk.LEFT, expand=True, fill=tk.X, padx=(0, 4))

        self.btn_stop = tk.Button(
            btn_row, text="✖ STOP LIDAR", bg=NEON_RED, fg="white",
            activebackground="#ff7aa2", activeforeground="white",
            font=("Consolas", 10, "bold"), relief=tk.FLAT, pady=5,
            command=self.stop_lidar_manual, state=tk.DISABLED
        )
        self.btn_stop.pack(side=tk.RIGHT, expand=True, fill=tk.X, padx=(4, 0))

        _, exp_body = self.create_neon_card(left_panel, "3. EXPORT GRAPH & DATA", NEON_PURPLE)
        exp_row = tk.Frame(exp_body, bg=BG_PANEL)
        exp_row.pack(fill=tk.X, pady=2)

        self.btn_export = tk.Button(
            exp_row, text="EXPORT", font=("Consolas", 10, "bold"),
            bg=NEON_CYAN, fg=BG_DEEP, activebackground="#99faff",
            relief=tk.FLAT, padx=12, pady=4,
            command=self.export_graph, state=tk.DISABLED
        )
        self.btn_export.pack(side=tk.LEFT)

        tk.Button(
            exp_row, text="▤ CSV FOLDER", font=("Consolas", 8, "bold"),
            bg="#2b3868", fg=NEON_YELLOW, relief=tk.FLAT, padx=6, pady=4,
            command=lambda: subprocess.Popen(["xdg-open", self.saved_dir])
        ).pack(side=tk.LEFT, padx=(5, 0))

        self.lbl_export_status = tk.Label(
            exp_row, text="No data", font=("Consolas", 8, "bold"),
            fg=TEXT_MUTED, bg=BG_PANEL
        )
        self.lbl_export_status.pack(side=tk.RIGHT)

        _, saved_body = self.create_neon_card(left_panel, "4. SAVED GRAPHS", NEON_CYAN, expand=True)

        del_btn_row = tk.Frame(saved_body, bg=BG_PANEL)
        del_btn_row.pack(side=tk.BOTTOM, fill=tk.X, pady=(6, 0))

        tk.Button(
            del_btn_row, text="DELETE", font=("Consolas", 9, "bold"),
            bg="#2b3868", fg=TEXT_MAIN, activebackground=NEON_RED, activeforeground="white",
            relief=tk.FLAT, pady=4, command=self.delete_selected_graph
        ).pack(side=tk.LEFT, expand=True, fill=tk.X, padx=(0, 4))

        tk.Button(
            del_btn_row, text="⚠ DELETE ALL", font=("Consolas", 9, "bold"),
            bg=NEON_RED, fg="white", activebackground="#ff7aa2", activeforeground="white",
            relief=tk.FLAT, pady=4, command=self.delete_all_graphs
        ).pack(side=tk.RIGHT, expand=True, fill=tk.X, padx=(4, 0))

        list_container = tk.Frame(saved_body, bg=BG_DEEP)
        list_container.pack(side=tk.TOP, fill=tk.BOTH, expand=True)

        scrollbar = tk.Scrollbar(list_container, bg=BG_DEEP)
        scrollbar.pack(side=tk.RIGHT, fill=tk.Y)

        self.listbox_saved = tk.Listbox(
            list_container, font=("Consolas", 10), height=4, bg=BG_DEEP, fg=NEON_CYAN,
            selectbackground=NEON_PINK, selectforeground="white",
            highlightthickness=0, relief=tk.FLAT, yscrollcommand=scrollbar.set
        )
        self.listbox_saved.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        self.listbox_saved.bind("<<ListboxSelect>>", self.on_select_saved_graph)
        scrollbar.config(command=self.listbox_saved.yview)

        self.right_panel, self.lbl_plot_preview, self.lbl_led_indicator = self.create_right_screen(
            main_body, "YDLIDAR X4 SIGNAL ANALYSIS SCREEN", "tab1"
        )
        self.data_table_frame = tk.Frame(self.right_panel, bg=BG_PANEL, height=130)
        self.data_table_frame.pack(side=tk.BOTTOM, fill=tk.X, padx=4, pady=(0, 4))
        self.data_table_frame.pack_propagate(False)

        table_header = tk.Frame(self.data_table_frame, bg=BG_CARD)
        table_header.pack(fill=tk.X)
        self.lbl_table_title = tk.Label(
            table_header, text=" ▤ RAW SIGNAL DATA FILE PREVIEW (SCROLLABLE TABLE - SAVED TOGETHER ON EXPORT)",
            font=("Consolas", 8, "bold"), fg=NEON_YELLOW, bg=BG_CARD
        )
        self.lbl_table_title.pack(side=tk.LEFT, pady=2)

        tree_container = tk.Frame(self.data_table_frame, bg=BG_DEEP)
        tree_container.pack(fill=tk.BOTH, expand=True)
        tree_scroll = tk.Scrollbar(tree_container, bg=BG_DEEP)
        tree_scroll.pack(side=tk.RIGHT, fill=tk.Y)

        cols = ("idx", "time") + tuple(f"k{i + 1}" for i in range(NUM_CHANNELS))
        self.tree_data = ttk.Treeview(
            tree_container, columns=cols, show="headings",
            style="Cyber.Treeview", yscrollcommand=tree_scroll.set
        )
        self.tree_data.heading("idx", text="#")
        self.tree_data.heading("time", text="Time (s)")
        self.tree_data.column("idx", width=55, anchor="center")
        self.tree_data.column("time", width=110, anchor="center")
        for i in range(NUM_CHANNELS):
            self.tree_data.heading(f"k{i + 1}", text=f"K{i + 1} Distance (m)")
            self.tree_data.column(f"k{i + 1}", width=150, anchor="center")

        self.tree_data.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        tree_scroll.config(command=self.tree_data.yview)

    def _make_scroll_panel(self, main_body, width=372):
        """Khung trái cuộn được (dùng cho tab có nhiều tuỳ chọn)."""
        outer = tk.Frame(main_body, width=width, bg=BG_DEEP)
        outer.pack(side=tk.LEFT, fill=tk.Y, padx=(0, 10))
        outer.pack_propagate(False)
        canvas = tk.Canvas(outer, bg=BG_DEEP, highlightthickness=0)
        vsb = tk.Scrollbar(outer, orient=tk.VERTICAL, command=canvas.yview, bg=BG_DEEP)
        vsb.pack(side=tk.RIGHT, fill=tk.Y)
        canvas.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        canvas.configure(yscrollcommand=vsb.set)
        inner = tk.Frame(canvas, bg=BG_DEEP)
        win_id = canvas.create_window((0, 0), window=inner, anchor="nw")
        inner.bind("<Configure>", lambda e: canvas.configure(scrollregion=canvas.bbox("all")))
        canvas.bind("<Configure>", lambda e: canvas.itemconfigure(win_id, width=e.width))

        def _wheel(event):
            canvas.yview_scroll(-1 if (event.num == 4 or getattr(event, "delta", 0) > 0) else 1, "units")
        canvas.bind("<Enter>", lambda e: (canvas.bind_all("<Button-4>", _wheel), canvas.bind_all("<Button-5>", _wheel),
                                          canvas.bind_all("<MouseWheel>", _wheel)))
        canvas.bind("<Leave>", lambda e: (canvas.unbind_all("<Button-4>"), canvas.unbind_all("<Button-5>"),
                                          canvas.unbind_all("<MouseWheel>")))
        return inner

    def build_tab2_step2(self):
        main_body = tk.Frame(self.tab2, bg=BG_DEEP, padx=6, pady=6)
        main_body.pack(fill=tk.BOTH, expand=True)
        left_panel = self._make_scroll_panel(main_body)

        def lbl(parent, text, fg=TEXT_MAIN, size=8, bold=False):
            return tk.Label(parent, text=text, font=("Consolas", size, "bold" if bold else "normal"),
                            fg=fg, bg=BG_PANEL, justify="left")

        def btn(parent, text, cmd, bg, fg=BG_DEEP):
            tk.Button(parent, text=text, font=("Consolas", 9, "bold"), bg=bg, fg=fg, relief=tk.FLAT,
                      pady=4, command=cmd).pack(fill=tk.X, pady=(4, 1))

        # ---- Chọn 1 bản ghi
        _, sel_body = self.create_neon_card(left_panel, "1. CHỌN MỘT BẢN GHI DÀI (CSV)", NEON_CYAN)
        lbl(sel_body, "Mỗi vòng quét = 1 phép đo; 3 kênh trong cùng file:", TEXT_MUTED).pack(anchor="w")
        lf = tk.Frame(sel_body, bg=BG_DEEP)
        lf.pack(fill=tk.X)
        sb = tk.Scrollbar(lf, bg=BG_DEEP)
        sb.pack(side=tk.RIGHT, fill=tk.Y)
        self.lb_step2_files = tk.Listbox(
            lf, selectmode=tk.BROWSE, font=("Consolas", 9), height=6, bg=BG_DEEP, fg=NEON_CYAN,
            selectbackground=NEON_PINK, selectforeground="white", highlightthickness=0, relief=tk.FLAT,
            yscrollcommand=sb.set, exportselection=False)
        self.lb_step2_files.pack(side=tk.LEFT, fill=tk.X, expand=True)
        sb.config(command=self.lb_step2_files.yview)
        self.lb_step2_files.bind("<<ListboxSelect>>", lambda e: self._step2_on_select())
        tk.Button(sel_body, text="↻ REFRESH", font=("Consolas", 8, "bold"), bg="#2b3868", fg="white",
                  relief=tk.FLAT, command=self.refresh_all_file_lists).pack(fill=tk.X, pady=(4, 0))

        # ---- Kênh + d_exact
        _, ch_body = self.create_neon_card(left_panel, "2. KÊNH & GIÁ TRỊ CHUẨN d_exact", NEON_GREEN)
        lbl(ch_body, "d_exact (m) điền sẵn từ REF_DIST_M; gõ 'Auto' → d_exact = D̄", TEXT_MUTED).pack(anchor="w")
        self.step2_ch_vars, self.step2_ch_checks, self.entry_step2_dexact = [], [], []
        for i in range(NUM_CHANNELS):
            row = tk.Frame(ch_body, bg=BG_PANEL)
            row.pack(fill=tk.X, pady=1)
            var = tk.BooleanVar(value=False)
            cb = tk.Checkbutton(row, text=f"K{i + 1}", variable=var, font=("Consolas", 9, "bold"),
                                fg=PALETTE_10[i], bg=BG_PANEL, selectcolor=BG_DEEP, activebackground=BG_PANEL,
                                activeforeground=PALETTE_10[i], highlightthickness=0, state=tk.DISABLED)
            cb.pack(side=tk.LEFT)
            lbl(row, "d_exact").pack(side=tk.LEFT, padx=(8, 2))
            e = tk.Entry(row, width=8, font=("Consolas", 10, "bold"), justify="center", bg=BG_DEEP,
                         fg=NEON_YELLOW, insertbackground=NEON_YELLOW, relief=tk.FLAT)
            e.insert(0, f"{REF_DIST_M[i]:.4f}")
            e.pack(side=tk.LEFT)
            self.step2_ch_vars.append(var)
            self.step2_ch_checks.append(cb)
            self.entry_step2_dexact.append(e)
        self.lbl_step2_ch_info = lbl(ch_body, "Chọn một file để nhận kênh có dữ liệu.", TEXT_MUTED)
        self.lbl_step2_ch_info.pack(anchor="w")
        self.lbl_step2_ref_warn = lbl(ch_body, "", NEON_RED, 8, True)
        self.lbl_step2_ref_warn.pack(anchor="w")
        row = tk.Frame(ch_body, bg=BG_PANEL)
        row.pack(fill=tk.X, pady=(3, 0))
        lbl(row, "Cửa sổ xu hướng W (s):").pack(side=tk.LEFT)
        self.entry_step2_window = tk.Entry(row, width=6, font=("Consolas", 10, "bold"), justify="center",
                                           bg=BG_DEEP, fg=NEON_GREEN, insertbackground=NEON_GREEN, relief=tk.FLAT)
        self.entry_step2_window.insert(0, "10")
        self.entry_step2_window.pack(side=tk.RIGHT)

        # ---- Phân tích
        _, an_body = self.create_neon_card(left_panel, "3. PHÂN TÍCH", NEON_PINK)
        btn(an_body, "▥ 2A. THỐNG KÊ CƠ BẢN", self.step2_stats_plot, NEON_GREEN)
        btn(an_body, "⌕ 2B. TÁCH SAI SỐ HỆ THỐNG / NGẪU NHIÊN", self.step2_errors_plot, NEON_PINK, "white")

        # ---- Lưu
        _, save_body = self.create_neon_card(left_panel, "4. LƯU STEP 2 (MỖI KÊNH 1 GÓI)", NEON_PURPLE)
        btn(save_body, "⬇ LƯU GÓI STEP 2 CHO TAB 3/4/5", self.step2_save_result_file, NEON_CYAN)
        self.lbl_step2_info = lbl(save_body, "Trạng thái: chưa phân tích.", NEON_YELLOW)
        self.lbl_step2_info.pack(anchor="w", pady=(4, 0))

        _, self.lbl_preview_tab2, _ = self.create_right_screen(
            main_body, "STEP 2 SCREEN // ONE LONG RECORD: STATISTICS & ERROR SEPARATION", "tab2"
        )
        self.step2_results = None

    # ------------------------------------------------------------------ Tab 2 logic
    def _step2_selected_file(self):
        sel = self.lb_step2_files.curselection()
        if not sel:
            return None
        fname = self.lb_step2_files.get(sel[0])
        return os.path.join(self.saved_dir, os.path.splitext(fname)[0] + ".csv")

    def _step2_on_select(self):
        """Tự nhận kênh có dữ liệu (≥ 20 mẫu) trong file vừa chọn."""
        self.step2_results = None
        path = self._step2_selected_file()
        if not path or not os.path.exists(path):
            self.lbl_step2_ch_info.config(text="File CSV không tồn tại.", fg=NEON_RED)
            return
        t, D, _ = read_run_csv(path)
        info = []
        for i in range(NUM_CHANNELS):
            n_ok = int(np.count_nonzero(~np.isnan(D[:, i]))) if len(t) else 0
            has = n_ok >= MIN_CHANNEL_SAMPLES
            self.step2_ch_checks[i].config(state=tk.NORMAL if has else tk.DISABLED)
            self.step2_ch_vars[i].set(has)
            info.append(f"K{i + 1}: {n_ok} mẫu" + ("" if has else " ✖"))
        dur = (t[-1] - t[0]) if len(t) > 1 else 0.0
        self.lbl_step2_ch_info.config(text=" | ".join(info) + f"\nThời lượng {dur:.1f} s", fg=TEXT_MUTED)
        warns = [w for i in range(NUM_CHANNELS) if self.step2_ch_vars[i].get()
                 for w in [self._step2_dexact_warning(i + 1)] if w]
        self.lbl_step2_ref_warn.config(text="\n".join(warns))

    def _step2_dexact_warning(self, k):
        txt = self.entry_step2_dexact[k - 1].get().strip()
        try:
            v = float(txt)
        except ValueError:
            return ""
        gmin, gmax = self._gate_cm()
        if not (gmin <= v * 100.0 <= gmax):
            return f"⚠ K{k}: d_exact = {v * 100:.2f} cm ngoài gate {gmin:.0f}–{gmax:.0f} cm"
        return ""

    def _step2_compute(self):
        """Chạy 2A–2B cho các kênh được chọn; lưu vào self.step2_results."""
        path = self._step2_selected_file()
        if not path:
            messagebox.showwarning("Chưa chọn file", "Hãy chọn một bản ghi CSV ở mục 1!")
            return None
        try:
            W = float(self.entry_step2_window.get())
            if W <= 0:
                raise ValueError
        except ValueError:
            messagebox.showerror("Lỗi nhập liệu", "Cửa sổ W phải là số giây > 0!")
            return None
        t, D, _ = read_run_csv(path)
        res, errors, warns = [], [], []
        for i in range(NUM_CHANNELS):
            if not self.step2_ch_vars[i].get():
                continue
            txt = self.entry_step2_dexact[i].get().strip()
            if txt.lower() == "auto":
                d_exact = None
            else:
                try:
                    d_exact = float(txt)
                except ValueError:
                    errors.append(f"K{i + 1}: d_exact '{txt}' không hợp lệ (nhập số mét hoặc 'Auto').")
                    continue
            try:
                r = step2_analyze(t, D[:, i], d_exact, W, f"K{i + 1}")
            except ValueError as e:
                errors.append(str(e))
                continue
            r["channel"] = i + 1
            if r["duration"] < 4 * W:
                warns.append(f"K{i + 1}: bản ghi {r['duration']:.0f} s < 4·W — xu hướng kém tin cậy.")
            w = self._step2_dexact_warning(i + 1)
            if w:
                warns.append(w)
            res.append(r)
        if errors:
            messagebox.showerror("Lỗi phân tích", "\n".join(errors))
        if not res:
            if not errors:
                messagebox.showwarning("Chưa chọn kênh", "Không có kênh nào được chọn / có dữ liệu.")
            return None
        self.lbl_step2_ref_warn.config(text="\n".join(warns))
        self.step2_results = {"file": os.path.splitext(os.path.basename(path))[0], "runs": res}
        return self.step2_results

    def _step2_fig(self, filename, nrows, ncols=1, height_ratios=None):
        self.root.update_idletasks()
        pw, ph = self.lbl_preview_tab2.winfo_width(), self.lbl_preview_tab2.winfo_height()
        if pw < 300:
            pw = max(860, self.root.winfo_width() - 400)
        if ph < 300:
            ph = max(650, self.root.winfo_height() - 140)
        fig = plt.figure(figsize=(max(6.5, (pw - 4) / 100), max(4.8, (ph - 4) / 100)), dpi=100,
                         facecolor='#090d1c')
        gs = fig.add_gridspec(nrows, ncols, height_ratios=height_ratios)
        return fig, gs, os.path.join(self.analysis_dir, filename)

    def _step2_show(self, fig, path):
        plt.savefig(path, facecolor=fig.get_facecolor())
        plt.close(fig)
        self._show_img_on_label(self.lbl_preview_tab2, path, "tab2")

    def _ax(self, fig, spec, title=None, size=9):
        ax = fig.add_subplot(spec)
        ax.set_facecolor('#101730')
        if title:
            ax.set_title(title, color=TEXT_MAIN, fontsize=size, fontweight='bold')
        return ax

    def step2_stats_plot(self):
        S = self._step2_compute()
        if not S:
            return
        runs = S["runs"]

        def render():
            fig, gs, path = self._step2_fig("step2A_stats.png", 2, 1, [1.5, 1])
            fig.suptitle(f"BƯỚC 2A: THỐNG KÊ CƠ BẢN — BẢN GHI '{S['file']}'", fontsize=12,
                         fontweight='bold', color=NEON_GREEN, y=0.975)
            ax = self._ax(fig, gs[0], "Dữ liệu gốc theo thời gian, trừ d_exact của từng kênh (mm)")
            for r in runs:
                c = PALETTE_10[r["channel"] - 1]
                plot_samples(ax, r["t"], (r["y"] - r["d_exact"]) * 1000, c, ms=2, alpha=0.5)
                ax.axhline(r["offset"] * 1000, color=c, lw=1.5,
                           label=f"K{r['channel']}: D̄ − d_exact = {r['offset'] * 1000:+.3f} mm")
            ax.axhline(0, color=NEON_YELLOW, ls="--", lw=1)
            ax.set_xlabel("Thời gian (s)", color=NEON_CYAN)
            ax.set_ylabel("d − d_exact (mm)", color=TEXT_MAIN)
            self._style_cyber_axis(ax)
            hdr = (f" {'Kênh':<5}{'N':>6}{'T (s)':>8}{'fs (Hz)':>9}{'jitter':>8}{'D̄ (m)':>11}{'d_exact':>10}"
                   f"{'σ (mm)':>9}{'offset (mm)':>13}{'offset %':>10}")
            lines = [hdr]
            for r in runs:
                lines.append(f" K{r['channel']:<4}{r['N']:>6}{r['duration']:>8.1f}{r['fs']:>9.2f}"
                             f"{r['jitter_pct']:>7.1f}%{r['mean']:>11.5f}{r['d_exact']:>10.4f}"
                             f"{r['sigma'] * 1000:>9.3f}{r['offset'] * 1000:>+13.3f}{r['offset_pct']:>+9.3f}%")
            lines += ["", " σ tính với ddof = 1. offset = D̄ − d_exact."]
            self._step5_text_axis(self._ax(fig, gs[1]), lines, NEON_GREEN, 8.5)
            fig.subplots_adjust(left=0.07, right=0.98, top=0.91, bottom=0.03, hspace=0.32)
            self._step2_show(fig, path)

        self.last_render_fn["tab2"] = render
        render()
        self.lbl_step2_info.config(text=f"2A xong: {len(runs)} kênh. Có thể lưu Step 2.", fg=NEON_GREEN)

    def step2_errors_plot(self):
        S = self._step2_compute()
        if not S:
            return
        runs = S["runs"]

        def render():
            n = len(runs)
            fig, gs, path = self._step2_fig("step2B_errors.png", 3, n)
            W = runs[0]["window_s"]
            fig.suptitle(f"BƯỚC 2B: TÁCH SAI SỐ HỆ THỐNG / NGẪU NHIÊN — W = {W:g} s (trên dữ liệu gốc)",
                         fontsize=12, fontweight='bold', color=NEON_PINK, y=0.985)
            for j, r in enumerate(runs):
                c = PALETTE_10[r["channel"] - 1]
                k = f"K{r['channel']}"
                mm = lambda v: np.asarray(v) * 1000
                ax = self._ax(fig, gs[0, j], f"{k}: thô + D̄ + d_exact + d_trend", 8.5)
                plot_samples(ax, r["t"], mm(r["y"]), c, ms=1.5, alpha=0.45)
                ax.plot(r["t"], mm(r["trend"]), color=NEON_YELLOW, lw=1.6, label="d_trend (TB trượt W)")
                ax.axhline(r["mean"] * 1000, color=NEON_GREEN, ls=":", lw=1.1, label="D̄")
                ax.axhline(r["d_exact"] * 1000, color="white", ls="--", lw=1.0, label="d_exact")
                ax.set_ylabel("mm", color=TEXT_MAIN)
                self._style_cyber_axis(ax)
                ax.legend(fontsize=8, loc="upper right", facecolor='#090d1c', labelcolor=TEXT_MAIN)

                ax = self._ax(fig, gs[1, j], f"{k}: Δd_sys(t) = d_trend − d_exact (offset {r['offset'] * 1000:+.3f} mm)", 8.5)
                ax.plot(r["t"], mm(r["sys_curve"]), color=NEON_YELLOW, lw=1.4)
                ax.axhline(r["offset"] * 1000, color=NEON_GREEN, ls=":", lw=1)
                ax.axhline(0, color="white", ls="--", lw=0.8)
                ax.set_ylabel("mm", color=TEXT_MAIN)
                self._style_cyber_axis(ax, no_legend=True)

                ax = self._ax(fig, gs[2, j], f"{k}: x_i = d_i − d_trend  σ(x) = {r['sigma_x'] * 1000:.3f} mm "
                                             f"(quanh D̄: {r['sigma'] * 1000:.3f})", 8.5)
                plot_samples(ax, r["t"], mm(r["x"]), c, ms=1.8, alpha=0.6)
                ax.axhline(0, color="white", ls="--", lw=0.8)
                for sgn in (1, -1):
                    ax.axhline(sgn * r["sigma_x"] * 1000, color=NEON_YELLOW, ls=":", lw=1)
                ax.set_ylabel("mm", color=TEXT_MAIN)
                ax.set_xlabel("Thời gian (s)", color=NEON_CYAN)
                self._style_cyber_axis(ax, no_legend=True)

            fig.subplots_adjust(left=0.06, right=0.99, top=0.92, bottom=0.07, hspace=0.45, wspace=0.22)
            self._step2_show(fig, path)

        self.last_render_fn["tab2"] = render
        render()
        self.lbl_step2_info.config(text="2B xong.", fg=NEON_GREEN)

    def step2_save_result_file(self):
        S = self.step2_results or self._step2_compute()
        if not S:
            return
        name = simpledialog.askstring(
            "Lưu Step 2", "Tiền tố tên gói (mỗi kênh lưu thành <tiền tố>_K1, _K2, _K3):",
            parent=self.root, initialvalue=S["file"])
        if not name or not name.strip():
            return
        safe = "".join(c if c.isalnum() or c in (' ', '_', '-') else '_' for c in name.strip())
        saved = []
        for r in S["runs"]:
            base = os.path.join(self.step2_dir, f"{safe}_K{r['channel']}")
            write_step2_package(base, r, r["channel"])
            saved.append(os.path.basename(base) + ".csv/.npz")
        self.refresh_all_file_lists()
        self.lbl_step2_info.config(text=f"Đã lưu {len(saved)} gói Step 2.", fg=NEON_GREEN)
        messagebox.showinfo("Đã lưu Step 2", "Đã lưu vào step2_results:\n" + "\n".join(saved))

    def build_tab3_step3(self):
        main_body = tk.Frame(self.tab3, bg=BG_DEEP, padx=6, pady=6)
        main_body.pack(fill=tk.BOTH, expand=True)

        left_panel = tk.Frame(main_body, width=360, bg=BG_DEEP)
        left_panel.pack(side=tk.LEFT, fill=tk.Y, padx=(0, 10))
        left_panel.pack_propagate(False)

        _, sel3_body = self.create_neon_card(
            left_panel, "1. CHỌN GÓI STEP 2 (K1 / K2 / K3)", NEON_CYAN, expand=True
        )
        tk.Label(
            sel3_body, text="Chọn 1–3 gói (mỗi kênh 1 gói, cùng bản ghi):",
            font=("Consolas", 8), fg=TEXT_MUTED, bg=BG_PANEL
        ).pack(anchor="w", pady=(0, 4))

        list_frame = tk.Frame(sel3_body, bg=BG_DEEP)
        list_frame.pack(fill=tk.BOTH, expand=True)
        sb = tk.Scrollbar(list_frame, bg=BG_DEEP)
        sb.pack(side=tk.RIGHT, fill=tk.Y)

        self.lb_step3_files = tk.Listbox(
            list_frame, selectmode=tk.MULTIPLE, font=("Consolas", 10),
            bg=BG_DEEP, fg=NEON_GREEN, selectbackground=NEON_PINK,
            selectforeground="white", highlightthickness=0, relief=tk.FLAT,
            yscrollcommand=sb.set, exportselection=False
        )
        self.lb_step3_files.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        sb.config(command=self.lb_step3_files.yview)

        btn_r = tk.Frame(sel3_body, bg=BG_PANEL)
        btn_r.pack(fill=tk.X, pady=(5, 0))
        tk.Button(
            btn_r, text="↻ REFRESH STEP 2 FILES", font=("Consolas", 8, "bold"),
            bg="#2b3868", fg="white", relief=tk.FLAT, command=self.refresh_all_file_lists
        ).pack(side=tk.LEFT, expand=True, fill=tk.X, padx=(0, 3))
        tk.Button(
            btn_r, text="✖ DELETE FILE", font=("Consolas", 8, "bold"),
            bg=NEON_RED, fg="white", relief=tk.FLAT, command=self.delete_step2_file
        ).pack(side=tk.RIGHT, expand=True, fill=tk.X, padx=(3, 0))

        _, p3a_body = self.create_neon_card(
            left_panel, "3A. HISTOGRAM v(x) + GAUSS + BẢNG ±kσ", NEON_GREEN
        )
        tk.Button(
            p3a_body, text="▥ 1. PLOT FREQUENCY HISTOGRAM v(x)",
            font=("Consolas", 9, "bold"), bg=NEON_GREEN, fg=BG_DEEP,
            relief=tk.FLAT, pady=6, command=self.step3_plot_histogram_only
        ).pack(fill=tk.X, pady=2)

        _, p3b_body = self.create_neon_card(
            left_panel, "3B. GAUSSIAN CURVE p(x) (FIG 2.2)", NEON_PINK
        )
        tk.Button(
            p3b_body, text="▶ 2. PLOT GAUSSIAN CURVE p(x) ONLY",
            font=("Consolas", 9, "bold"), bg=NEON_PINK, fg="white",
            relief=tk.FLAT, pady=6, command=self.step3_plot_gauss_only
        ).pack(fill=tk.X, pady=2)

        _, p3c_body = self.create_neon_card(
            left_panel, "3C. SO SÁNH 3 KÊNH h1, h2, h3 (FIG 2.3)", NEON_PURPLE
        )
        tk.Button(
            p3c_body, text="⚡ 3. SO SÁNH h1, h2, h3 CÁC KÊNH",
            font=("Consolas", 9, "bold"), bg=NEON_CYAN, fg=BG_DEEP,
            relief=tk.FLAT, pady=6, command=self.step3_compare_3_envs
        ).pack(fill=tk.X, pady=2)

        _, self.lbl_preview_tab3, _ = self.create_right_screen(
            main_body, "STEP 3 SCREEN // HISTOGRAM v(x) & GAUSSIAN DENSITY p(x) (SLIDE 53-55)", "tab3"
        )

    def build_tab4_step4(self):
        main_body = tk.Frame(self.tab4, bg=BG_DEEP, padx=6, pady=6)
        main_body.pack(fill=tk.BOTH, expand=True)

        left_panel = tk.Frame(main_body, width=360, bg=BG_DEEP)
        left_panel.pack(side=tk.LEFT, fill=tk.Y, padx=(0, 10))
        left_panel.pack_propagate(False)

        _, sel4_body = self.create_neon_card(
            left_panel, "1. SELECT STEP 2 FILES FOR SNR", NEON_CYAN, expand=True
        )
        tk.Label(
            sel4_body, text="Chọn 1–3 gói Step 2 (các kênh):",
            font=("Consolas", 8), fg=TEXT_MUTED, bg=BG_PANEL
        ).pack(anchor="w", pady=(0, 4))

        list_frame = tk.Frame(sel4_body, bg=BG_DEEP)
        list_frame.pack(fill=tk.BOTH, expand=True)
        sb = tk.Scrollbar(list_frame, bg=BG_DEEP)
        sb.pack(side=tk.RIGHT, fill=tk.Y)

        self.lb_step4_files = tk.Listbox(
            list_frame, selectmode=tk.MULTIPLE, font=("Consolas", 10),
            bg=BG_DEEP, fg=NEON_YELLOW, selectbackground=NEON_PINK,
            selectforeground="white", highlightthickness=0, relief=tk.FLAT,
            yscrollcommand=sb.set, exportselection=False
        )
        self.lb_step4_files.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        sb.config(command=self.lb_step4_files.yview)

        _, p4a_body = self.create_neon_card(
            left_panel, "4A. SIGNAL AMPLITUDE vs NOISE (SEPARATE)", NEON_GREEN
        )
        tk.Button(
            p4a_body, text="◎ 1. PLOT A_signal & σ_noise BANDS",
            font=("Consolas", 9, "bold"), bg=NEON_GREEN, fg=BG_DEEP,
            relief=tk.FLAT, pady=6, command=self.step4_plot_signal_vs_noise
        ).pack(fill=tk.X, pady=2)

        _, p4b_body = self.create_neon_card(
            left_panel, "4B. SNR BAR COMPARISON (SLIDE 73)", NEON_PINK
        )
        tk.Button(
            p4b_body, text="▥ 2. COMPARE SNR & SNR (dB) CHART",
            font=("Consolas", 9, "bold"), bg=NEON_PINK, fg="white",
            relief=tk.FLAT, pady=6, command=self.step4_plot_snr_bars
        ).pack(fill=tk.X, pady=2)

        self.lbl_step4_table = tk.Label(
            left_panel, text="SNR (Slide 73), vật đứng yên:\nA = D̄ (khoảng cách trung bình)\nSNR = D̄ / σ\nSNR(dB) = 20·log10(D̄/σ)",
            font=("Consolas", 9), fg=NEON_CYAN, bg=BG_PANEL, justify="left", padx=8, pady=8
        )
        self.lbl_step4_table.pack(fill=tk.X)

        _, self.lbl_preview_tab4, _ = self.create_right_screen(
            main_body, "STEP 4 SCREEN // SIGNAL-TO-NOISE RATIO (SNR) ANALYSIS (SLIDE 73)", "tab4"
        )

    def build_tab5_step5(self):
        main_body = tk.Frame(self.tab5, bg=BG_DEEP, padx=6, pady=6)
        main_body.pack(fill=tk.BOTH, expand=True)

        left_panel = self._make_scroll_panel(main_body)

        def entry(parent, default, width=6, fg=NEON_CYAN):
            e = tk.Entry(parent, width=width, font=("Consolas", 10, "bold"), justify="center",
                         bg=BG_DEEP, fg=fg, insertbackground=fg, relief=tk.FLAT)
            e.insert(0, default)
            return e

        def label(parent, text, fg=TEXT_MAIN, size=8, bold=False):
            return tk.Label(parent, text=text, font=("Consolas", size, "bold" if bold else "normal"),
                            fg=fg, bg=BG_PANEL, justify="left")

        def button(parent, text, cmd, bg, fg=BG_DEEP):
            b = tk.Button(parent, text=text, font=("Consolas", 9, "bold"), bg=bg, fg=fg,
                          relief=tk.FLAT, pady=4, command=cmd)
            b.pack(fill=tk.X, pady=(4, 1))
            return b

        def radio(parent, text, var, value, color, cmd=None):
            rb = tk.Radiobutton(parent, text=text, variable=var, value=value, font=("Consolas", 8, "bold"),
                                fg=color, bg=BG_PANEL, selectcolor=BG_DEEP, activebackground=BG_PANEL,
                                activeforeground=color, highlightthickness=0, command=cmd)
            rb.pack(side=tk.LEFT, padx=2)
            return rb

        # ---- 5A. Chọn dữ liệu gốc
        _, a_body = self.create_neon_card(left_panel, "5A. CHỌN DỮ LIỆU GỐC (CSV ĐO)", NEON_CYAN)
        label(a_body, "Chọn 1..M lần đo (dữ liệu gốc có timestamp):", TEXT_MUTED).pack(anchor="w")
        lf = tk.Frame(a_body, bg=BG_DEEP)
        lf.pack(fill=tk.X)
        sb = tk.Scrollbar(lf, bg=BG_DEEP)
        sb.pack(side=tk.RIGHT, fill=tk.Y)
        self.lb_step5_files = tk.Listbox(
            lf, selectmode=tk.MULTIPLE, font=("Consolas", 9), height=6,
            bg=BG_DEEP, fg=NEON_CYAN, selectbackground=NEON_PINK, selectforeground="white",
            highlightthickness=0, relief=tk.FLAT, yscrollcommand=sb.set, exportselection=False)
        self.lb_step5_files.pack(side=tk.LEFT, fill=tk.X, expand=True)
        sb.config(command=self.lb_step5_files.yview)
        row = tk.Frame(a_body, bg=BG_PANEL)
        row.pack(fill=tk.X, pady=(3, 0))
        label(row, "Kênh:", bold=True).pack(side=tk.LEFT)
        self.step5_channel = tk.IntVar(value=1)
        for i in range(NUM_CHANNELS):
            radio(row, f"K{i + 1}", self.step5_channel, i + 1, PALETTE_10[i], self._step5_channel_changed)
        tk.Button(row, text="↻", font=("Consolas", 9, "bold"), bg="#2b3868", fg="white", relief=tk.FLAT,
                  command=self.refresh_all_file_lists).pack(side=tk.RIGHT)
        self.lbl_step5_ref_warn = label(a_body, "", NEON_RED, 8, True)
        self.lbl_step5_ref_warn.pack(anchor="w")

        # ---- 5B. Tiền xử lý
        _, b_body = self.create_neon_card(left_panel, "5B. TIỀN XỬ LÝ & KIỂM TRA LẤY MẪU", NEON_GREEN)
        label(b_body, "Bỏ NaN → Δt, jitter → nội suy lưới đều → trừ trung bình", TEXT_MUTED).pack(anchor="w")
        button(b_body, "◉ 1. KIỂM TRA LẤY MẪU & TIỀN XỬ LÝ", self.step5_preprocess_plot, NEON_GREEN)

        # ---- 5C. Phổ
        _, c_body = self.create_neon_card(left_panel, "5C. PHỔ FFT (PSD MỘT PHÍA)", NEON_YELLOW)
        label(c_body, "FFT toàn bộ bản ghi (N mẫu)\n"
                      "→ f_k = k·fs/N, Δf = fs/N, dải 0 → fs/2", TEXT_MUTED).pack(anchor="w")
        button(c_body, "▥ 2. TÍNH & VẼ PSD + GỢI Ý", self.step5_psd_plot, NEON_YELLOW)

        # ---- 5D. Bộ lọc
        _, d_body = self.create_neon_card(left_panel, "5D. THIẾT KẾ BỘ LỌC", NEON_PINK)
        row = tk.Frame(d_body, bg=BG_PANEL)
        row.pack(fill=tk.X)
        label(row, "Butterworth LP  bậc").pack(side=tk.LEFT)
        self.entry_step5_order = entry(row, "4", 3, NEON_PINK)
        self.entry_step5_order.pack(side=tk.LEFT, padx=2)
        label(row, "fc (Hz)").pack(side=tk.LEFT, padx=(6, 2))
        self.entry_step5_fc = entry(row, "0.3", 5, NEON_PINK)
        self.entry_step5_fc.pack(side=tk.LEFT)
        button(d_body, "≋ 3. ĐÁP ỨNG |H(f)| CHỒNG LÊN PSD", self.step5_filter_plot, NEON_PINK, "white")

        # ---- 5E. Bù offset & so sánh
        _, e_body = self.create_neon_card(left_panel, "5E. LỌC + BÙ OFFSET & SO SÁNH", NEON_PURPLE)
        row = tk.Frame(e_body, bg=BG_PANEL)
        row.pack(fill=tk.X)
        label(row, "d_exact (m):").pack(side=tk.LEFT)
        self.entry_step5_dexact = entry(row, f"{REF_DIST_M[0]:.4f}", 8, NEON_GREEN)
        self.entry_step5_dexact.pack(side=tk.RIGHT)
        label(e_body, "y_o = y_f − (D̄ − d_exact)", TEXT_MUTED).pack(anchor="w")
        button(e_body, "⚖ 4. LỌC + BÙ + SO SÁNH TRƯỚC/SAU", self.step5_compare_plot, NEON_PURPLE, "white")

        # ---- 5F. Xuất
        _, f_body = self.create_neon_card(left_panel, "5F. XUẤT KẾT QUẢ", NEON_CYAN)
        button(f_body, "⬇ 5. XUẤT CSV TÍN HIỆU + CSV PHỔ + PNG", self.step5_export, NEON_CYAN)
        self.lbl_step5_status = label(f_body, "Chưa có kết quả." if HAVE_SCIPY else
                                      "⚠ Thiếu scipy: chỉ tính được PSD (numpy),\nkhông thiết kế được bộ lọc. "
                                      "Cài: pip install scipy", NEON_YELLOW if HAVE_SCIPY else NEON_RED)
        self.lbl_step5_status.pack(anchor="w", pady=(3, 0))

        _, self.lbl_preview_tab5, _ = self.create_right_screen(
            main_body, "STEP 5 SCREEN // FFT SPECTRUM, FILTER DESIGN & OFFSET COMPENSATION", "tab5"
        )
        self.step5_result = None
        self._step5_channel_changed(show_popup=False)

    # ------------------------------------------------------------------ Tab 5 helpers
    def _gate_cm(self):
        try:
            return float(self.entry_gate_min.get()), float(self.entry_gate_max.get())
        except (ValueError, AttributeError):
            return 20.0, 50.0

    def _ref_gate_warning(self, k):
        """Cảnh báo nếu khoảng cách chuẩn của kênh k nằm ngoài gate (không ghi được)."""
        gmin, gmax = self._gate_cm()
        ref_cm = REF_DIST_M[k - 1] * 100.0
        if ref_cm < gmin or ref_cm > gmax:
            return (f"⚠ K{k}: d_exact = {ref_cm:.2f} cm nằm NGOÀI gate {gmin:.0f}–{gmax:.0f} cm\n"
                    f"→ kênh này không ghi được dữ liệu. Hãy đổi gate ở Tab 1 nếu cần.")
        return ""

    def _step5_channel_changed(self, show_popup=True):
        k = int(self.step5_channel.get())
        self.entry_step5_dexact.delete(0, tk.END)
        self.entry_step5_dexact.insert(0, f"{REF_DIST_M[k - 1]:.4f}")
        warn = self._ref_gate_warning(k)
        self.lbl_step5_ref_warn.config(text=warn)
        self.step5_result = None
        if warn and show_popup:
            messagebox.showwarning("Giá trị chuẩn ngoài gate", warn)

    def _step5_load_runs(self):
        idx = self.lb_step5_files.curselection()
        if not idx:
            messagebox.showwarning("Chưa chọn dữ liệu", "Hãy chọn ít nhất 1 file CSV đo ở mục 5A!")
            return None
        k = int(self.step5_channel.get())
        runs, skipped = [], []
        for i in idx:
            base = self.lb_step5_files.get(i)
            t, D, _ = read_run_csv(os.path.join(self.saved_dir, base + ".csv"))
            if len(t) == 0 or np.count_nonzero(~np.isnan(D[:, k - 1])) < 16:
                skipped.append(base)
                continue
            runs.append((base, t, D[:, k - 1]))
        if skipped:
            messagebox.showwarning("Thiếu dữ liệu kênh",
                                   f"Kênh K{k} không có đủ dữ liệu (≥ 16 mẫu) trong:\n" + "\n".join(skipped))
        if not runs:
            return None
        return runs

    def _step5_options(self):
        try:
            order = int(self.entry_step5_order.get())
            fc = float(self.entry_step5_fc.get())
            d_exact = float(self.entry_step5_dexact.get())
        except ValueError:
            messagebox.showerror("Lỗi nhập liệu", "Bậc, fc và d_exact phải là số!")
            return None
        return {"order": order, "fc": fc, "d_exact": d_exact}

    def _step5_run(self, need_filter):
        """Đọc dữ liệu + tuỳ chọn, chạy pipeline. Trả về (runs, opts, res) hoặc None."""
        if need_filter and not HAVE_SCIPY:
            messagebox.showerror("Thiếu scipy", "Chưa cài scipy nên không thiết kế/áp dụng được bộ lọc.\n"
                                                "Cài bằng: pip install scipy")
            return None
        runs = self._step5_load_runs()
        if not runs:
            return None
        opts = self._step5_options()
        if not opts:
            return None
        try:
            res = fft_pipeline(runs, opts["d_exact"], opts["order"], opts["fc"])
        except (ValueError, RuntimeError) as e:
            messagebox.showerror("Lỗi xử lý", str(e))
            return None
        res["channel"] = int(self.step5_channel.get())
        self.step5_result = res
        return runs, opts, res

    def _step5_fig(self, filename, nrows, height_ratios=None):
        self.root.update_idletasks()
        pw, ph = self.lbl_preview_tab5.winfo_width(), self.lbl_preview_tab5.winfo_height()
        if pw < 300:
            pw = max(860, self.root.winfo_width() - 400)
        if ph < 300:
            ph = max(650, self.root.winfo_height() - 140)
        fig = plt.figure(figsize=(max(6.5, (pw - 4) / 100), max(4.8, (ph - 4) / 100)), dpi=100,
                         facecolor='#090d1c')
        gs = fig.add_gridspec(nrows, 1, height_ratios=height_ratios)
        axes = [fig.add_subplot(gs[i]) for i in range(nrows)]
        for ax in axes:
            ax.set_facecolor('#101730')
        return fig, axes, os.path.join(self.analysis_dir, filename)

    TEXT_BOX_FONT = 12.5          # cỡ chữ ô chú thích dưới đồ thị (mọi tab)

    def _step5_text_axis(self, ax, lines, color=NEON_GREEN, size=None):
        size = max(size or 0, self.TEXT_BOX_FONT)
        ax.set_facecolor('#0d1328')
        ax.set_xticks([])
        ax.set_yticks([])
        for sp in ax.spines.values():
            sp.set_color(NEON_CYAN)
        ax.text(0.01, 0.96, "\n".join(lines), transform=ax.transAxes, va="top", ha="left",
                fontfamily="monospace", fontsize=size, color=color)

    def _step5_finish(self, fig, out_path):
        plt.savefig(out_path, facecolor=fig.get_facecolor())
        plt.close(fig)
        self._show_img_on_label(self.lbl_preview_tab5, out_path, "tab5")
        self.step5_last_png = out_path

    def _psd_ylim(self, ax, *Ps):
        """Trục y theo các điểm k ≥ 1: P[0] = 0 vì tín hiệu đã trừ trung bình."""
        db = np.concatenate([self._psd_db(P[1:]) for P in Ps])
        ax.set_ylim(float(np.min(db)) - 5, float(np.max(db)) + 5)

    def _psd_db(self, P):
        return 10.0 * np.log10(np.maximum(P, 1e-12))

    # ------------------------------------------------------------------ 5B
    def step5_preprocess_plot(self):
        out = self._step5_run(need_filter=False)
        if not out:
            return
        _, _, res = out
        preps = res["preps"]
        warn_jit = [p["name"] for p in preps if p["jitter_pct"] > 10.0]
        if warn_jit:
            messagebox.showwarning("Jitter lớn", "Jitter Δt > 10 % ở: " + ", ".join(warn_jit)
                                   + "\nPhổ ở tần số cao có thể kém tin cậy.")

        def render():
            fig, (ax1, ax2, ax3, ax4), path = self._step5_fig("step5B_preprocess.png", 4, [1.2, 0.9, 1.2, 0.8])
            k = res["channel"]
            fig.suptitle(f"BƯỚC 5B: TIỀN XỬ LÝ & KIỂM TRA LẤY MẪU — K{k} ({len(preps)} lần đo)",
                         fontsize=12, fontweight='bold', color=NEON_GREEN, y=0.985)
            lines = [" Lần đo            N   Δt TB(ms) σΔt(ms) jitter  fs(Hz)  lệch lưới(ms)"]
            for i, p in enumerate(preps):
                c = PALETTE_10[i % len(PALETTE_10)]
                plot_samples(ax1, p["t_raw"], p["y_raw"] * 1000, c, ms=3, alpha=0.6)
                ax1.plot(p["t"], p["y_u"] * 1000, "-", lw=0.9, color=c, label=f"{p['name']} (nội suy)")
                ax2.plot(p["t_raw"][1:], p["dt"] * 1000, "-", lw=0.8, color=c)
                plot_samples(ax3, p["t"], p["resid"] * 1000, c, ms=2, alpha=0.6, label=p["name"])
                flag = " ⚠" if p["jitter_pct"] > 10 else ""
                nm = p['name'] if len(p['name']) <= 16 else "…" + p['name'][-15:]
                lines.append(f" {nm:<16} {len(p['t']):>4}  {p['dt_mean'] * 1000:>7.1f}  "
                             f"{p['dt_std'] * 1000:>6.2f}  {p['jitter_pct']:>5.1f}%{flag} {p['fs']:>6.2f}  "
                             f"{p['grid_dev_ms']:>8.1f}")
            ax1.set_title("Dữ liệu gốc (chấm) và sau nội suy lên lưới đều của từng lần đo (đường)",
                          color=TEXT_MAIN, fontsize=10, fontweight='bold')
            ax1.set_ylabel("Khoảng cách (mm)", color=TEXT_MAIN)
            ax2.axhline(np.mean([p["dt_mean"] for p in preps]) * 1000, color=NEON_YELLOW, ls="--", lw=1)
            ax2.set_title("Khoảng lấy mẫu Δt_i (đường vàng: Δt trung bình)", color=TEXT_MAIN, fontsize=10,
                          fontweight='bold')
            ax2.set_ylabel("Δt (ms)", color=TEXT_MAIN)
            ax3.set_title("Sau khi trừ trung bình (đầu vào FFT)", color=TEXT_MAIN,
                          fontsize=10, fontweight='bold')
            ax3.set_ylabel("mm", color=TEXT_MAIN)
            ax3.set_xlabel("Thời gian (s)", color=NEON_CYAN, fontweight='bold')
            for ax in (ax1, ax3):
                self._style_cyber_axis(ax)
            self._style_cyber_axis(ax2, no_legend=True)
            if warn_jit:
                lines.append(" ⚠ Jitter > 10 %: " + ", ".join(warn_jit))
            self._step5_text_axis(ax4, lines, size=8)
            fig.subplots_adjust(left=0.07, right=0.98, top=0.90, bottom=0.03, hspace=0.50)
            self._step5_finish(fig, path)

        self.last_render_fn["tab5"] = render
        render()
        self.lbl_step5_status.config(text=f"5B xong: {len(preps)} lần đo K{res['channel']}.", fg=NEON_GREEN)

    # ------------------------------------------------------------------ 5C
    def step5_psd_plot(self):
        out = self._step5_run(need_filter=False)
        if not out:
            return
        _, _, res = out

        def render():
            fig, (ax1, ax2), path = self._step5_fig("step5C_psd.png", 2, [2.6, 1.4])
            k = res["channel"]
            fig.suptitle(f"BƯỚC 5C: PHỔ FFT — MẬT ĐỘ PHỔ CÔNG SUẤT (PSD một phía, N = {res['n_fft']}) — K{k}",
                         fontsize=12, fontweight='bold', color=NEON_YELLOW, y=0.975)
            for i, p in enumerate(res["preps"] if len(res["preps"]) > 1 else []):
                f_i, P_i = psd_onesided(p["resid"] * 1000, p["fs"])
                ax1.plot(f_i, self._psd_db(P_i), lw=0.6, alpha=0.35, color=PALETTE_10[i % len(PALETTE_10)])
            ax1.plot(res["f"], self._psd_db(res["P"]), color=NEON_YELLOW, lw=1.8,
                     label=("PSD của bản ghi (FFT)" if len(res["preps"]) == 1
                            else f"PSD trung bình {len(res['preps'])} bản ghi"))
            wl = 10 * np.log10(res["white_level"])
            ax1.axhline(wl, color=NEON_GREEN, ls="--", lw=1.2,
                        label=f"Nhiễu trắng lý thuyết 2σ²/fs = {res['white_level']:.4f} mm²/Hz ({wl:.1f} dB)")
            sug = res["suggest"]
            ax1.set_xlim(0, res["fs"] / 2)
            self._psd_ylim(ax1, res["P"])
            ax1.set_xlabel("Tần số (Hz)   [0 → fs/2 = Nyquist]", color=NEON_CYAN, fontweight='bold')
            ax1.set_ylabel("PSD (dB re 1 mm²/Hz)", color=TEXT_MAIN, fontweight='bold')
            ax1.set_title(f"Độ phân giải Δf = fs/N = {res['df']:.4f} Hz  |  fs = {res['fs']:.2f} Hz",
                          color=TEXT_MAIN, fontsize=10, fontweight='bold')
            self._style_cyber_axis(ax1)
            a, d = res["psd_area_mm2"], res["var_data_mm2"]
            e = abs(a - d) / d * 100
            lines = [f" PARSEVAL: diện tích dưới PSD = {a:.5f} mm²  |  σ² dữ liệu = {d:.5f} mm²  "
                     f"(lệch {e:.2g} %) → {'khớp' if e < 1 else 'KHÔNG khớp'} (ngưỡng 1 %)",
                     " GỢI Ý (chỉ tham khảo):"] + [f"  • {t}" for t in sug["texts"]]
            self._step5_text_axis(ax2, lines, NEON_GREEN, 8.5)
            fig.subplots_adjust(left=0.07, right=0.98, top=0.90, bottom=0.03, hspace=0.32)
            self._step5_finish(fig, path)

        self.last_render_fn["tab5"] = render
        render()
        self.lbl_step5_status.config(text="5C xong: " + res["suggest"]["texts"][0][:46] + "…", fg=NEON_GREEN)

    # ------------------------------------------------------------------ 5D
    def step5_filter_plot(self):
        out = self._step5_run(need_filter=True)
        if not out:
            return
        _, opts, res = out

        def render():
            fig, (ax1, ax2), path = self._step5_fig("step5D_filter.png", 2, [3.4, 0.6])
            fig.suptitle(f"BƯỚC 5D: BỘ LỌC BUTTERWORTH THÔNG THẤP bậc {opts['order']}, fc = {opts['fc']:.3f} Hz",
                         fontsize=12, fontweight='bold', color=NEON_PINK, y=0.975)
            ax1.plot(res["f"], self._psd_db(res["P"]), color=NEON_YELLOW, lw=1.4, label="PSD tín hiệu (mm²/Hz)")
            ax1.set_ylabel("PSD (dB re 1 mm²/Hz)", color=NEON_YELLOW, fontweight='bold')
            ax1.set_xlabel("Tần số (Hz)", color=NEON_CYAN, fontweight='bold')
            ax1.set_xlim(0, res["fs"] / 2)
            self._psd_ylim(ax1, res["P"])
            axh = ax1.twinx()
            H_db = 20 * np.log10(np.maximum(res["H"], 1e-6))
            axh.plot(res["f"], H_db, color=NEON_PINK, lw=2.0, label="|H(f)|² (lọc 2 chiều filtfilt)")
            axh.axhline(-3, color=NEON_PINK, ls=":", lw=1)
            axh.axvline(opts["fc"], color=NEON_GREEN, ls="--", lw=1.2, label=f"fc = {opts['fc']:.3f} Hz")
            axh.axvspan(opts["fc"], res["fs"] / 2, color=NEON_PINK, alpha=0.07)
            axh.set_ylim(-80, 5)
            axh.set_ylabel("|H(f)| (dB)", color=NEON_PINK, fontweight='bold')
            axh.tick_params(colors='#a5b8d9', labelsize=9)
            h1, l1 = ax1.get_legend_handles_labels()
            h2, l2 = axh.get_legend_handles_labels()
            self._style_cyber_axis(ax1, no_legend=True)
            leg = ax1.legend(h1 + h2, l1 + l2, loc="lower right", fontsize=10, facecolor='#090d1c',
                             edgecolor=NEON_PINK, framealpha=0.9)
            for t in leg.get_texts():
                t.set_color(TEXT_MAIN)
            ax1.set_title("Đáp ứng tần số chồng lên PSD: vùng tô hồng là dải bị cắt",
                          color=TEXT_MAIN, fontsize=10, fontweight='bold')
            lines = [" Lọc 2 chiều (filtfilt): đáp ứng hiệu dụng |H|², không trễ pha → y_f trùng thời gian "
                     "với dữ liệu gốc."]
            self._step5_text_axis(ax2, lines, NEON_GREEN, 8.5)
            fig.subplots_adjust(left=0.07, right=0.93, top=0.90, bottom=0.03, hspace=0.30)
            self._step5_finish(fig, path)

        self.last_render_fn["tab5"] = render
        render()
        self.lbl_step5_status.config(text="5D xong.", fg=NEON_GREEN)

    # ------------------------------------------------------------------ 5E
    def step5_compare_plot(self):
        out = self._step5_run(need_filter=True)
        if not out:
            return
        _, opts, res = out
        if res["max_mean_shift_mm"] >= 0.01:
            messagebox.showwarning(
                "Trung bình bị lệch",
                f"Trung bình sau lọc lệch {res['max_mean_shift_mm']:.4f} mm so với trước lọc (≥ 0,01 mm).\n"
                "Thường do hiệu ứng biên của bộ lọc khi bản ghi quá ngắn.")

        def render():
            fig, (ax1, ax2, ax3), path = self._step5_fig("step5E_compare.png", 3, [1.4, 1.3, 1.3])
            k = res["channel"]
            fig.suptitle(f"BƯỚC 5E: LỌC + BÙ OFFSET — K{k}, d_exact = {res['d_exact']:.4f} m",
                         fontsize=12, fontweight='bold', color=NEON_PURPLE, y=0.98)
            p0, r0 = res["preps"][0], res["per_run"][0]
            plot_samples(ax1, p0["t_raw"], p0["y_raw"] * 1000, TEXT_MUTED, ms=2.2, alpha=0.6, label="Mẫu đo thô")
            ax1.plot(p0["t"], r0["yf"] * 1000, color=NEON_CYAN, lw=1.6, label="Sau lọc y_f")
            ax1.plot(p0["t"], r0["yo"] * 1000, color=NEON_GREEN, lw=1.6, label="Sau bù y_o")
            ax1.axhline(res["d_exact"] * 1000, color=NEON_YELLOW, ls="--", lw=1.2, label="d_exact")
            ax1.axhline(r0["D"] * 1000, color=NEON_PINK, ls=":", lw=1.2, label=f"D̄ = {r0['D'] * 1000:.2f} mm")
            ax1.set_title(f"Lần đo 1 ({p0['name']}) — Lọc chỉ giảm sai số ngẫu nhiên; "
                          "offset (0 Hz) chỉ bù được bằng d_exact", color=TEXT_MAIN, fontsize=10, fontweight='bold')
            ax1.set_ylabel("Khoảng cách (mm)", color=TEXT_MAIN)
            ax1.set_xlabel("Thời gian (s)", color=NEON_CYAN)
            self._style_cyber_axis(ax1)
            ax2.plot(res["f_cmp"], self._psd_db(res["P_before"]), color=TEXT_MUTED, lw=1.2, label="PSD trước lọc")
            ax2.plot(res["f_cmp"], self._psd_db(res["P_after"]), color=NEON_CYAN, lw=1.5, label="PSD sau lọc")
            ax2.axvline(opts["fc"], color=NEON_GREEN, ls="--", lw=1, label=f"fc = {opts['fc']:.3f} Hz")
            ax2.set_xlim(0, res["fs"] / 2)
            self._psd_ylim(ax2, res["P_before"], res["P_after"])
            ax2.set_ylabel("PSD (dB re 1 mm²/Hz)", color=TEXT_MAIN)
            ax2.set_xlabel("Tần số (Hz)", color=NEON_CYAN)
            ax2.set_title("PSD trước / sau lọc (trung bình các lần đo)", color=TEXT_MAIN, fontsize=10,
                          fontweight='bold')
            self._style_cyber_axis(ax2)
            db = lambda v: 20 * math.log10(max(v, 1e-12))
            mean_ok = res["max_mean_shift_mm"] < 0.01
            lines = [
                f" {'Đại lượng':<34}{'Trước':>14}{'Sau':>14}",
                f" {'σ (mm)':<34}{res['sigma_before'] * 1000:>14.4f}{res['sigma_after'] * 1000:>14.4f}"
                f"   giảm {res['reduction_db']:.2f} dB",
                f" {'Offset D̄ − d_exact (mm)  [trước/sau bù]':<34}{res['offset_before'] * 1000:>+14.4f}"
                f"{res['offset_after'] * 1000:>+14.4f}",
                f" {'SNR = TB/σ (như Tab 4)':<34}{res['snr_before']:>14.1f}{res['snr_after']:>14.1f}",
                f" {'SNR (dB) = 20·log10(TB/σ)':<34}{db(res['snr_before']):>14.2f}{db(res['snr_after']):>14.2f}",
                f" TB trước/sau lọc lệch {res['max_mean_shift_mm']:.4f} mm → "
                + ("OK (< 0,01 mm)" if mean_ok else "⚠ CẢNH BÁO"),
            ]
            self._step5_text_axis(ax3, lines, NEON_GREEN if mean_ok else NEON_YELLOW, 9)
            fig.subplots_adjust(left=0.07, right=0.98, top=0.92, bottom=0.03, hspace=0.42)
            self._step5_finish(fig, path)

        self.last_render_fn["tab5"] = render
        render()
        self.lbl_step5_status.config(
            text=f"5E xong: σ {res['sigma_before'] * 1000:.3f} → {res['sigma_after'] * 1000:.3f} mm "
                 f"({res['reduction_db']:.1f} dB).", fg=NEON_GREEN)

    # ------------------------------------------------------------------ 5F
    def step5_export(self):
        res = self.step5_result
        if not res or "per_run" not in res:
            messagebox.showwarning("Chưa có kết quả", "Hãy chạy bước 5E (LỌC + BÙ + SO SÁNH) trước khi xuất.")
            return
        name = simpledialog.askstring("Xuất kết quả Bước 5", "Tên bộ kết quả (vd K1_lp03):", parent=self.root,
                                      initialvalue=f"K{res['channel']}_fft")
        if not name or not name.strip():
            return
        safe = "".join(c if c.isalnum() or c in ("_", "-") else "_" for c in name.strip())
        out_dir = os.path.join(self.base_dir, "step5_results")
        os.makedirs(out_dir, exist_ok=True)
        sig_path = os.path.join(out_dir, f"{safe}_signal.csv")
        psd_path = os.path.join(out_dir, f"{safe}_psd.csv")
        with open(sig_path, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["Lần đo", "Thời gian (s)", "Thô (m)", "Sau lọc (m)", "Sau bù (m)"])
            for p, r in zip(res["preps"], res["per_run"]):
                for i in range(len(p["t"])):
                    w.writerow([p["name"], f"{p['t'][i]:.6f}", f"{p['y_u'][i]:.6f}", f"{r['yf'][i]:.6f}",
                                f"{r['yo'][i]:.6f}"])
        with open(psd_path, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["Tần số (Hz)", "PSD trước (mm²/Hz)", "PSD sau (mm²/Hz)"])
            for fi, a, b in zip(res["f_cmp"], res["P_before"], res["P_after"]):
                w.writerow([f"{fi:.6f}", f"{a:.6e}", f"{b:.6e}"])
        saved = [sig_path, psd_path]
        png = getattr(self, "step5_last_png", None)
        if png and os.path.exists(png):
            dst = os.path.join(out_dir, f"{safe}.png")
            shutil.copy2(png, dst)
            saved.append(dst)
        self.lbl_step5_status.config(text=f"Đã xuất vào step5_results/{safe}_*", fg=NEON_GREEN)
        messagebox.showinfo("Đã xuất", "Đã lưu:\n" + "\n".join(saved))

    def _load_step2_packages(self, listbox_widget, max_count=3):
        indices = listbox_widget.curselection()
        if not indices:
            messagebox.showwarning("No Selection", "Please select at least 1 Step-2 file from the list!")
            return None
        if len(indices) > max_count:
            messagebox.showwarning("Limit", f"Please select at most {max_count} files!")
            return None

        pkgs = []
        for idx in indices:
            fname = listbox_widget.get(idx)
            base = os.path.splitext(fname)[0]
            p = load_step2_package(os.path.join(self.step2_dir, base + ".npz"),
                                   os.path.join(self.step2_dir, fname), base)
            if p:
                pkgs.append(p)
        return pkgs

    def step3_plot_histogram_only(self):
        pkgs = self._load_step2_packages(self.lb_step3_files, max_count=3)
        if not pkgs:
            return

        def render():
            n = len(pkgs)
            self.root.update_idletasks()
            pw, ph = self.lbl_preview_tab3.winfo_width(), self.lbl_preview_tab3.winfo_height()
            pw = pw if pw >= 300 else max(860, self.root.winfo_width() - 400)
            ph = ph if ph >= 300 else max(650, self.root.winfo_height() - 140)
            fig = plt.figure(figsize=(max(6.5, (pw - 4) / 100), max(4.8, (ph - 4) / 100)), dpi=100,
                             facecolor='#090d1c')
            gs = fig.add_gridspec(2, n, height_ratios=[2.0, 1])
            out_path = os.path.join(self.analysis_dir, "step3_hist_only.png")
            fig.suptitle("BƯỚC 3A: HISTOGRAM v(x) CỦA SAI SỐ NGẪU NHIÊN x_i + ĐƯỜNG GAUSS p(x) = h/√π·e^(−h²x²)",
                         fontsize=12, fontweight='bold', color=NEON_GREEN, y=0.975)
            lines = [f" {'Gói':<16}{'n':>6}{'σ (mm)':>9}{'h (1/m)':>9}{'±σ':>8}{'±2σ':>8}{'±3σ':>8}"
                     f"{'cột (mm)':>10}"]
            for i, p in enumerate(pkgs):
                ax = fig.add_subplot(gs[0, i])
                ax.set_facecolor('#101730')
                x = np.asarray(p["rand_all"], float)
                edges, w = quantized_hist_edges(x, p["mean"])
                color = PALETTE_10[((p.get("channel") or (i + 1)) - 1) % len(PALETTE_10)]
                # mật độ (diện tích = 1) để chồng được p(x)
                ax.hist(x * 1000, bins=edges * 1000, density=True, color=color, edgecolor='white',
                        alpha=0.75, label=f"v(x)/Δx, n = {len(x)}")
                xx = np.linspace(edges[0], edges[-1], 400)
                h = p["h"]
                ax.plot(xx * 1000, (h / np.sqrt(np.pi)) * np.exp(-(h * xx) ** 2) / 1000, color=NEON_YELLOW,
                        lw=2, label=f"Gauss h = {h:.0f} 1/m")
                ax.axvline(0, color="white", ls="--", lw=0.8)
                ax.set_title(f"[{p['name']}] σ = {p['std'] * 1000:.3f} mm", color=TEXT_MAIN, fontsize=9.5,
                             fontweight='bold')
                ax.set_xlabel("x (mm)", color=NEON_CYAN)
                if i == 0:
                    ax.set_ylabel("Mật độ (1/mm)", color=TEXT_MAIN, fontweight='bold')
                self._style_cyber_axis(ax)
                ax.legend(fontsize=9, facecolor='#090d1c', labelcolor=TEXT_MAIN)
                st = random_error_stats(x)
                nm = p['name'] if len(p['name']) <= 15 else "…" + p['name'][-14:]
                lines.append(f" {nm:<16}{len(x):>6}{st['sigma'] * 1000:>9.3f}{h:>9.0f}"
                             f"{st['within'][0]:>7.1f}%{st['within'][1]:>7.1f}%{st['within'][2]:>7.1f}%"
                             f"{w * 1000:>10.1f}")
            lines += [f" {'Gauss lý thuyết':<16}{'':>6}{'':>9}{'':>9}{68.3:>7.1f}%{95.4:>7.1f}%{99.7:>7.1f}%",
                      " Cột rộng = bội số lẻ của 0,5 mm, tâm cột trùng mức lượng tử. Dữ liệu lượng tử 0,5 mm"
                      " (σ cùng cỡ bước lượng tử)",
                      " nên chỉ nhận vài giá trị rời rạc → không thể khớp Gauss hoàn hảo; tỷ lệ ±σ thường lệch vài %."]
            self._step5_text_axis(fig.add_subplot(gs[1, :]), lines, NEON_GREEN, 8.5)
            fig.subplots_adjust(left=0.07, right=0.98, top=0.91, bottom=0.03, hspace=0.30, wspace=0.22)
            plt.savefig(out_path, facecolor=fig.get_facecolor())
            plt.close(fig)
            self._show_img_on_label(self.lbl_preview_tab3, out_path, "tab3")

        self.last_render_fn["tab3"] = render
        render()

    def step3_plot_gauss_only(self):
        pkgs = self._load_step2_packages(self.lb_step3_files, max_count=3)
        if not pkgs:
            return

        def render():
            fig, axes, out_path = self._create_single_or_multi_fig(
                self.lbl_preview_tab3, "step3_gauss_only.png", num_subplots=len(pkgs)
            )
            if len(pkgs) == 1:
                axes = [axes]
            fig.suptitle(
                "BƯỚC 3B: ĐƯỜNG CONG HÀM MẬT ĐỘ PHÂN BỐ SAI SỐ p(x) = (h/√π)·e^(-h²x²) (HÌNH 2.2 - SLIDE 53, 55)",
                fontsize=12, fontweight='bold', color=NEON_PINK, y=0.965
            )
            for i, p in enumerate(pkgs):
                ax = axes[i]
                ax.set_facecolor('#101730')
                span = max(float(np.max(np.abs(p["rand_all"]))) * 1.4, p["std"] * 4.0, 0.002)
                x_m = np.linspace(-span, span, 400)
                h_val = p["h"]
                p_x = (h_val / np.sqrt(np.pi)) * np.exp(-(h_val ** 2) * (x_m ** 2))
                color = PALETTE_10[i % len(PALETTE_10)]

                ax.plot(x_m * 1000.0, p_x, color=color, linewidth=3.5, alpha=0.25)
                ax.plot(
                    x_m * 1000.0, p_x, color=color, linewidth=1.8,
                    label=f"Môi trường: {p['name']} | Độ chụm h = {h_val:.1f} 1/m (σ = {p['std']*1000:.3f} mm)"
                )
                ax.fill_between(x_m * 1000.0, 0, p_x, color=color, alpha=0.12)
                ax.axvline(0.0, color=NEON_YELLOW, linestyle="--", linewidth=1.2)
                ax.set_title(f"Đường cong phân bố chuẩn Gauss p(x) - [{p['name']}]", color=TEXT_MAIN, fontsize=10, fontweight='bold')
                ax.set_ylabel("Mật độ p(x)", color=TEXT_MAIN, fontweight='bold')
                self._style_cyber_axis(ax)

            axes[-1].set_xlabel("Sai số ngẫu nhiên x (mm)", color=NEON_CYAN, fontweight='bold')
            fig.subplots_adjust(left=0.08, right=0.98, top=0.89, bottom=0.09, hspace=0.32)
            plt.savefig(out_path, facecolor=fig.get_facecolor())
            plt.close(fig)
            self._show_img_on_label(self.lbl_preview_tab3, out_path, "tab3")

        self.last_render_fn["tab3"] = render
        render()

    def step3_compare_3_envs(self):
        pkgs = self._load_step2_packages(self.lb_step3_files, max_count=3)
        if not pkgs:
            return
        pkgs_sorted = sorted(pkgs, key=lambda item: item["h"], reverse=True)

        def ref_txt(p):
            d = p.get("d_exact")
            if d is None and p.get("channel") in (1, 2, 3):
                d = REF_DIST_M[p["channel"] - 1]
            return f" @ d_chuẩn {d * 100:.2f} cm" if d is not None else ""

        def render():
            fig, (ax1, ax2), out_path = self._create_single_or_multi_fig(
                self.lbl_preview_tab3, "step3_compare_3envs.png", num_subplots=2
            )
            fig.suptitle(
                "BƯỚC 3C: SO SÁNH h₁, h₂, h₃ CỦA 3 KÊNH TRONG CÙNG MỘT BẢN GHI (HÌNH 2.3 SLIDE 53)",
                fontsize=12, fontweight='bold', color=NEON_CYAN, y=0.965
            )
            max_span = max([max(float(np.max(np.abs(p["rand_all"]))) * 1.3, p["std"] * 3.8) for p in pkgs_sorted] + [0.003])
            x_m = np.linspace(-max_span, max_span, 500)

            ax1.set_facecolor('#101730')
            ax2.set_facecolor('#101730')

            for idx, p in enumerate(pkgs_sorted):
                color = [NEON_GREEN, NEON_CYAN, NEON_PINK][idx % 3]
                h_val = p["h"]
                p_x = (h_val / np.sqrt(np.pi)) * np.exp(-(h_val ** 2) * (x_m ** 2))

                ax1.plot(x_m * 1000.0, p_x, color=color, linewidth=3.5, alpha=0.22)
                ax1.plot(
                    x_m * 1000.0, p_x, color=color, linewidth=2.0,
                    label=f"h_{idx+1} [{p['name']}{ref_txt(p)}]: h = {h_val:.0f} 1/m | σ = {p['std']*1000:.3f} mm | σ² = {p['var']*1e6:.3f} mm²"
                )
                plot_samples(ax2, p["t"], p["rand_series"] * 1000.0, color, ms=2.2, alpha=0.6,
                             label=f"{p['name']} (σ = {p['std']*1000:.3f} mm)")

            ax1.axvline(0.0, color=NEON_YELLOW, linestyle="--", linewidth=1.2)
            ax1.set_title("1. So sánh Đường cong phân bố sai số Gauss p(x) ứng với h1, h2, h3 (Hình 2.3)", color=TEXT_MAIN, fontsize=11, fontweight='bold')
            ax1.set_xlabel("Sai số ngẫu nhiên x (mm)", color=NEON_CYAN, fontweight='bold')
            ax1.set_ylabel("Mật độ phân bố p(x)", color=TEXT_MAIN, fontweight='bold')
            self._style_cyber_axis(ax1)

            ax2.axhline(0.0, color=NEON_YELLOW, linestyle="--", linewidth=1.0)
            ax2.set_title("2. Đối chiếu sai số ngẫu nhiên x_i theo thời gian giữa các kênh (cùng bản ghi)", color=TEXT_MAIN, fontsize=11, fontweight='bold')
            ax2.set_xlabel("Thời gian (s)", color=NEON_CYAN, fontweight='bold')
            ax2.set_ylabel("Sai số ngẫu nhiên (mm)", color=TEXT_MAIN, fontweight='bold')
            self._style_cyber_axis(ax2)

            fig.subplots_adjust(left=0.08, right=0.98, top=0.89, bottom=0.09, hspace=0.32)
            plt.savefig(out_path, facecolor=fig.get_facecolor())
            plt.close(fig)
            self._show_img_on_label(self.lbl_preview_tab3, out_path, "tab3")

        self.last_render_fn["tab3"] = render
        render()

    def step4_plot_signal_vs_noise(self):
        pkgs = self._load_step2_packages(self.lb_step4_files, max_count=3)
        if not pkgs:
            return

        def render():
            fig, (ax1, ax2), out_path = self._create_single_or_multi_fig(
                self.lbl_preview_tab4, "step4_sig_vs_noise.png", num_subplots=2
            )
            fig.suptitle(
                "BƯỚC 4A: PHÂN TÁCH BIÊN ĐỘ TÍN HIỆU (A_Signal) VÀ TẠP ÂM NHIỄU (σ_Noise) (SLIDE 73)",
                fontsize=12, fontweight='bold', color=NEON_GREEN, y=0.965
            )
            ax1.set_facecolor('#101730')
            ax2.set_facecolor('#101730')

            summary_lines = ["SNR (SLIDE 73), vật đứng yên:", "A = D̄, σ = σ(x_i) từ Step 2"]
            for idx, p in enumerate(pkgs):
                color = [NEON_GREEN, NEON_CYAN, NEON_PINK][idx % 3]
                snr_lin = p["mean"] / p["std"]
                snr_db = 20.0 * math.log10(max(snr_lin, 1e-6))
                summary_lines.append(f"• {p['name']}: D̄={p['mean']:.4f} m σ={p['std']*1000:.3f} mm\n   SNR={snr_lin:.1f} ({snr_db:.2f} dB)")

                plot_samples(ax1, p["t"], p["baseline"] + p["rand_series"], color, ms=2.2, alpha=0.5)
                ax1.plot(p["t"], p["baseline"], color=color, linewidth=1.3, label=f"{p['name']}: d_trend (đường) | A = D̄ = {p['mean']:.4f} m")
                ax1.axhline(p["mean"], color=color, linestyle="--", linewidth=0.9)
                plot_samples(ax2, p["t"], p["rand_series"] * 1000.0, color, ms=2.2, alpha=0.6,
                             label=f"{p['name']}: σ_Noise = {p['std']*1000:.3f} mm")

            self.lbl_step4_table.config(text="\n".join(summary_lines))
            ax1.set_title("1. Tín hiệu đo thực tế s(t) = Signal + Noise (Biên độ A_Signal)", color=TEXT_MAIN, fontsize=11, fontweight='bold')
            ax1.set_ylabel("Khoảng cách (m)", color=TEXT_MAIN, fontweight='bold')
            self._style_cyber_axis(ax1)

            ax2.set_title("2. Thành phần Tạp âm nền (Background Noise σ_Noise)", color=TEXT_MAIN, fontsize=11, fontweight='bold')
            ax2.set_xlabel("Thời gian (s)", color=NEON_CYAN, fontweight='bold')
            ax2.set_ylabel("Biên độ nhiễu (mm)", color=TEXT_MAIN, fontweight='bold')
            self._style_cyber_axis(ax2)

            fig.subplots_adjust(left=0.08, right=0.98, top=0.89, bottom=0.09, hspace=0.30)
            plt.savefig(out_path, facecolor=fig.get_facecolor())
            plt.close(fig)
            self._show_img_on_label(self.lbl_preview_tab4, out_path, "tab4")

        self.last_render_fn["tab4"] = render
        render()

    def step4_plot_snr_bars(self):
        pkgs = self._load_step2_packages(self.lb_step4_files, max_count=3)
        if not pkgs:
            return

        def render():
            fig, (ax1, ax2), out_path = self._create_single_or_multi_fig(
                self.lbl_preview_tab4, "step4_snr_bars.png", num_subplots=2
            )
            fig.suptitle(
                "BƯỚC 4B: SO SÁNH SNR GIỮA CÁC KÊNH — SNR = A/σ với A = D̄ (vật đứng yên), σ = σ(x_i) (SLIDE 73)",
                fontsize=12, fontweight='bold', color=NEON_PINK, y=0.965
            )
            names = [f"{p['name']}\nD̄={p['mean']*100:.2f} cm\nσ={p['std']*1000:.3f} mm" for p in pkgs]
            snr_lin_vals = [p["mean"] / p["std"] for p in pkgs]
            snr_db_vals = [20.0 * math.log10(max(v, 1e-6)) for v in snr_lin_vals]
            x_pos = np.arange(len(names))
            bar_colors = [PALETTE_10[((p.get("channel") or (i + 1)) - 1) % len(PALETTE_10)] for i, p in enumerate(pkgs)]

            ax1.set_facecolor('#101730')
            bars1 = ax1.bar(x_pos, snr_lin_vals, width=0.45, color=bar_colors, edgecolor='white')
            ax1.set_xticks(x_pos)
            ax1.set_xticklabels(names, color=TEXT_MAIN, fontweight='bold')
            ax1.set_title("1. Tỷ số SNR tuyến tính (SNR = A_Signal / σ_Noise)", color=TEXT_MAIN, fontsize=11, fontweight='bold')
            ax1.set_ylabel("SNR (Lần)", color=TEXT_MAIN, fontweight='bold')
            for b, v in zip(bars1, snr_lin_vals):
                ax1.text(b.get_x() + b.get_width()/2, b.get_height(), f"{v:.1f}", ha='center', va='bottom', color=NEON_YELLOW, fontweight='bold')
            self._style_cyber_axis(ax1, no_legend=True)

            ax2.set_facecolor('#101730')
            bars2 = ax2.bar(x_pos, snr_db_vals, width=0.45, color=bar_colors, edgecolor='white')
            ax2.set_xticks(x_pos)
            ax2.set_xticklabels(names, color=TEXT_MAIN, fontweight='bold')
            ax2.set_title("2. Tỷ số SNR theo thang đo Decibel: SNR(dB) = 20·log10(A_Signal / σ_Noise)", color=TEXT_MAIN, fontsize=11, fontweight='bold')
            ax2.set_ylabel("SNR (dB)", color=TEXT_MAIN, fontweight='bold')
            for b, v in zip(bars2, snr_db_vals):
                ax2.text(b.get_x() + b.get_width()/2, b.get_height(), f"{v:.2f} dB", ha='center', va='bottom', color=NEON_YELLOW, fontweight='bold')
            self._style_cyber_axis(ax2, no_legend=True)

            snr_txt = ["SNR (vật đứng yên): A = D̄, σ = σ(x_i) từ Step 2"] + [
                f"• {p['name']}: SNR={v:.1f} ({d:.2f} dB)" for p, v, d in zip(pkgs, snr_lin_vals, snr_db_vals)]
            self.lbl_step4_table.config(text="\n".join(snr_txt))
            fig.subplots_adjust(left=0.08, right=0.98, top=0.89, bottom=0.12, hspace=0.62)
            plt.savefig(out_path, facecolor=fig.get_facecolor())
            plt.close(fig)
            self._show_img_on_label(self.lbl_preview_tab4, out_path, "tab4")

        self.last_render_fn["tab4"] = render
        render()

    def _create_single_or_multi_fig(self, target_label, filename, num_subplots=1):
        self.root.update_idletasks()
        pw = target_label.winfo_width()
        ph = target_label.winfo_height()
        if pw < 300:
            pw = max(860, self.root.winfo_width() - 390)
        if ph < 300:
            ph = max(650, self.root.winfo_height() - 140)

        dpi = 100
        fig_w = max(6.5, (pw - 4) / dpi)
        fig_h = max(4.8, (ph - 4) / dpi)

        fig, axes = plt.subplots(
            num_subplots, 1, figsize=(fig_w, fig_h), dpi=dpi, facecolor='#090d1c'
        )
        out_path = os.path.join(self.analysis_dir, filename)
        return fig, axes, out_path

    def _style_cyber_axis(self, ax, no_legend=False):
        ax.tick_params(colors='#a5b8d9', labelsize=9)
        for spine in ax.spines.values():
            spine.set_color('#2a3b6e')
        ax.grid(True, linestyle='--', color='#263563', alpha=0.7)
        if not no_legend:
            leg = ax.legend(loc='upper right', fontsize=10, facecolor='#090d1c', edgecolor=NEON_CYAN, markerscale=3)
            for text in leg.get_texts():
                text.set_color(TEXT_MAIN)

    def _show_img_on_label(self, lbl_widget, img_path, tab_key):
        try:
            photo = tk.PhotoImage(file=img_path)
            self.photo_cache[tab_key] = photo
            lbl_widget.config(image=photo, text="")
        except Exception as e:
            lbl_widget.config(text=f"Rendered at: {img_path}\n(Error: {e})")

    def on_tab_screen_resize(self, event, tab_key):
        if tab_key == "tab1":
            self.on_analysis_screen_resize(event)
            return
        if tab_key in self.last_render_fn and self.last_render_fn[tab_key]:
            if self.resize_job:
                self.root.after_cancel(self.resize_job)
            self.resize_job = self.root.after(220, self.last_render_fn[tab_key])

    def refresh_all_file_lists(self):
        self.listbox_saved.delete(0, tk.END)
        self.lb_step2_files.delete(0, tk.END)
        if os.path.exists(self.saved_dir):
            png_files = sorted([f for f in os.listdir(self.saved_dir) if f.endswith('.png')])
            for f in png_files:
                base = os.path.splitext(f)[0]
                csv_exists = os.path.exists(os.path.join(self.saved_dir, base + '.csv'))
                display_name = f"{base} [.png + .csv]" if csv_exists else f
                self.listbox_saved.insert(tk.END, display_name)
            for f in sorted(x for x in os.listdir(self.saved_dir) if x.endswith('.csv')):
                self.lb_step2_files.insert(tk.END, os.path.splitext(f)[0])   # Tab 2: một bản ghi CSV

        for lb in (self.lb_step3_files, self.lb_step4_files):
            lb.delete(0, tk.END)
        if os.path.exists(self.step2_dir):
            s2_files = sorted([f for f in os.listdir(self.step2_dir) if f.endswith('.csv')])
            for f in s2_files:
                self.lb_step3_files.insert(tk.END, f)
                self.lb_step4_files.insert(tk.END, f)

        # Tab 5 dùng dữ liệu đo GỐC (CSV trong saved_graphs), không dùng file Step 2
        self.lb_step5_files.delete(0, tk.END)
        if os.path.exists(self.saved_dir):
            for f in sorted(x for x in os.listdir(self.saved_dir) if x.endswith('.csv')):
                self.lb_step5_files.insert(tk.END, os.path.splitext(f)[0])

    def delete_step2_file(self):
        sel = self.lb_step3_files.curselection()
        if not sel:
            return
        for idx in sel:
            fname = self.lb_step3_files.get(idx)
            base = os.path.splitext(fname)[0]
            for ext in (".csv", ".npz"):
                p = os.path.join(self.step2_dir, base + ext)
                if os.path.exists(p):
                    os.remove(p)
        self.refresh_all_file_lists()

    def draw_cyber_city_banner(self, event=None):
        c = self.banner_canvas
        c.delete("all")
        w = event.width if event else c.winfo_width()
        if w < 300:
            w = 1400
        h = 64

        random.seed(42)
        for _ in range(55):
            sx = random.randint(10, w - 10)
            sy = random.randint(4, 34)
            color = random.choice(["#ffffff", NEON_CYAN, NEON_PINK])
            c.create_oval(sx, sy, sx + 2, sy + 2, fill=color, outline="")

        left_buildings = [
            (4, 24, 42, NEON_CYAN), (48, 10, 38, NEON_PINK), (88, 28, 48, NEON_PURPLE),
            (138, 8, 36, NEON_CYAN), (176, 20, 42, NEON_PINK), (220, 16, 36, NEON_GREEN),
        ]
        right_buildings = [
            (w - 256, 18, 36, NEON_PURPLE), (w - 218, 10, 40, NEON_CYAN),
            (w - 176, 24, 44, NEON_PINK), (w - 130, 8, 38, NEON_CYAN),
            (w - 90, 18, 42, NEON_PURPLE), (w - 46, 12, 42, NEON_PINK),
        ]

        for bx, by, bw, neon in (left_buildings + right_buildings):
            c.create_rectangle(bx, by, bx + bw, h, fill="#0c1124", outline=neon, width=1)
            for wy in range(by + 6, h - 6, 7):
                c.create_line(bx + 5, wy, bx + bw - 5, wy, fill=neon, dash=(2, 4))

        c.create_line(0, 52, w, 52, fill=NEON_PINK, width=2)
        c.create_line(0, 61, w, 61, fill=NEON_CYAN, width=2)

        center_x = w / 2
        c.create_text(
            center_x, 20,
            text="⚡ NIGHT CITY LIDAR X4 // ME4511 SIGNAL PROCESSING CENTER ⚡",
            font=("Consolas", 14, "bold"), fill=NEON_CYAN
        )
        c.create_text(
            center_x, 40,
            text="[ ROS 2 HUMBLE ]   •   [ 5-STEP SCIENTIFIC WORKFLOW ]   •   [ CYBER-LED UI ]",
            font=("Consolas", 9, "bold"), fill=NEON_PINK
        )

    def draw_progress_and_robot(self, percent):
        c = self.prog_canvas
        c.delete("all")

        w = 316
        h = 62
        bar_x1, bar_x2 = 20, w - 24
        bar_y1, bar_y2 = 40, 52
        bar_width = bar_x2 - bar_x1

        for gx in range(0, w, 25):
            c.create_line(gx, 0, gx, h, fill="#11172e")

        c.create_rectangle(bar_x1, bar_y1, bar_x2, bar_y2, fill="#0b1021", outline=NEON_PURPLE, width=1)

        pct = max(0.0, min(100.0, percent))
        fill_w = (pct / 100.0) * bar_width
        tip_x = bar_x1 + fill_w

        if fill_w > 1:
            c.create_rectangle(bar_x1, bar_y1 - 1, tip_x, bar_y2 + 1, fill="", outline=NEON_PINK, width=1)
            c.create_rectangle(bar_x1 + 1, bar_y1 + 1, tip_x, bar_y2 - 1, fill=NEON_CYAN, outline="")
            for sx in range(int(bar_x1 + 6), int(tip_x), 8):
                c.create_line(sx, bar_y1 + 1, sx - 3, bar_y2 - 1, fill=BG_DEEP, width=1)

        c.create_text(
            w / 2, bar_y1 + 6, text=f"{pct:.1f}%",
            font=("Consolas", 9, "bold"), fill="#ffffff" if pct < 52 else BG_DEEP
        )

        is_running = (self.state == "Running")
        bounce = (self.anim_frame % 2) * 2 if is_running else 0
        leg_swing = [6, 2, -6, -2][self.anim_frame % 4] if is_running else 2

        rx = tip_x
        ry = bar_y1 - 4 - bounce

        if is_running and pct > 0:
            for i in range(3):
                px = rx - 10 - (self.anim_frame * 3 + i * 6) % 18
                py = ry - 6 + (i * 4)
                p_color = NEON_PINK if (i + self.anim_frame) % 2 == 0 else NEON_CYAN
                c.create_oval(px, py, px + 3, py + 3, fill=p_color, outline="")

        c.create_line(rx - 2, ry - 4, rx - 2 + leg_swing, bar_y1, fill=NEON_PINK, width=2)
        c.create_line(rx + 2, ry - 4, rx + 2 - leg_swing, bar_y1, fill=NEON_CYAN, width=2)
        c.create_rectangle(rx - 7, ry - 15, rx + 7, ry - 4, fill="#192549", outline=NEON_CYAN, width=1)
        core_color = NEON_GREEN if is_running else NEON_PURPLE
        c.create_oval(rx - 2, ry - 12, rx + 2, ry - 8, fill=core_color, outline="")
        c.create_line(rx, ry - 12, rx - leg_swing, ry - 6, fill=NEON_YELLOW, width=2)
        c.create_rectangle(rx - 6, ry - 24, rx + 6, ry - 15, fill="#192549", outline=NEON_PINK, width=1)
        visor_color = NEON_YELLOW if (self.anim_frame % 2 == 0 and is_running) else NEON_CYAN
        c.create_rectangle(rx + 1, ry - 22, rx + 6, ry - 19, fill=visor_color, outline="")
        c.create_oval(rx - 3, ry - 28, rx + 3, ry - 24, fill=NEON_PURPLE, outline=NEON_CYAN)
        if is_running:
            beam_dir = 14 if (self.anim_frame % 2 == 0) else -14
            c.create_line(rx, ry - 26, rx + beam_dir, ry - 32, fill=NEON_GREEN, width=1, dash=(2, 2))

    def animate_cyber_effects(self):
        self.anim_frame = (self.anim_frame + 1) % 8
        if self.state == "Running":
            pulse_color = NEON_CYAN if self.anim_frame % 2 == 0 else NEON_PINK
            self.right_panel.config(highlightbackground=pulse_color)
            self.lbl_led_indicator.config(
                text="● LASER SCANNING ACTIVE",
                fg=NEON_GREEN if self.anim_frame % 2 == 0 else NEON_CYAN
            )
            self.draw_progress_and_robot(self.current_progress)
        else:
            self.right_panel.config(highlightbackground=NEON_CYAN)
            self.lbl_led_indicator.config(text="● LED MATRIX ONLINE", fg=NEON_PINK)

        self.root.after(140, self.animate_cyber_effects)

    def set_state(self, new_state):
        self.state = new_state
        self.lbl_status.config(text=new_state.upper())
        if hasattr(self, "btn_detect"):
            self.btn_detect.config(state=tk.NORMAL if new_state == "Standby" else tk.DISABLED)

        if new_state == "Not connected":
            self.lbl_status.config(bg=NEON_RED, fg="white")
            self.btn_start.config(state=tk.DISABLED)
            self.btn_stop.config(state=tk.DISABLED)
        elif new_state == "Standby":
            self.lbl_status.config(bg=NEON_CYAN, fg=BG_DEEP)
            self.btn_start.config(state=tk.NORMAL)
            self.btn_stop.config(state=tk.DISABLED)
            self.lbl_countdown.config(text="Remaining time: Ready", fg=NEON_CYAN)
        elif new_state == "Running":
            self.lbl_status.config(bg=NEON_GREEN, fg=BG_DEEP)
            self.btn_start.config(state=tk.DISABLED)
            self.btn_stop.config(state=tk.NORMAL)
            self.lbl_export_status.config(text="Receiving Data", fg=NEON_YELLOW)
            self.btn_export.config(state=tk.DISABLED)
        elif new_state == "Finished":
            self.lbl_status.config(bg=NEON_YELLOW, fg=BG_DEEP)
            self.btn_start.config(state=tk.DISABLED)
            self.btn_stop.config(state=tk.DISABLED)
            self.lbl_countdown.config(text="Processing & stabilizing hardware...", fg=NEON_PINK)

    def check_hardware_connection(self):
        usb_exists = os.path.exists('/dev/ttyUSB0')
        if usb_exists:
            if os.access('/dev/ttyUSB0', os.R_OK | os.W_OK):
                self.lbl_port_hint.config(text="⚡ Connected & Ready: /dev/ttyUSB0", fg=NEON_GREEN)
            else:
                self.lbl_port_hint.config(text="⚠ Permission denied on /dev/ttyUSB0 (Run chmod 777)", fg=NEON_YELLOW)
            if self.state == "Not connected":
                self.set_state("Standby")
        else:
            self.lbl_port_hint.config(text="✖ Disconnected: /dev/ttyUSB0 not found", fg=NEON_RED)
            if self.state == "Standby":
                self.set_state("Not connected")

        self.root.after(1500, self.check_hardware_connection)

    def _read_measure_settings(self, need_channels=True):
        """Đọc gate, cửa sổ góc và 3 kênh từ giao diện, gán vào ROS node."""
        try:
            gate_min = float(self.entry_gate_min.get().strip()) / 100.0
            gate_max = float(self.entry_gate_max.get().strip()) / 100.0
            window_half = float(self.entry_window_half.get().strip())
            if not (0.0 < gate_min < gate_max):
                raise ValueError("Gate: cần 0 < min < max (cm)")
            if not (0.5 <= window_half <= 45.0):
                raise ValueError("Window ± phải trong khoảng 0.5 – 45°")
            channels = []
            for i in range(NUM_CHANNELS):
                channels.append({
                    "enabled": bool(self.ch_enabled_vars[i].get()),
                    "angle": float(self.entry_ch_angles[i].get().strip()),
                })
        except ValueError as e:
            msg = str(e) if str(e) and not str(e).startswith("could not") else "Góc kênh phải là số"
            messagebox.showerror("Invalid Input", msg)
            return False
        if need_channels and not any(ch["enabled"] for ch in channels):
            messagebox.showerror("Invalid Input", "Hãy bật ít nhất 1 kênh (K1/K2/K3)!")
            return False
        self.ros_node.gate_min = gate_min
        self.ros_node.gate_max = gate_max
        self.ros_node.window_half_deg = window_half
        self.ros_node.channels = channels
        return True

    def _launch_driver(self):
        self._stop_driver()
        os.system("chmod 777 /dev/ttyUSB0 2>/dev/null")

        if not os.access('/dev/ttyUSB0', os.R_OK | os.W_OK):
            messagebox.showerror(
                "USB Permission Denied",
                "Ubuntu blocked access to /dev/ttyUSB0!\n\nPlease run this command in Terminal first:\nsudo chmod 777 /dev/ttyUSB0"
            )
            return False

        cmd = (
            "export ROS_LOCALHOST_ONLY=1 && "
            "source /opt/ros/humble/setup.bash && "
            "source ~/ydlidar_ws/install/setup.bash && "
            "ros2 launch ydlidar_ros2_driver ydlidar_launch.py"
        )
        self.driver_process = subprocess.Popen(
            cmd, shell=True, executable="/bin/bash", preexec_fn=os.setsid
        )
        return True

    def _stop_driver(self, timeout=3.0):
        """Dừng driver êm (SIGINT) để driver kịp gửi lệnh STOP cho lidar; chỉ kill -9 nếu
        quá thời gian. Kill -9 ngay làm lidar vẫn quay/phát dữ liệu và lần sau không khởi động được."""
        proc, self.driver_process = self.driver_process, None
        if proc:
            try:
                os.killpg(os.getpgid(proc.pid), signal.SIGINT)
            except Exception:
                pass
            try:
                proc.wait(timeout=timeout)
            except Exception:
                pass
        if os.system("pgrep -x ydlidar_ros2_dr >/dev/null 2>&1") == 0:
            os.system("pkill -INT -x ydlidar_ros2_dr 2>/dev/null")
            time.sleep(1.0)
            os.system("pkill -9 -x ydlidar_ros2_dr 2>/dev/null")

    def auto_detect_rays(self):
        """Bật lidar khoảng vài giây, tìm các tấm chắn nằm trong vùng gate và điền góc vào K1–K3."""
        if self.state != "Standby":
            return
        if not self._read_measure_settings(need_channels=False):
            return
        if not self._launch_driver():
            return
        self.state = "Detecting"
        self.lbl_status.config(text="DETECTING", bg=NEON_PURPLE, fg="white")
        for b in (self.btn_start, self.btn_detect):
            b.config(state=tk.DISABLED)
        self.ros_node.calib_scans = []
        self._detect_t0 = time.time()
        self._detect_poll()

    def _detect_poll(self):
        scans = self.ros_node.calib_scans or []
        waited = time.time() - self._detect_t0
        if len(scans) < 25 and waited < 15.0:
            self.lbl_countdown.config(
                text=f"Detecting rays... {len(scans)}/25 scans ({waited:.1f}s)", fg=NEON_YELLOW)
            self.root.after(150, self._detect_poll)
            return

        self.ros_node.calib_scans = None
        self._stop_driver()
        self.set_state("Standby")

        if len(scans) < 5:
            messagebox.showerror("Auto-detect", "Không nhận được dữ liệu /scan từ lidar!")
            return
        clusters = detect_rays(scans[3:], self.ros_node.gate_min, self.ros_node.gate_max, max_rays=20)

        # Hướng dự kiến: K1 lấy theo ô đang nhập, K2/K3 = K1 + độ lệch góc theo bản vẽ đế
        try:
            k1_ref = float(self.entry_ch_angles[0].get().strip())
        except ValueError:
            k1_ref = DEFAULT_CH_ANGLES[0]

        def pick(expected, used):
            best = None
            for c in clusters:
                if id(c) in used:
                    continue
                err = abs(float(_wrap_deg(c["angle"] - expected)))
                if err <= RAIL_SEARCH_TOL_DEG and (best is None or err < best[0]):
                    best = (err, c)
            return best[1] if best else None

        used = set()
        found = [None] * NUM_CHANNELS
        c1 = pick(k1_ref, used)
        if c1:
            found[0] = c1
            used.add(id(c1))
            k1_ref = c1["angle"]
        expected = [k1_ref] + [k1_ref + (DEFAULT_CH_ANGLES[k] - DEFAULT_CH_ANGLES[0])
                               for k in range(1, NUM_CHANNELS)]
        for k in range(1, NUM_CHANNELS):
            c = pick(float(_wrap_deg(expected[k])), used)
            if c:
                found[k] = c
                used.add(id(c))

        win = self.ros_node.window_half_deg
        lines = []
        for k in range(NUM_CHANNELS):
            c = found[k]
            exp_txt = f"dự kiến {float(_wrap_deg(expected[k])):+.0f}°"
            if c:
                self.entry_ch_angles[k].delete(0, tk.END)
                self.entry_ch_angles[k].insert(0, f"{c['angle']:.1f}")
                self.ch_enabled_vars[k].set(True)
                warn = "  ⚠ tấm hẹp hơn cửa sổ góc!" if c["half_width"] < win else ""
                lines.append(f"K{k + 1}: θ = {c['angle']:+.1f}° ({exp_txt})   d ≈ {c['dist'] * 100:.1f} cm{warn}")
            else:
                self.ch_enabled_vars[k].set(False)
                lines.append(f"K{k + 1}: không thấy vật cản quanh {exp_txt} -> TẮT, không ghi")

        # Gợi ý nếu vật nằm ở vị trí đối xứng (lidar đếm góc ngược chiều so với bản vẽ)
        mirrored = [k for k in range(1, NUM_CHANNELS) if found[k] is None and pick(
            float(_wrap_deg(k1_ref - (DEFAULT_CH_ANGLES[k] - DEFAULT_CH_ANGLES[0]))), used)]
        if mirrored:
            lines.append("\n⚠ Có vật ở vị trí đối xứng của " + ", ".join(f"K{k + 1}" for k in mirrored)
                         + ". Kiểm tra lại tham số inverted trong ydlidar.yaml.")
        others = [c for c in clusters if id(c) not in used]
        if others:
            lines.append("\nVật khác trong vùng gate (bị bỏ qua): " + ", ".join(
                f"{c['angle']:+.0f}°/{c['dist'] * 100:.0f}cm" for c in others[:5]))

        n_found = sum(1 for c in found if c)
        self.lbl_countdown.config(text=f"Detected {n_found}/{NUM_CHANNELS} rails from {len(scans)} scans",
                                  fg=NEON_GREEN if n_found else NEON_RED)
        messagebox.showinfo("Auto-detect", "\n".join(lines))

    def start_lidar(self):
        try:
            duration = int(self.entry_duration.get().strip())
            if duration <= 0:
                raise ValueError
        except ValueError:
            messagebox.showerror("Invalid Input", "Please enter a positive integer for Run Duration (seconds)!")
            return
        if not self._read_measure_settings():
            return
        if not self._launch_driver():
            return

        self.current_progress = 0.0
        self.draw_progress_and_robot(0.0)
        self.set_state("Running")

        self.target_duration = duration
        self.boot_wait_start = time.time()
        self.lbl_countdown.config(text="Starting Lidar motor (setup check)...", fg=NEON_YELLOW)
        # Giai đoạn setup: thu vài vòng quét đầu để xem ray nào thực sự có vật cản
        self.ros_node.calib_scans = []
        self.setup_check()

    def setup_check(self):
        if self.state != "Running":
            self.ros_node.calib_scans = None
            return
        scans = self.ros_node.calib_scans or []
        wait_elapsed = time.time() - self.boot_wait_start
        need = SETUP_SCANS + 2  # bỏ 2 vòng đầu khi motor vừa ổn định
        if len(scans) < need:
            if wait_elapsed > 12.0:
                self.ros_node.calib_scans = None
                self.lbl_countdown.config(text="⚠ No /scan data! Check USB data cable / driver.", fg=NEON_RED)
                self.finish_run()
                return
            self.lbl_countdown.config(
                text=f"Setup check: {len(scans)}/{need} scans ({wait_elapsed:.1f}s)", fg=NEON_YELLOW)
            self.timer_job = self.root.after(150, self.setup_check)
            return

        self.ros_node.calib_scans = None
        node = self.ros_node
        hits = np.zeros(NUM_CHANNELS)
        for angles, ranges in scans[2:]:
            d = measure_channels(angles, ranges, node.channels, node.window_half_deg, node.gate_min, node.gate_max)
            hits += ~np.isnan(d)
        ratio = hits / len(scans[2:])

        dropped = []
        for k, ch in enumerate(node.channels):
            if ch["enabled"] and ratio[k] < SETUP_MIN_HIT_RATIO:
                ch["enabled"] = False  # không thấy vật cản -> không ghi kênh này trong lần chạy này
                dropped.append(f"K{k + 1} @{ch['angle']:.0f}° ({ratio[k] * 100:.0f}%)")
        self.setup_dropped = dropped

        if not any(ch["enabled"] for ch in node.channels):
            self.lbl_countdown.config(text="⚠ No obstacle on any rail — nothing recorded", fg=NEON_RED)
            self.timer_job = None
            self.set_state("Finished")
            self._stop_driver()
            messagebox.showwarning(
                "Setup check",
                "Không thấy vật cản ở ray nào trong vùng gate/cửa sổ góc:\n" + "\n".join(dropped)
                + "\n\nKhông ghi dữ liệu. Kiểm tra vị trí tấm chắn hoặc bấm AUTO-DETECT.")
            self.root.after(2500, self.transition_to_standby)
            return

        active = ", ".join(f"K{k + 1}" for k, ch in enumerate(node.channels) if ch["enabled"])
        msg = f"Recording {active}"
        if dropped:
            msg += " | skipped (no obstacle): " + ", ".join(d.split(" ")[0] for d in dropped)
        self.lbl_countdown.config(text=msg, fg=NEON_YELLOW if dropped else NEON_GREEN)
        self.ros_node.start_recording()
        self.boot_wait_start = time.time()
        self.wait_for_first_scan()

    def wait_for_first_scan(self):
        if self.state != "Running":
            return
        if self.ros_node.start_time is not None and len(self.ros_node.data) > 0:
            self.update_timer()
            return

        wait_elapsed = time.time() - self.boot_wait_start
        if wait_elapsed > 9.0:
            self.lbl_countdown.config(text="⚠ No /scan data! Check USB data cable / driver.", fg=NEON_RED)
            self.finish_run()
            return

        self.lbl_countdown.config(
            text=f"Waiting for /scan stream... ({wait_elapsed:.1f}s)", fg=NEON_YELLOW
        )
        self.timer_job = self.root.after(150, self.wait_for_first_scan)

    def update_timer(self):
        if self.state != "Running":
            return
        elapsed = self.ros_node.data[-1][0] if self.ros_node.data else 0.0
        remaining = max(0.0, self.target_duration - elapsed)
        self.current_progress = min(100.0, (elapsed / self.target_duration) * 100.0)
        self.draw_progress_and_robot(self.current_progress)

        if elapsed < self.target_duration:
            self.lbl_countdown.config(
                text=f"Remaining: {remaining:.1f}s | Samples: {len(self.ros_node.data)}", fg=NEON_CYAN
            )
            self.timer_job = self.root.after(150, self.update_timer)
        else:
            self.current_progress = 100.0
            self.draw_progress_and_robot(100.0)
            self.finish_run()

    def stop_lidar_manual(self):
        if self.timer_job:
            self.root.after_cancel(self.timer_job)
            self.timer_job = None
        self.finish_run()

    def finish_run(self):
        self.set_state("Finished")
        self.ros_node.stop_recording()
        self.draw_progress_and_robot(self.current_progress)

        self._stop_driver()

        self.generate_and_autosave_plot()
        self.root.after(3500, self.transition_to_standby)

    def transition_to_standby(self):
        if os.path.exists('/dev/ttyUSB0'):
            self.set_state("Standby")
        else:
            self.set_state("Not connected")

    def update_treeview_table(self, data):
        if not hasattr(self, 'tree_data'):
            return
        self.tree_data.delete(*self.tree_data.get_children())
        fmt = lambda v: "—" if math.isnan(v) else f"{v:.4f}"
        for i, row in enumerate(data):
            self.tree_data.insert(
                "", tk.END,
                values=(i + 1, f"{row[0]:.3f}") + tuple(fmt(v) for v in row[1:1 + NUM_CHANNELS])
            )
        self.lbl_table_title.config(
            text=f" ▤ RAW SIGNAL DATA FILE ({len(data)} SAMPLES) — COMBINED WITH GRAPH IN EXPORTED FILE"
        )

    def render_plot_full_panel(self, data, output_png_path, labels=None):
        self.root.update_idletasks()
        panel_w = self.lbl_plot_preview.winfo_width()
        panel_h = self.lbl_plot_preview.winfo_height()

        if panel_w < 300:
            panel_w = max(860, self.root.winfo_width() - 390)
        if panel_h < 250:
            panel_h = max(500, self.root.winfo_height() - 280)

        dpi = 100
        fig_w = max(7.0, (panel_w - 4) / dpi)
        fig_h = max(4.0, (panel_h - 4) / dpi)

        if labels is None:
            labels = getattr(self, "active_plot_labels", None) or run_csv_header(self.ros_node.channels)[1:]
        arr = np.array(data, dtype=float).reshape(-1, 1 + NUM_CHANNELS)
        times = arr[:, 0]
        actual_duration = float(times[-1]) if len(times) else 0.0

        # Chỉ vẽ các kênh có dữ liệu (kênh không thấy vật cản thì không được ghi)
        active = [k for k in range(NUM_CHANNELS) if np.any(~np.isnan(arr[:, 1 + k]))] or [0]

        fig = plt.figure(figsize=(fig_w, fig_h), dpi=dpi, facecolor='#090d1c')
        gs = GridSpec(len(active), 2, width_ratios=[2.75, 1.0], figure=fig, wspace=0.14, hspace=0.42)
        ax_table = fig.add_subplot(gs[:, 1])

        fig.suptitle(
            f"DỮ LIỆU THÔ YDLIDAR X4 — {len(active)} KÊNH  |  Thời lượng: {actual_duration:.1f}s ({len(arr)} mẫu)",
            fontsize=12, fontweight='bold', color=NEON_CYAN, y=0.965
        )

        stat_lines = [f" Tổng số mẫu : {len(arr)}", "─" * 29]
        axes = []
        for row_i, k in enumerate(active):
            ax = fig.add_subplot(gs[row_i, 0], sharex=axes[0] if axes else None)
            axes.append(ax)
            y = arr[:, 1 + k]
            ok = ~np.isnan(y)
            color = PALETTE_10[k]
            ax.set_facecolor('#101730')
            ax.tick_params(colors='#a5b8d9', labelsize=8)
            for spine in ax.spines.values():
                spine.set_color('#2a3b6e')
            ax.grid(True, linestyle='--', color='#263563', alpha=0.7)
            ax.set_ylabel('Khoảng cách (m)', fontsize=8, color=TEXT_MAIN, fontweight='bold')
            title = labels[k] if k < len(labels) else f"Kênh {k + 1}"
            if np.count_nonzero(ok) == 0:
                ax.set_title(f"{title} — không có dữ liệu", fontsize=10, color=TEXT_MUTED, fontweight='bold', pad=4)
                stat_lines += [f" K{k + 1}: không có dữ liệu", "─" * 29]
                continue
            t_ok, y_ok = times[ok], y[ok]
            mean_d = float(np.mean(y_ok))
            std_d = float(np.std(y_ok, ddof=1)) if len(y_ok) > 1 else 0.0
            plot_samples(ax, t_ok, y_ok, color, label="Mẫu đo (mỗi vòng quét 1 điểm)",
                         ms=3.0 if len(y_ok) < 400 else 2.2)
            ax.axhline(mean_d, color=NEON_YELLOW, linestyle='--', linewidth=1.0, label="TB toàn bản ghi D̄",
                       zorder=4)
            ax.legend(loc="upper right", fontsize=8.5, facecolor='#090d1c', edgecolor='#2a3b6e',
                      labelcolor=TEXT_MAIN, framealpha=0.85, markerscale=3, ncol=2)
            ax.set_title(f"{title}   TB = {mean_d:.4f} m   σ = {std_d * 1000:.2f} mm",
                         fontsize=10, color=TEXT_MAIN, fontweight='bold', pad=4)
            stat_lines += [
                f" K{k + 1} mẫu hợp lệ: {np.count_nonzero(ok)}/{len(y)}",
                f"   TB  = {mean_d:.4f} m",
                f"   σ   = {std_d * 1000:.2f} mm",
                f"   min/max {np.min(y[ok]):.3f}/{np.max(y[ok]):.3f}",
                "─" * 29,
            ]
        axes[-1].set_xlabel('Thời gian (s)', fontsize=9, color=NEON_CYAN, fontweight='bold')

        ax_table.set_facecolor('#0d1328')
        for spine in ax_table.spines.values():
            spine.set_color(NEON_CYAN)
            spine.set_linewidth(1.2)
        ax_table.set_xticks([])
        ax_table.set_yticks([])
        ax_table.set_title("THỐNG KÊ & DỮ LIỆU ĐO", fontsize=10, color=NEON_YELLOW, fontweight='bold', pad=6)

        max_rows = 10
        step_idx = max(1, len(arr) // max_rows)
        fmt = lambda v: "  —   " if math.isnan(v) else f"{v:.4f}"
        lines = stat_lines + ["  t(s) " + " ".join(f"  K{k + 1}  " for k in active)]
        for idx in list(range(0, len(arr), step_idx))[:max_rows]:
            r = arr[idx]
            lines.append(f"{r[0]:>5.1f} " + " ".join(fmt(r[1 + k]) for k in active))
        if len(arr) > max_rows:
            lines.append(f"... (+{len(arr) - min(len(arr), max_rows)} mẫu trong CSV)")

        ax_table.text(
            0.04, 0.97, "\n".join(lines),
            transform=ax_table.transAxes,
            fontfamily='monospace', fontsize=8, color=NEON_GREEN,
            verticalalignment='top', horizontalalignment='left'
        )

        fig.subplots_adjust(left=0.065, right=0.985, top=0.89, bottom=0.09)
        plt.savefig(output_png_path, facecolor=fig.get_facecolor(), edgecolor='none')
        plt.close(fig)

        self.update_treeview_table(arr.tolist())

    def generate_and_autosave_plot(self):
        data = self.ros_node.data
        if len(data) == 0:
            self.lbl_export_status.config(text="No data received", fg=NEON_RED)
            self.lbl_plot_preview.config(
                image="",
                text="✖ NO /SCAN DATA RECEIVED FROM LIDAR!\n\n1. Run 'sudo chmod 777 /dev/ttyUSB0' in Terminal.\n2. Ensure the USB data cable (not just 5V power) is connected to VMware.",
                fg=NEON_RED
            )
            return

        file_stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        self.latest_temp_csv = os.path.join(self.temp_dir, f"auto_run_{file_stamp}.csv")
        self.latest_temp_plot = os.path.join(self.temp_dir, f"auto_run_{file_stamp}.png")

        with open(self.latest_temp_csv, 'w', newline='') as f:
            writer = csv.writer(f)
            writer.writerow(run_csv_header(self.ros_node.channels))
            writer.writerows(run_csv_rows(data, self.ros_node.channels))

        # Đọc lại từ file để đồ thị và bảng đúng y như dữ liệu đã ghi
        t_arr, d_arr, labels = read_run_csv(self.latest_temp_csv)
        data = np.column_stack([t_arr, d_arr]).tolist()
        self.active_plot_data = data
        self.active_plot_labels = labels
        self.current_displayed_file = self.latest_temp_plot

        self.render_plot_full_panel(self.active_plot_data, self.latest_temp_plot)
        self.display_image_on_gui(self.latest_temp_plot)

        self.lbl_export_status.config(text="Ready to export", fg=NEON_GREEN)
        self.btn_export.config(state=tk.NORMAL)

    def on_analysis_screen_resize(self, event):
        if not self.active_plot_data or not self.current_displayed_file:
            return
        if self.resize_job:
            self.root.after_cancel(self.resize_job)
        self.resize_job = self.root.after(200, self._redraw_active_plot)

    def _redraw_active_plot(self):
        if self.active_plot_data and self.current_displayed_file:
            self.render_plot_full_panel(self.active_plot_data, self.current_displayed_file)
            self.display_image_on_gui(self.current_displayed_file)

    def display_image_on_gui(self, image_path):
        try:
            self.current_photo = tk.PhotoImage(file=image_path)
            self.lbl_plot_preview.config(image=self.current_photo, text="")
            self.current_displayed_file = image_path
        except Exception as e:
            self.lbl_plot_preview.config(text=f"Graph saved at: {image_path}\n(Display error: {e})")

    def export_graph(self):
        if not self.latest_temp_plot or not os.path.exists(self.latest_temp_plot):
            return

        name = simpledialog.askstring(
            "Export Graph",
            "Enter a name for this graph\n(e.g., dark_run1, light_run1, sun_run1):",
            parent=self.root
        )
        if not name or not name.strip():
            return

        safe_name = "".join([c if c.isalnum() or c in (' ', '_', '-') else '_' for c in name.strip()])
        dest_png = os.path.join(self.saved_dir, f"{safe_name}.png")
        dest_csv = os.path.join(self.saved_dir, f"{safe_name}.csv")

        if os.path.exists(dest_png):
            overwrite = messagebox.askyesno(
                "Duplicate Name", f"Graph '{safe_name}' already exists. Do you want to overwrite it?"
            )
            if not overwrite:
                return

        shutil.copy2(self.latest_temp_plot, dest_png)
        if self.latest_temp_csv and os.path.exists(self.latest_temp_csv):
            shutil.copy2(self.latest_temp_csv, dest_csv)

        self.refresh_all_file_lists()
        messagebox.showinfo("Export Successful", f"Saved '{safe_name}.png' and '{safe_name}.csv' to 'Saved Graphs'!")

    def on_select_saved_graph(self, event):
        selection = self.listbox_saved.curselection()
        if not selection:
            return
        raw_sel = self.listbox_saved.get(selection[0])
        filename = raw_sel.replace(' [.png + .csv]', '.png')
        png_path = os.path.join(self.saved_dir, filename)
        csv_path = os.path.join(self.saved_dir, os.path.splitext(filename)[0] + ".csv")

        if os.path.exists(csv_path):
            try:
                t_arr, d_arr, labels = read_run_csv(csv_path)
                if len(t_arr):
                    loaded_data = np.column_stack([t_arr, d_arr]).tolist()
                    self.active_plot_data = loaded_data
                    self.active_plot_labels = labels
                    self.render_plot_full_panel(loaded_data, png_path, labels)
            except Exception as e:
                print(f"[lidar_gui] Cannot load {csv_path}: {e}")

        if os.path.exists(png_path):
            self.display_image_on_gui(png_path)

    def delete_selected_graph(self):
        selection = self.listbox_saved.curselection()
        if not selection:
            messagebox.showwarning("No Selection", "Please select a graph from the list to delete!")
            return
        raw_sel = self.listbox_saved.get(selection[0])
        filename = raw_sel.replace(' [.png + .csv]', '.png')
        if not messagebox.askyesno("Confirm Delete", f"Are you sure you want to delete '{filename}'?"):
            return

        png_path = os.path.join(self.saved_dir, filename)
        csv_path = os.path.join(self.saved_dir, os.path.splitext(filename)[0] + ".csv")
        for p in (png_path, csv_path):
            if os.path.exists(p):
                os.remove(p)

        if self.current_displayed_file == png_path:
            self.lbl_plot_preview.config(image="", text="⚡ GRAPH DELETED ⚡", fg=TEXT_MUTED)
            self.current_photo = None
            self.current_displayed_file = None
            self.active_plot_data = None

        self.refresh_all_file_lists()

    def delete_all_graphs(self):
        if not os.path.exists(self.saved_dir):
            return
        files = [f for f in os.listdir(self.saved_dir) if f.endswith('.png') or f.endswith('.csv')]
        if not files:
            return
        if not messagebox.askyesno("Confirm Delete All", "Permanently delete ALL saved graphs?"):
            return
        for f in files:
            try:
                os.remove(os.path.join(self.saved_dir, f))
            except Exception:
                pass
        self.lbl_plot_preview.config(image="", text="⚡ ALL SAVED GRAPHS DELETED ⚡", fg=TEXT_MUTED)
        self.current_photo = None
        self.current_displayed_file = None
        self.active_plot_data = None
        self.refresh_all_file_lists()


# =====================================================================
# KIỂM THỬ PIPELINE TAB 5 (không cần ROS):  python3 lidar_gui.py --selftest
# =====================================================================
def _check(results, name, ok, detail):
    results.append(bool(ok))
    print(f"  [{'ĐẠT' if ok else 'KHÔNG ĐẠT'}] {name}: {detail}")


def _selftest_parseval(real_csv=None, channel=1):
    """Parseval với FFT thường: Σ P_k·Δf = σ² (ddof = 0) chính xác tới sai số làm tròn."""
    print("=== KIỂM THỬ PARSEVAL (TAB 5C) ===")
    rng = np.random.default_rng(42)
    fs = 8.33
    results = []
    for n in (1000, 1001):
        x = 0.27 * rng.standard_normal(n)
        x -= x.mean()
        q = parseval_terms(x, fs)
        rel = abs(q["a"] - q["d"]) / q["d"]
        _check(results, f"Nhiễu trắng σ=0,27 mm, N={n}", rel < 1e-10,
               f"ΣP·Δf={q['a']:.6f} mm², σ²={q['d']:.6f} mm² (lệch {rel:.1e})")
    t = np.arange(1001) / fs
    x = 0.5 * np.sin(2 * np.pi * 1.0 * t)
    x -= x.mean()
    q = parseval_terms(x, fs)
    rel = abs(q["a"] - q["d"]) / q["d"]
    e = abs(q["a"] - 0.125) / 0.125
    _check(results, "Sin A=0,5 mm @1 Hz", rel < 1e-10 and e < 0.02,
           f"diện tích={q['a']:.5f} mm² ≈ A²/2=0,125 (lệch {e * 100:.2f} %), so với σ² lệch {rel:.1e}")
    if real_csv and os.path.exists(real_csv):
        t, D, _ = read_run_csv(real_csv)
        y = D[:, channel - 1]
        if np.count_nonzero(~np.isnan(y)) >= 16:
            p = fft_prepare_run(os.path.basename(real_csv), t, y)
            q = parseval_terms(p["resid"] * 1000.0, p["fs"])
            rel = abs(q["a"] - q["d"]) / q["d"]
            _check(results, f"Dữ liệu thật {os.path.basename(real_csv)} K{channel} (N={len(p['t'])})", rel < 1e-10,
                   f"ΣP·Δf={q['a']:.5f} mm², σ²={q['d']:.5f} mm² (lệch {rel:.1e})")
    return results


def run_fft_selftest(duration_s=120.0, fs=8.3, seed=1):
    """Một bản ghi giả 120 s: 0,2667 m + nhiễu trắng σ=0,4 mm, jitter 3 %, lượng tử 0,5 mm → 5B–5E."""
    print("=== KIỂM THỬ PIPELINE FFT + BUTTERWORTH (TAB 5) ===")
    rng = np.random.default_rng(seed)
    d0 = REF_DIST_M[0]
    n = int(duration_s * fs)
    # Lidar quay đều (mẫu tại k/fs), chỉ timestamp bị jitter: σ_e = 3 %·Δt/√2 → σ(Δt) = 3 % Δt
    t_true = np.arange(n) / fs
    t = t_true + (0.03 / fs / math.sqrt(2.0)) * rng.standard_normal(n)
    y = np.round((d0 + 0.0004 * rng.standard_normal(n)) / QUANT_STEP_M) * QUANT_STEP_M
    results = []
    res = fft_pipeline([("sim", t, y)], d_exact=d0, order=4, fc=0.3)
    p0 = res["preps"][0]
    print(f"  N = {len(p0['t'])}, Δt TB = {p0['dt_mean'] * 1000:.1f} ms, jitter = {p0['jitter_pct']:.1f} %, "
          f"fs = {res['fs']:.2f} Hz, Δf = fs/N = {res['df']:.4f} Hz")
    _check(results, "Jitter ≈ 3 %", 2.0 < p0["jitter_pct"] < 4.0, f"{p0['jitter_pct']:.2f} %")
    e = abs(res["psd_area_mm2"] - res["var_data_mm2"]) / res["var_data_mm2"] * 100
    _check(results, "Parseval (ngưỡng 1 %)", e < 1.0,
           f"diện tích PSD = {res['psd_area_mm2']:.5f} mm², σ² = {res['var_data_mm2']:.5f} mm² (lệch {e:.1e} %)")
    _check(results, "Gợi ý phổ phẳng → lọc thông thấp", res["suggest"]["flat"], res["suggest"]["texts"][0])
    if not HAVE_SCIPY:
        print("  (Thiếu scipy: bỏ qua phần bộ lọc)")
        return results
    _check(results, "Butterworth giảm σ", res["sigma_after"] < 0.5 * res["sigma_before"],
           f"σ {res['sigma_before'] * 1000:.3f} → {res['sigma_after'] * 1000:.3f} mm (giảm {res['reduction_db']:.1f} dB)")
    _check(results, "Lọc giữ nguyên trung bình (< 0,01 mm)", res["max_mean_shift_mm"] < 0.01,
           f"lệch {res['max_mean_shift_mm']:.5f} mm")
    _check(results, "Bù offset y_o = y_f − (D̄ − d_exact)", abs(res["offset_after"]) < 1e-9,
           f"offset {res['offset_before'] * 1000:+.4f} → {res['offset_after'] * 1000:+.6f} mm")
    db = lambda v: 20 * math.log10(v)
    _check(results, "SNR tăng sau lọc", res["snr_after"] > res["snr_before"],
           f"{res['snr_before']:.1f} ({db(res['snr_before']):.2f} dB) → {res['snr_after']:.1f} "
           f"({db(res['snr_after']):.2f} dB)")
    H = res["H"]
    i_fc = int(np.argmin(np.abs(res["f"] - 0.3)))
    _check(results, "|H|² tại fc ≈ −6 dB (lọc 2 chiều)", abs(20 * np.log10(H[i_fc]) + 6.0) < 0.5,
           f"{20 * np.log10(H[i_fc]):.2f} dB tại {res['f'][i_fc]:.3f} Hz")
    y2 = y + 0.002 * np.sin(2 * np.pi * t_true / duration_s)          # trôi chậm 1 chu kỳ / bản ghi
    res2 = fft_pipeline([("drift", t, np.round(y2 / QUANT_STEP_M) * QUANT_STEP_M)], d_exact=d0)
    _check(results, "Trôi chậm → gợi ý năng lượng tần số thấp", res2["suggest"]["lf_rise_db"] > 6.0,
           res2["suggest"]["texts"][0])
    return results


def run_step2_selftest(duration_s=120.0, fs=8.3, seed=7):
    """CSV giả 120 s, 3 kênh = REF_DIST_M + offset (+0,15/−0,3/+0,5 mm) + nhiễu trắng σ=0,4 mm,
    trôi 0,2 mm/phút ở K2, lượng tử 0,5 mm, jitter 3 % → chạy 2A–2B, 3, 4."""
    import tempfile
    print("=== KIỂM THỬ TAB 2–4 (một bản ghi 120 s) ===")
    rng = np.random.default_rng(seed)
    n = int(duration_s * fs)
    t_true = np.arange(n) / fs
    t = t_true + (0.03 / fs / math.sqrt(2.0)) * rng.standard_normal(n)
    offsets = (0.00015, -0.0003, 0.0005)
    drift = (0.0, 0.2e-3 / 60.0, 0.0)                                     # m/s
    D = np.empty((n, NUM_CHANNELS))
    for k in range(NUM_CHANNELS):
        y = REF_DIST_M[k] + offsets[k] + 0.0004 * rng.standard_normal(n) + drift[k] * (t_true - t_true.mean())
        D[:, k] = np.round(y / QUANT_STEP_M) * QUANT_STEP_M
    tmp = tempfile.mkdtemp(prefix="step2_selftest_")
    path = os.path.join(tmp, "sim_120s.csv")
    chans = [{"enabled": True, "angle": a} for a in DEFAULT_CH_ANGLES]
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(run_csv_header(chans))
        w.writerows(run_csv_rows(np.column_stack([t, D]).tolist(), chans))
    t_r, D_r, _ = read_run_csv(path)
    results = []
    for k in range(NUM_CHANNELS):
        r = step2_analyze(t_r, D_r[:, k], REF_DIST_M[k], 10.0, f"K{k + 1}")
        base = os.path.join(tmp, f"K{k + 1}_sim")
        write_step2_package(base, r, k + 1)
        p = load_step2_package(base + ".npz")                 # đọc lại như Tab 3/4
        st = random_error_stats(p["rand_all"])
        snr = p["mean"] / p["std"]
        print(f"  K{k + 1}: N={r['N']} T={r['duration']:.1f} s fs={r['fs']:.2f} Hz jitter={r['jitter_pct']:.1f} % | "
              f"D̄={r['mean']:.5f} m σ={r['sigma'] * 1000:.3f} mm | σ_x={p['std'] * 1000:.3f} mm "
              f"h={p['h']:.0f} 1/m | SNR={snr:.0f} ({20 * math.log10(snr):.2f} dB) | "
              f"±σ/±2σ/±3σ = {st['within'][0]:.1f}/{st['within'][1]:.1f}/{st['within'][2]:.1f} %")
        _check(results, f"K{k + 1} offset ước lượng", abs(r["offset"] - offsets[k]) < 0.0001,
               f"thật {offsets[k] * 1000:+.3f} mm, ước lượng {r['offset'] * 1000:+.3f} mm ({r['offset_pct']:+.3f} %)")
        _check(results, f"K{k + 1} σ_x ≈ 0,4 mm (nhiễu + lượng tử)", 0.33e-3 < p["std"] < 0.47e-3,
               f"{p['std'] * 1000:.3f} mm")
        _check(results, f"K{k + 1} gói Step 2 đọc lại đúng", p["channel"] == k + 1
               and abs(p["h"] - 1 / (p["std"] * math.sqrt(2))) < 1e-9, f"kênh {p['channel']}, h = {p['h']:.1f}")
    r2 = step2_analyze(t_r, D_r[:, 1], REF_DIST_M[1], 10.0, "K2")
    _check(results, "K2: d_trend hấp thụ trôi → σ_x < σ quanh D̄", r2["sigma_x"] < r2["sigma"],
           f"σ_x = {r2['sigma_x'] * 1000:.3f} mm < σ = {r2['sigma'] * 1000:.3f} mm")
    old = os.path.join(tmp, "K1_old.npz")       # gói cũ có khoá thừa (Allan, độ dốc) vẫn đọc được
    pk = step2_npz_dict(step2_analyze(t_r, D_r[:, 0], REF_DIST_M[0], 10.0, "K1"), 1)
    np.savez(old, **pk, allan_tau=np.arange(3.0), allan_dev=np.ones(3), tau_opt=1.0, slope_mm_per_min=0.1)
    _check(results, "Đọc gói Step 2 cũ có khoá thừa", load_step2_package(old) is not None, "OK")
    shutil.rmtree(tmp, ignore_errors=True)
    return results


def main():
    if rclpy is None:
        print("Không import được rclpy: hãy source /opt/ros/<distro>/setup.bash trước khi chạy GUI.")
        sys.exit(1)
    rclpy.init()
    ros_node = LidarMonitorNode()

    root = tk.Tk()
    app = LidarApp(root, ros_node)

    # Xử lý ROS ngay trong vòng lặp Tk (một luồng duy nhất). Chạy rclpy.spin ở
    # luồng riêng song song với Tk từng gây Segmentation fault khi dựng giao diện.
    executor = rclpy.executors.SingleThreadedExecutor()
    executor.add_node(ros_node)

    def ros_pump():
        if not rclpy.ok():
            return
        for _ in range(20):  # xử lý hết các callback đang chờ, tối đa 20 lần
            try:
                executor.spin_once(timeout_sec=0.0)
            except Exception:
                break
        root.after(10, ros_pump)

    root.after(10, ros_pump)

    def on_closing():
        app._stop_driver()
        ros_node.destroy_node()
        rclpy.shutdown()
        root.destroy()

    root.protocol("WM_DELETE_WINDOW", on_closing)
    root.mainloop()


def run_all_selftests(real_csv=None):
    results = _selftest_parseval(real_csv)
    print()
    results += run_fft_selftest()
    print()
    results += run_step2_selftest()
    print(f"\n=== TỔNG KẾT: {sum(results)}/{len(results)} mục ĐẠT ===")
    return all(results)


if __name__ == '__main__':
    if '--selftest' in sys.argv:
        _real = next((a for a in sys.argv[1:] if a.endswith('.csv')), None)
        sys.exit(0 if run_all_selftests(_real) else 1)
    main()
