"""Lời giải hợp nhất cảm biến và dự đoán trong mô phỏng 2D.

Đơn vị: mét, giây, radian. Mỗi thân hàm trong khối TODO được thay bằng
``NotImplementedError`` khi tạo bản học viên; các hàm vẫn nhập được độc lập.
"""
from __future__ import annotations

import numpy as np

from .world import hungarian_numpy, odom_cov, wrap

__all__ = [
    "ekf_predict", "beacon_update", "nis_statistic", "nees_statistic", "fuse_gyro",
    "interpolate_pose", "estimate_time_offset", "gate_and_associate", "predict_cv",
    "estimate_turn_rate", "predict_ctrv", "predict_static", "prediction_metrics",
    "innovation_whiteness", "cusum", "diagnose", "ci_heading", "retrodict", "cusum_delay",
]


def ekf_predict(x, P, ds, dtheta, cov=None):
    """Dự đoán pose Euler: tịnh tiến theo hướng đầu bước, sau đó quay.

    ``cov`` là hiệp phương sai 2×2 của (Δs, Δθ); mặc định dùng mô hình
    phương sai tăng theo quãng đường và góc quay trong ``world.odom_cov``.
    Trả pose và hiệp phương sai mới, không thay đổi đầu vào.
    """
    # BEGIN TODO 1
    x = np.asarray(x, float)
    P = np.asarray(P, float)
    ds, dtheta = float(ds), float(dtheta)
    Q = odom_cov(ds, dtheta) if cov is None else np.asarray(cov, float)
    c, s = np.cos(x[2]), np.sin(x[2])
    x_new = x + np.array([ds * c, ds * s, dtheta])
    x_new[2] = float(wrap(x_new[2]))
    # Jacobian theo trạng thái (F) và theo nhiễu gia số (G), lấy tại hướng đầu bước.
    F = np.array([[1.0, 0.0, -ds * s], [0.0, 1.0, ds * c], [0.0, 0.0, 1.0]])
    G = np.array([[c, 0.0], [s, 0.0], [0.0, 1.0]])
    P_new = F @ P @ F.T + G @ Q @ G.T
    P_new = 0.5 * (P_new + P_new.T)
    return x_new, P_new
    # END TODO 1


def beacon_update(x, P, z, beacon, R):
    """Cập nhật range–bearing tới beacon, wrap innovation và dùng dạng Joseph.

    Trả ``(x_mới, P_mới, innovation, S)``; không thực hiện gating để NIS
    còn phản ánh cả các innovation lớn. Beacon trùng pose không có bearing.
    """
    # BEGIN TODO 2
    x = np.asarray(x, float)
    P = np.asarray(P, float)
    z = np.asarray(z, float)
    R = np.asarray(R, float)
    beacon = np.asarray(beacon, float)
    dx, dy = beacon[0] - x[0], beacon[1] - x[1]
    q = dx * dx + dy * dy
    if q < 1e-12:
        raise ValueError("Beacon trùng pose: bearing không xác định")
    r = np.sqrt(q)
    z_hat = np.array([r, float(wrap(np.arctan2(dy, dx) - x[2]))])
    nu = z - z_hat
    nu[1] = float(wrap(nu[1]))
    H = np.array([[-dx / r, -dy / r, 0.0], [dy / q, -dx / q, -1.0]])
    S = H @ P @ H.T + R
    S = 0.5 * (S + S.T)
    K = np.linalg.solve(S, H @ P).T
    x_new = x + K @ nu
    x_new[2] = float(wrap(x_new[2]))
    A = np.eye(3) - K @ H
    P_new = A @ P @ A.T + K @ R @ K.T
    P_new = 0.5 * (P_new + P_new.T)
    return x_new, P_new, nu, S
    # END TODO 2


def nis_statistic(nu, S):
    """Tính νᵀS⁻¹ν; bearing của innovation đã được wrap ở bước cập nhật."""
    # BEGIN TODO 2
    nu = np.asarray(nu, float).reshape(-1)
    S = np.asarray(S, float)
    return float(nu @ np.linalg.solve(S, nu))
    # END TODO 2


def nees_statistic(error, P):
    """Tính NEES pose ba chiều sau khi đưa sai số hướng về [−π, π)."""
    # BEGIN TODO 2
    e = np.array(error, float).reshape(-1)
    e[2] = float(wrap(e[2]))
    return float(e @ np.linalg.solve(np.asarray(P, float), e))
    # END TODO 2


def fuse_gyro(odom, gyro, use_gyro=True):
    """Giữ Δs bánh xe, tích phân gyro nội suy trên mỗi khoảng [t−dt, t].

    Tích phân hình thang dùng các mẫu ở trong khoảng và hai đầu nội suy.
    Phương sai được truyền qua trọng số của chính các mẫu gyro độc lập,
    kể cả khi hai đầu dùng chung một mẫu. ``use_gyro=False`` sao chép odometry.
    """
    # BEGIN TODO 3
    def copy_record(o):
        out = dict(o)
        out["cov"] = np.array(o["cov"], float, copy=True)
        return out

    if not use_gyro:
        return [copy_record(o) for o in odom]
    tg = np.asarray(gyro["t"], float)
    rate = np.asarray(gyro["rate"], float)
    var = float(gyro["variance"])
    n = len(tg)

    def at(s):
        """Giá trị nội suy tại s dưới dạng tổ hợp tuyến tính các mẫu gyro."""
        if s <= tg[0]:
            return {0: 1.0}
        if s >= tg[-1]:
            return {n - 1: 1.0}
        i = int(np.searchsorted(tg, s, side="right")) - 1
        alpha = (s - tg[i]) / (tg[i + 1] - tg[i])
        if alpha <= 0.0:
            return {i: 1.0}
        return {i: 1.0 - alpha, i + 1: alpha}

    fused = []
    for o in odom:
        b = float(o["t"])
        a = b - float(o["dt"])
        lo = int(np.searchsorted(tg, a, side="right"))
        hi = int(np.searchsorted(tg, b, side="left"))
        points = [(a, at(a))] + [(float(tg[k]), {k: 1.0}) for k in range(lo, hi)] + [(b, at(b))]
        weights = {}
        for (t0, w0), (t1, w1) in zip(points[:-1], points[1:]):
            half = 0.5 * (t1 - t0)
            for w in (w0, w1):
                for k, c in w.items():
                    weights[k] = weights.get(k, 0.0) + half * c
        idx = np.fromiter(weights.keys(), int)
        coef = np.fromiter(weights.values(), float)
        out = copy_record(o)
        out["dtheta"] = float(coef @ rate[idx])
        # Gộp trọng số theo từng mẫu độc lập trước khi bình phương.
        cov = np.array(o["cov"], float, copy=True)
        cov[0, 1] = cov[1, 0] = 0.0
        cov[1, 1] = var * float(coef @ coef)
        out["cov"] = cov
        fused.append(out)
    return fused
    # END TODO 3


def interpolate_pose(times, poses, t, nearest=False):
    """Nội suy vị trí tuyến tính, hướng theo cung ngắn; kẹp ngoài miền.

    ``nearest=True`` chọn mẫu gần nhất; khi bằng nhau chọn mẫu trước.
    """
    # BEGIN TODO 4
    times = np.asarray(times, float)
    poses = np.asarray(poses, float)
    t = float(t)
    if t <= times[0]:
        return poses[0].copy()
    if t >= times[-1]:
        return poses[-1].copy()
    i = int(np.searchsorted(times, t, side="right")) - 1
    t0, t1 = times[i], times[i + 1]
    if nearest:
        return poses[i].copy() if t - t0 <= t1 - t else poses[i + 1].copy()
    alpha = (t - t0) / (t1 - t0)
    p0, p1 = poses[i], poses[i + 1]
    out = p0 + alpha * (p1 - p0)
    out[2] = float(wrap(p0[2] + alpha * float(wrap(p1[2] - p0[2]))))
    return out
    # END TODO 4


def estimate_time_offset(data, taus=None):
    """Quét τ từ 0 đến 200 ms, trừ τ khỏi timestamp LiDAR và chấm NIS.

    Chỉ dùng odometry, beacon đã biết và số đo trước giây 18 của lượt 60 s,
    trước cửa sổ lỗi giữa lượt chạy và gồm lượt rẽ đầu để nhận dạng offset.
    Mỗi ứng viên chạy lại EKF tại thời điểm scan,
    chọn NIS trung bình nhỏ nhất (không gating). NIS/dof gần 1 dùng để
    kiểm nhất quán; chọn theo khoảng cách tới 1 có thể chọn sai offset khi
    nhiễu hữu hạn làm mọi ứng viên có NIS/dof dưới 1. Khác cách chọn
    «bản đồ sắc nét nhất» của ``time_offset.py`` đếm ô bị chiếm, cách này
    cần beacon và mô hình hiệp phương sai nhưng không cần dựng bản đồ.
    Không đọc ground truth, nhãn lỗi hoặc offset ẩn.
    """
    # BEGIN TODO 4
    taus = np.linspace(0.0, 0.2, 21) if taus is None else np.asarray(taus, float)
    horizon = 18.0
    odom = [o for o in data["odom"] if o["t"] - o["dt"] < horizon]
    beacons = np.asarray(data["beacons"], float)

    def mean_nis(tau):
        scans = []
        for j, scan in enumerate(data["scans"]):
            st = float(scan["t"]) - tau
            if 0.0 <= st < horizon and len(scan["beacon_ids"]):
                scans.append((st, j, scan))
        scans.sort(key=lambda s: (s[0], s[1]))
        x = np.asarray(data["initial_pose"], float).copy()
        P = np.asarray(data["initial_cov"], float).copy()
        total, count, k = 0.0, 0, 0
        for o in odom:
            cursor = o["t"] - o["dt"]
            while k < len(scans) and scans[k][0] <= o["t"] + 1e-10:
                st, _, scan = scans[k]
                fraction = max(0.0, (st - cursor) / o["dt"])
                if fraction:
                    x, P = ekf_predict(x, P, o["ds"] * fraction, o["dtheta"] * fraction,
                                       np.asarray(o["cov"]) * fraction)
                cursor = max(cursor, st)
                for bid, z in zip(scan["beacon_ids"], scan["z"]):
                    x, P, nu, S = beacon_update(x, P, z, beacons[int(bid)], scan["R"])
                    total += nis_statistic(nu, S)
                    count += 1
                k += 1
            fraction = max(0.0, (o["t"] - cursor) / o["dt"])
            if fraction:
                x, P = ekf_predict(x, P, o["ds"] * fraction, o["dtheta"] * fraction,
                                   np.asarray(o["cov"]) * fraction)
        return total / count if count else np.inf

    scores = np.array([mean_nis(float(tau)) for tau in taus])
    return float(taus[int(np.argmin(scores))])
    # END TODO 4


def gate_and_associate(cost, gate=9.21):
    """Ghép track–detection bằng chi bình phương rồi Hungarian.

    ``cost`` là NIS; chỉ giá trị hữu hạn, không âm và ≤ ``gate`` được ghép.
    Dummy riêng cho mỗi hàng giúp tối đa số cặp hợp lệ trước khi giảm chi phí.
    Trả danh sách cặp chỉ số và hai danh sách chưa ghép, kể cả ma trận rỗng.
    """
    # BEGIN TODO 5
    cost = np.asarray(cost, float)
    n, m = cost.shape
    if n == 0 or m == 0:
        return [], list(range(n)), list(range(m))
    with np.errstate(invalid="ignore"):
        valid = np.isfinite(cost) & (cost >= 0) & (cost <= gate)
    if not valid.any():
        return [], list(range(n)), list(range(m))
    # Mỗi cặp hợp lệ được thưởng M lớn hơn tổng mọi chi phí hợp lệ, nên tối đa số
    # cặp trước rồi mới giảm tổng NIS. Mỗi hàng có một cột dummy chi phí 0.
    M = (float(cost[valid].max()) + 1.0) * (min(n, m) + 1)
    forbidden = M
    big = np.full((n, m + n), forbidden)
    big[:, :m] = np.where(valid, cost - M, forbidden)
    big[np.arange(n), m + np.arange(n)] = 0.0
    rows, cols = hungarian_numpy(big)
    pairs = [(int(i), int(j)) for i, j in zip(rows, cols) if j < m and valid[i, j]]
    used_r = {i for i, _ in pairs}
    used_c = {j for _, j in pairs}
    return pairs, [i for i in range(n) if i not in used_r], [j for j in range(m) if j not in used_c]
    # END TODO 5


def predict_cv(x4, times):
    """Dự đoán vị trí với trạng thái [x, y, vx, vy] và horizon tính bằng giây."""
    # BEGIN TODO 6
    x4 = np.asarray(x4, float)
    t = np.asarray(times, float).reshape(-1)
    return x4[:2][None, :] + t[:, None] * x4[2:4][None, :]
    # END TODO 6


def estimate_turn_rate(history):
    """Ước lượng ω bằng hồi quy góc vận tốc đã unwrap của lịch sử track.

    Bỏ các mẫu đứng yên vì hướng của vận tốc gần không không xác định.
    """
    # BEGIN TODO 6
    window = 2.0
    min_speed = 0.1
    if not history:
        return 0.0
    t_last = float(history[-1][0])
    samples = [(float(t), np.asarray(x, float)) for t, x in history if t_last - float(t) <= window + 1e-9]
    t = np.array([s[0] for s in samples])
    v = np.array([s[1][2:4] for s in samples]).reshape(-1, 2)
    moving = np.hypot(v[:, 0], v[:, 1]) > min_speed
    if moving.sum() < 2:
        return 0.0
    t = t[moving]
    angle = np.unwrap(np.arctan2(v[moving, 1], v[moving, 0]))
    tc = t - t.mean()
    denom = float(tc @ tc)
    if denom < 1e-12:
        return 0.0
    return float(tc @ (angle - angle.mean()) / denom)
    # END TODO 6


def predict_ctrv(x4, times, omega=0.0):
    """Dự đoán quay đều; giới hạn ω→0 liên tục với mô hình CV."""
    # BEGIN TODO 6
    x4 = np.asarray(x4, float)
    t = np.asarray(times, float).reshape(-1)
    omega = float(omega)
    if abs(omega) < 1e-12:
        return predict_cv(x4, t)
    a = omega * t
    s_term = np.sin(a) / omega              # → t khi ω → 0
    c_term = 2.0 * np.sin(0.5 * a) ** 2 / omega  # (1 − cos a)/ω, ổn định số
    vx, vy = x4[2], x4[3]
    return np.column_stack((x4[0] + vx * s_term - vy * c_term,
                            x4[1] + vx * c_term + vy * s_term))
    # END TODO 6


def predict_static(x4, times):
    """Baseline giữ nguyên vị trí hiện tại ở mọi horizon."""
    # BEGIN TODO 6
    x4 = np.asarray(x4, float)
    n = len(np.asarray(times, float).reshape(-1))
    return np.tile(x4[:2], (n, 1))
    # END TODO 6


def prediction_metrics(pred, gt, miss_threshold=0.5):
    """Trả ADE, FDE và miss theo sai số cuối quỹ đạo vượt ngưỡng mét.

    Chấp nhận một quỹ đạo N×2 hoặc một lô B×N×2; kết quả lấy trung bình lô.
    """
    # BEGIN TODO 6
    pred = np.asarray(pred, float)
    gt = np.asarray(gt, float)
    err = np.linalg.norm(pred - gt, axis=-1)
    ade = err.mean(axis=-1)
    fde = err[..., -1]
    miss = fde > miss_threshold + 1e-12
    if err.ndim == 1:
        return {"ade": float(ade), "fde": float(fde), "miss": bool(miss)}
    return {"ade": float(np.mean(ade)), "fde": float(np.mean(fde)), "miss": float(np.mean(miss))}
    # END TODO 6


def innovation_whiteness(nu, max_lag=20):
    """Tự tương quan chuẩn hoá sau trừ trung bình, không gồm lag 0.

    Với vector innovation, mỗi kênh được chuẩn hoá riêng rồi lấy trung bình
    tương quan. Dải tham chiếu ±1,96/√N; FAIL khi ít nhất 4/20 lag vượt dải.
    Chuỗi hằng có tương quan bằng 0. Đây là kiểm tra mô phỏng, không là chứng
    minh độc lập thống kê cho dữ liệu đã qua gating.
    """
    # BEGIN TODO 7
    x = np.asarray(nu, float)
    if x.ndim == 1:
        x = x[:, None]
    x = x.reshape(len(x), -1)
    n = len(x)
    lags = int(max_lag)
    acf = np.zeros(lags)
    for ch in range(x.shape[1]):
        c = x[:, ch] - x[:, ch].mean()
        denom = float(c @ c)
        if denom <= 0.0 or not np.isfinite(denom):
            continue
        for k in range(1, lags + 1):
            acf[k - 1] += float(c[:-k] @ c[k:]) / denom if k < n else 0.0
    acf /= x.shape[1]
    band = 1.96 / np.sqrt(max(n, 1))
    outside = int(np.sum(np.abs(acf) > band))
    fraction = outside / max(lags, 1)
    return {"autocorrelation": acf, "band": float(band), "outside": outside,
            "fraction_outside": float(fraction), "fail": bool(fraction >= 0.2), "n": int(n)}
    # END TODO 7


def cusum(scores, nu=0.5, h=4.5):
    """CUSUM một phía g←max(0,g+s−ν); báo động tại mọi mẫu g>h."""
    # BEGIN TODO 7
    s = np.asarray(scores, float).reshape(-1)
    g = np.zeros(len(s))
    acc = 0.0
    for i, value in enumerate(s):
        acc = max(0.0, acc + float(value) - nu)
        g[i] = acc
    alarms = g > h
    first = int(np.argmax(alarms)) if alarms.any() else None
    return {"g": g, "alarms": alarms, "first_alarm": first}
    # END TODO 7


def diagnose(diag, method="cusum", h=4.5, window=20, return_trace=False):
    """Phân loại lỗi từ residual quan sát, không đọc nhãn hoặc ground truth.

    Ước lượng mức nền bằng median/MAD trong 10 giây đầu (tối đa 1/3 lượt).
    NIS cửa sổ dùng NIS beacon hai bậc tự do để báo động, rồi dùng residual
    chuẩn hoá để định vị cảm biến. CUSUM tích luỹ từng kênh residual.
    Onset là thời điểm báo động, không phải thời điểm lỗi thật.
    ``return_trace=True`` thêm các lần chuyển từ không báo sang báo của
    từng kênh, phục vụ đếm sự kiện báo giả thay vì chỉ đếm báo đầu tiên.
    """
    # BEGIN TODO 7
    if method not in ("cusum", "window", "nis"):
        raise ValueError("Phương pháp chẩn đoán phải là 'cusum' hoặc 'window'")
    t = np.asarray(diag["t"], float)
    if len(t) == 0:
        result = {"fault": "none", "onset": None}
        if return_trace:
            result["events"] = []
        return result
    span = float(t[-1] - t[0])
    base = t <= t[0] + min(10.0, span / 3.0)
    block = 10   # residual bánh xe/gyro lấy trên dây cung 1 s = 10 scan

    def standardize(r, length, floor):
        """Chuẩn hoá median/MAD trên baseline, rồi trung bình trượt ``length`` mẫu.

        Trung bình trượt được chuẩn hoá lại bằng MAD của chính nó trên baseline,
        nên tự tương quan do các cửa sổ 1 s chồng lấn được tính vào thang đo.
        """
        r = np.asarray(r, float)
        b = base.copy()
        nonzero = np.flatnonzero(r != 0.0)
        # Bỏ các mẫu khởi động bằng đúng 0 (chưa đủ dây cung) khỏi baseline.
        if len(nonzero) and nonzero[0] > 0 and b[nonzero[0]:].sum() >= 10:
            b[:nonzero[0]] = False
        if not b.any():
            b = np.ones(len(r), bool)
        med = float(np.median(r[b]))
        scale = max(1.4826 * float(np.median(np.abs(r[b] - med))), floor)
        z = (r - med) / scale
        if length <= 1:
            return z
        c = np.cumsum(np.r_[0.0, z])
        idx = np.arange(len(z))
        lo = np.maximum(0, idx - length + 1)
        m = (c[idx + 1] - c[lo]) / (idx + 1 - lo)
        mm = float(np.median(m[b]))
        sm = max(1.4826 * float(np.median(np.abs(m[b] - mm))), 1.0 / np.sqrt(length))
        return (m - mm) / sm

    def accumulate(m, length, nu=0.5):
        """CUSUM một phía; bước chia ``length`` để mỗi khối 1 s đóng góp một đơn vị."""
        g = np.zeros(len(m))
        acc = 0.0
        for i, value in enumerate(m):
            acc = max(0.0, acc + (float(value) - nu) / length)
            g[i] = acc
        return g

    def episodes(alarm):
        starts = np.flatnonzero(alarm & ~np.r_[False, alarm[:-1]])
        out = []
        for s in starts:
            e = s
            while e + 1 < len(alarm) and alarm[e + 1]:
                e += 1
            out.append((int(s), int(e)))
        return out

    m_wheel = standardize(diag["wheel_residual"], block, 1e-3)
    m_gyro = standardize(diag["gyro_residual"], block, 1e-4)
    m_time = standardize(diag["time_residual"], 1, 1e-3)
    nis = np.asarray(diag["nis"], float)
    m_nis = standardize(nis, block, 1e-3)
    # Gyro trôi làm sai hướng tích luỹ giữa các lần cập nhật beacon nên NIS cũng
    # tăng; yêu cầu cả hai bằng chứng loại báo giả do residual gyro tự tương quan.
    channels = [("wheel_slip", m_wheel, block), ("gyro_drift", np.minimum(m_gyro, m_nis), block),
                ("lidar_jump", m_time, 1)]
    stats = {fault: accumulate(m, length) for fault, m, length in channels}

    events = []
    if method == "cusum":
        for fault, g in stats.items():
            for s, e in episodes(g > h):
                events.append({"fault": fault, "onset": float(t[s]),
                               "peak": float(g[s:e + 1].max() / h)})
    else:
        w = max(1, int(window))
        c = np.cumsum(np.r_[0.0, nis])
        idx = np.arange(len(nis))
        lo = np.maximum(0, idx - w + 1)
        windowed = (c[idx + 1] - c[lo]) / (idx + 1 - lo)
        for s, e in episodes(windowed > h):
            # Định vị bằng residual chuẩn hoá tích luỹ tại thời điểm báo động;
            # nếu chưa tích luỹ, dùng trung bình residual trong cửa sổ.
            score = {fault: stats[fault][s] for fault in stats}
            if max(score.values()) <= 0.0:
                ws = max(0, s - w + 1)
                score = {fault: float(np.mean(m[ws:s + 1])) for fault, m, _ in channels}
            fault = max(score, key=lambda k: score[k])
            events.append({"fault": fault, "onset": float(t[s]),
                           "peak": float(windowed[s:e + 1].max() / h)})
    events.sort(key=lambda ev: ev["onset"])
    if events:
        best = max(events, key=lambda ev: ev["peak"])
        result = {"fault": best["fault"], "onset": best["onset"]}
    else:
        result = {"fault": "none", "onset": None}
    if return_trace:
        result["events"] = [{"fault": ev["fault"], "onset": ev["onset"]} for ev in events]
    return result
    # END TODO 7


def ci_heading(theta_a, var_a, theta_b, var_b):
    """Covariance intersection hai heading có tương quan chưa biết.

    Tối thiểu phương sai CI vô hướng chọn nguồn chính xác hơn; khi phương
    sai bằng nhau chọn trọng số 1/2. Nội suy góc theo cung ngắn qua ±π.
    """
    # BEGIN BONUS
    va, vb = float(var_a), float(var_b)
    if va <= 0 or vb <= 0:
        raise ValueError("Phương sai heading phải dương")
    # det(P_CI) = 1/(w/va + (1−w)/vb) tuyến tính phân thức theo w: cực tiểu ở biên.
    w = 1.0 if va < vb else (0.0 if vb < va else 0.5)
    info = w / va + (1.0 - w) / vb
    var = 1.0 / info
    delta = float(wrap(float(theta_b) - float(theta_a)))
    theta = float(wrap(float(theta_a) + var * (1.0 - w) / vb * delta))
    return theta, float(var)
    # END BONUS


def retrodict(x, P, z, H, R, F, Q):
    """Cập nhật số đo trễ của mô hình tuyến tính x_hiện=F x_cũ+w.

    Khôi phục moment cũ từ F,Q; dùng hiệp phương sai chéo F P_cũ Hᵀ
    để cập nhật trực tiếp trạng thái hiện tại. Cần F khả nghịch và P−Q PSD.
    """
    # BEGIN BONUS
    x = np.asarray(x, float)
    P = np.asarray(P, float)
    z = np.asarray(z, float).reshape(-1)
    H = np.atleast_2d(np.asarray(H, float))
    R = np.atleast_2d(np.asarray(R, float))
    F = np.asarray(F, float)
    Q = np.asarray(Q, float)
    x_old = np.linalg.solve(F, x)
    P_old = np.linalg.solve(F, np.linalg.solve(F, P - Q).T).T
    P_old = 0.5 * (P_old + P_old.T)
    S = H @ P_old @ H.T + R
    cross = F @ P_old @ H.T  # Cov(x_hiện, z)
    K = np.linalg.solve(S, cross.T).T
    x_new = x + K @ (z - H @ x_old)
    P_new = P - K @ S @ K.T
    return x_new, 0.5 * (P_new + P_new.T)
    # END BONUS


def cusum_delay(slopes, seed=0):
    """Đo độ trễ CUSUM trên mô phỏng residual chuẩn hoá trôi tuyến tính.

    Lỗi bắt đầu ở 10 s, lấy mẫu 10 Hz trong 120 s; dùng chung nhiễu cho
    các dốc để so sánh công bằng. Không phát hiện trả độ trễ vô cực.
    """
    # BEGIN BONUS
    slopes = np.asarray(slopes, float).reshape(-1)
    onset, rate, duration, nu, h = 10.0, 10.0, 120.0, 0.5, 4.5
    t = np.arange(int(round(duration * rate)) + 1) / rate
    rng = np.random.default_rng(seed)
    noise = rng.normal(size=len(t))
    delays, false_alarms = [], []
    for slope in slopes:
        signal = noise + slope * np.clip(t - onset, 0.0, None)
        alarms = cusum(signal, nu=nu, h=h)["alarms"]
        starts = np.flatnonzero(alarms & ~np.r_[False, alarms[:-1]])
        false_alarms.append(int(np.sum(t[starts] < onset)))
        after = np.flatnonzero(alarms & (t >= onset))
        delays.append(float(t[after[0]] - onset) if len(after) else float("inf"))
    return {"slopes": slopes, "delay": np.asarray(delays), "false_alarms": np.asarray(false_alarms),
            "onset": onset, "rate_hz": rate, "nu": nu, "h": h}
    # END BONUS
