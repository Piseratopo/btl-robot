"""Kiểm tra phần điều khiển trên slide: 2 trường hợp của mo_phong_dieu_khien.m, 8 trường hợp của so_sanh_dieu_khien.m.
Chạy: py -3 kiem_tra/dieu_khien/kiem_tra_dieu_khien.py   (khoảng 1,5 phút, 7 tiến trình song song)
Tính lại độc lập: động lực học thuận từ Newton-Euler (hàm ne của kiem_tra_dong_luc.py) thay cho Euler-Lagrange, bước tích phân 4 ms thay cho 5 ms.
So với ket_qua_dieu_khien.csv do tệp .m ghi (cột: trường hợp, t, e1..e6 (độ), M1..M6 (N.m)) và với nghiệm giải tích của trường hợp 1.
So sánh hai bộ điều khiển số (ket_qua_so_sanh.csv): cùng chu kỳ lấy mẫu 4 ms với tệp .m, robot tích phân bằng bước 2 ms thay cho 4 ms.
Mã thoát 1 nếu không đạt."""
import contextlib
import io
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
import numpy as np

DAY = Path(__file__).resolve().parent
F = DAY.parent / "chuong6/kiem_tra_dong_luc.py"
g = {"__file__": str(F), "__name__": "ne"}
with contextlib.redirect_stdout(io.TextIOWrapper(io.BytesIO(), encoding="utf-8")):
    exec(F.read_text(encoding="utf-8").split("# ---- 3. Momen")[0], g)  # chỉ lấy tham số khâu và hàm ne
ne, QA, QB, O, W, TAI = g["ne"], g["QA"], g["QB"], np.zeros(6), 20.0, 15


def dat(t):
    s = min(t / 2, 1)
    return QA + (QB - QA) * (3 * s**2 - 2 * s**3), (QB - QA) * 3 * (s - s**2), (QB - QA) * (1.5 - 3 * s) * (t < 2)


def HbG(q, w, m=TAI):
    return np.array([ne(q, O, e, m, 0) for e in np.eye(6)]).T, ne(q, w, O, m), ne(q, O, O, m)


def chay(n, h=0.004):
    k = 0.9 if n == 2 else 1

    def f(t, x):
        (a, v, c), (H, b, _) = dat(t), HbG(x[:6], x[6:])
        E, dE = a - x[:6], v - x[6:]
        M = k * (H @ (c + 2 * W * dE + W**2 * E) + b)
        return np.r_[x[6:], np.linalg.solve(H, M - b)], np.r_[t, np.degrees(E), M]
    x, R = np.r_[QA - np.radians(1.0 if n == 1 else 0.0), O], []
    for i in range(round(3 / h) + 1):
        k1, r = f(i * h, x)
        R.append(r)
        k2 = f((i + .5) * h, x + h / 2 * k1)[0]
        k3 = f((i + .5) * h, x + h / 2 * k2)[0]
        k4 = f((i + 1) * h - 1e-12, x + h * k3)[0]
        x = x + h / 6 * (k1 + 2 * k2 + 2 * k3 + k4)
    return np.array(R)


def chay_so(n, Ts=0.004, con=2):  # bộ điều khiển số: 1-4 trên cơ sở mô hình, 5-8 PID
    k, m, that = ((1, 15, 15), (0.9, 15, 15), (1, 15, 0), (1, 0, 15))[(n - 1) % 4]  # hệ số mô hình, tải đặt, tải thật
    hA, I = k * np.diag(HbG(QA, O, m)[0]), ne(QA, O, O, that)
    x, qt, R, h = np.r_[QA, O], QA, [], Ts / con
    for i in range(round(3 / Ts) + 1):
        a, v, c = dat(i * Ts)
        w, qt = (x[:6] - qt) / Ts, x[:6]
        E, dE = a - qt, v - w
        if n > 4:
            I = I + W**3 * hA * E * Ts
            M = hA * (3 * W**2 * E + 3 * W * dE) + I
        else:
            H, b, _ = HbG(qt, w, m)
            M = k * (H @ (c + 2 * W * dE + W**2 * E) + b)
        R.append(np.r_[i * Ts, np.degrees(E), M])

        def f(x):
            H, b, _ = HbG(x[:6], x[6:], that)
            return np.r_[x[6:], np.linalg.solve(H, M - b)]
        for _ in range(con):
            k1 = f(x)
            k2 = f(x + h / 2 * k1)
            k3 = f(x + h / 2 * k2)
            x = x + h / 6 * (k1 + 2 * k2 + 2 * k3 + f(x + h * k3))
    return np.array(R)


if __name__ == "__main__":
    sys.stdout.reconfigure(encoding="utf-8")
    m = np.loadtxt(DAY / "ket_qua_dieu_khien.csv", delimiter=",")
    loi = 0
    ms = np.loadtxt(DAY / "ket_qua_so_sanh.csv", delimiter=",")
    with ProcessPoolExecutor(7) as ex:
        KS, KQ = ex.map(chay_so, range(1, 9)), ex.map(chay, (1, 2))
        KS, KQ = list(KS), list(KQ)
    for n, R in enumerate(KQ, 1):
        A = m[m[:, 0] == n][:, 1:]
        A20, R20 = A[::4], R[::5]  # hai lưới thời gian trùng nhau mỗi 20 ms
        e, M = np.abs(A20[:, 1:7] - R20[:, 1:7]).max(), np.abs(A20[:, 7:] - R20[:, 7:]).max()
        ok = len(A) == 601 and np.allclose(A20[:, 0], R20[:, 0]) and e < 1e-3 and M < 0.1
        loi += not ok
        print(f"[{'ĐẠT' if ok else 'KHÔNG ĐẠT'}] Trường hợp {n}: lệch lớn nhất góc {e:.1e} độ, momen {M:.1e} N.m")
        print("    |e|max (độ):", np.abs(A[:, 1:7]).max(0).round(3), " |e| tại 3 s:", np.abs(A[-1, 1:7]).round(3), "\n    |M|max (N.m):", np.abs(A[:, 7:]).max(0).round(2))
    A = m[m[:, 0] == 1][:, 1:]
    e = np.abs(A[:, 1:7] - ((1 + W * A[:, 0]) * np.exp(-W * A[:, 0]))[:, None]).max()
    loi += not e < 1e-3
    print(f"[{'ĐẠT' if e < 1e-3 else 'KHÔNG ĐẠT'}] Trường hợp 1 so với e(t) = e0(1 + wt)exp(-wt): {e:.1e} độ")
    for n, R in enumerate(KS, 1):
        A = ms[ms[:, 0] == n][:, 1:]
        e, M = (np.abs(A[:, a:b] - R[:, a:b]).max() if A.shape == R.shape else np.inf for a, b in ((1, 7), (7, 13)))
        ok = e < 1e-3 and M < 0.1
        loi += not ok
        print(f"[{'ĐẠT' if ok else 'KHÔNG ĐẠT'}] So sánh {n} ({'PID' if n > 4 else 'mô hình'}): lệch lớn nhất góc {e:.1e} độ, momen {M:.1e} N.m")
        print("    |e|max (độ):", np.abs(A[:, 1:7]).max(0).round(3), " |e| tại 3 s:", np.abs(A[-1, 1:7]).round(3))
    sys.exit(loi > 0)
