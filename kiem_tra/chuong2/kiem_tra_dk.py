"""Kiểm tra động học thuận Chương 2 (MPX2600). Chạy: py -3 kiem_tra/chuong2/kiem_tra_dk.py
Trong code: mét, radian. Chỉ đổi sang mm, độ khi in. Mã thoát 1 nếu có mục KHÔNG ĐẠT.
Nguồn: [M] = báo cáo/c309fa.pdf (trang PDF), [D] = báo cáo/mpx2600.pdf (trang PDF)."""
import re
import sys
from pathlib import Path
import numpy as np
sys.stdout.reconfigure(encoding="utf-8")
MM, DEG = 1e-3, np.pi / 180
s, c = np.sin, np.cos

# ---- Thông số đầu vào
D1 = 600 * MM            # [M] tr.64 Fig. 5-3
A2 = 1000 * MM           # [M] tr.64 Fig. 5-3
D4 = 1000 * MM           # [M] tr.64 Fig. 5-3 (trục S -> P ở tư thế bản vẽ)
LECH = 98.7 * MM         # [D] tr.2 View A
NGANG = 180 * MM         # [M] tr.64 Fig. 5-3 (P -> mặt bích)
AL = 60 * DEG            # hãng KHÔNG ghi số; đo nét vector [D] tr.2 View A = 60,0° (kiem_tra_ban_ve.py)
D5 = LECH / s(AL)        # suy ra
D6 = NGANG - D5 * c(AL)  # suy ra
AL4, AL5 = -AL, AL
LIM = np.array([[-150, 150], [-65, 130], [-65, 150], [-720, 720], [-720, 720], [-720, 720]]) * DEG  # [M] tr.61 Table 5-1
def Umin(L):  # đo từ nét vẽ [M] tr.64 Fig. 5-3 (kiem_tra_ban_ve.py), KHÔNG phải số hãng công bố
    return np.interp(L, np.array([-65, 30, 130])*DEG, np.array([-65, -59, 0])*DEG)
TH0 = np.array([0, 90, 0, 90, 0, 0]) * DEG  # chapter2.tex, "Ghi chú về tư thế tham chiếu"

GOC = Path(__file__).resolve().parents[2]  # thư mục gốc của project
TEX = open(GOC / "báo cáo/chapter/chapter2.tex", encoding="utf-8").read()

loi = []
def kt(ten, dat, ct=""):
    print(f"[{'ĐẠT' if dat else 'KHÔNG ĐẠT'}] {ten}" + (f": {ct}" if ct else ""))
    if not dat: loi.append(ten)

def dh(th, d, a, al):
    return np.array([[c(th), -s(th)*c(al), s(th)*s(al), a*c(th)], [s(th), c(th)*c(al), -c(th)*s(al), a*s(th)],
                     [0, s(al), c(al), d], [0, 0, 0, 1]])
def chuoi(t):
    T = [np.eye(4)]
    for th, d, a, al in zip(t, (D1, 0, 0, D4, D5, D6), (0, A2, 0, 0, 0, 0), (np.pi/2, 0, np.pi/2, AL4, AL5, 0)):
        T.append(T[-1] @ dh(th, d, a, al))
    return T

def giai_tich(t):
    """Đúng các công thức in trong chapter2.tex: eq. T03, u123, R36_cols, Aw, Bw, Cw, R06_elements, pE, pP."""
    c1, c2, c4, c5, c6 = c(t[[0, 1, 3, 4, 5]]); s1, s2, s4, s5, s6 = s(t[[0, 1, 3, 4, 5]])
    c23, s23 = c(t[1]+t[2]), s(t[1]+t[2]); ca4, sa4, ca5, sa5 = .5, -3**.5/2, .5, 3**.5/2
    u1 = np.array([c4*c5 - s4*s5*ca4, s4*c5 + c4*s5*ca4, s5*sa4])
    u2 = np.array([-c4*s5*ca5 - s4*(c5*ca4*ca5 - sa4*sa5), -s4*s5*ca5 + c4*(c5*ca4*ca5 - sa4*sa5), c5*sa4*ca5 + ca4*sa5])
    u3 = np.array([c4*s5*sa5 + s4*(c5*ca4*sa5 + sa4*ca5), s4*s5*sa5 - c4*(c5*ca4*sa5 + sa4*ca5), -c5*sa4*sa5 + ca4*ca5])
    rw = np.column_stack([c6*u1 + s6*u2, -s6*u1 + c6*u2, u3])
    Aw = 3**.5/2*D5 + 3**.5/4*D6*(1 - c5); Bw = 3**.5/2*D6*s5; Cw = D4 + D5/2 + D6/4*(1 + 3*c5)
    R = np.array([c1*(rw[0]*c23 + rw[2]*s23) + s1*rw[1], s1*(rw[0]*c23 + rw[2]*s23) - c1*rw[1], rw[0]*s23 - rw[2]*c23])
    k = A2*c2 + Cw*s23 + (-s4*Aw + c4*Bw)*c23; n = c4*Aw + s4*Bw
    pE = np.array([c1*k + s1*n, s1*k - c1*n, D1 + A2*s2 - Cw*c23 + (-s4*Aw + c4*Bw)*s23])
    pP = np.array([c1*(A2*c2 + D4*s23), s1*(A2*c2 + D4*s23), D1 + A2*s2 - D4*c23])
    return R, pE, pP

def poe(t):
    """Cách độc lập (tích hàm mũ): chỉ dùng vị trí trục đo trên bản vẽ ở tư thế chuẩn, không dùng bảng D-H."""
    q = t - TH0; P = np.array([D4, 0, D1 + A2]); w4 = np.array([c(AL), 0, -s(AL)])
    truc = [((0, 0, 1), (0, 0, 0)), ((0, -1, 0), (0, 0, D1)), ((0, -1, 0), (0, 0, D1 + A2)), ((1, 0, 0), P), (w4, P),
            ((1, 0, 0), P + np.array([NGANG, 0, -LECH]))]
    T = np.eye(4)
    for (w, p), g in zip(truc, q):
        w, p = np.array(w, float), np.array(p, float); K = np.array([[0, -w[2], w[1]], [w[2], 0, -w[0]], [-w[1], w[0], 0]])
        E = np.eye(4); E[:3, :3] = np.eye(3) + s(g)*K + (1 - c(g))*K@K; E[:3, 3] = (np.eye(3) - E[:3, :3])@p; T = T @ E
    M = np.eye(4); M[:3, :3] = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]]); M[:3, 3] = P + np.array([NGANG, 0, -LECH])
    return T @ M

print(f"d5 = {D5/MM:.3f} mm, d6 = {D6/MM:.3f} mm")
kt("d5, d6 in trong chapter2.tex (113,97; 123,02)", "113{,}97" in TEX and "123{,}02" in TEX and abs(D5/MM-113.97) < .005 and abs(D6/MM-123.02) < .005)

print("\n1) Hướng các trục ở tư thế tham chiếu so với phần mô tả các hệ {0}..{6}")
T = chuoi(TH0); X, Y, Z = np.eye(3); z4 = np.array([c(AL), 0, -s(AL)])
for ten, v, mong in [("z1", T[1][:3, 2], -Y), ("x1", T[1][:3, 0], X), ("x2", T[2][:3, 0], Z), ("z2", T[2][:3, 2], -Y), ("x3", T[3][:3, 0], Z),
                     ("z3", T[3][:3, 2], X), ("x4", T[4][:3, 0], -Y), ("z4", T[4][:3, 2], z4), ("x5", T[5][:3, 0], -Y), ("z5", T[5][:3, 2], X),
                     ("x6", T[6][:3, 0], -Y), ("y6", T[6][:3, 1], -Z), ("z6", T[6][:3, 2], X)]:
    if not np.allclose(v, mong, atol=1e-12): kt(f"trục {ten}", False, f"{v} khác {mong}")
kt("13 trục khớp với mô tả", not [x for x in loi if x.startswith("trục")])

print("\n2) Tư thế gốc so với bản vẽ")
kt("P = (1000; 0; 1600) mm", np.allclose(T[4][:3, 3]/MM, [1000, 0, 1600], atol=1e-6))
kt("mặt bích = (1180; 0; 1600-98,7) mm", np.allclose(T[6][:3, 3]/MM, [1180, 0, 1501.3], atol=1e-6))

print("\n3) Công thức giải tích và tích hàm mũ so với tích ma trận D-H, 1000 tư thế ngẫu nhiên trong giới hạn khớp")
q = np.random.default_rng(2600).uniform(LIM[:, 0], LIM[:, 1], (4000, 6)); q = q[q[:, 2] >= Umin(q[:, 1])][:1000]; assert len(q) == 1000
def q2th(q): return np.array([q[0], np.pi/2 - q[1], q[2], q[3], q[4], q[5]])  # L, U theo Fig. 5-3; R, B, T lấy thẳng θ4..θ6 trong ±720°
e = np.zeros(5)
for qi in q:
    t = q2th(qi); T = chuoi(t); R, pE, pP = giai_tich(t); G = poe(t)
    e = np.maximum(e, [abs(R-T[6][:3, :3]).max(), abs(pE-T[6][:3, 3]).max(), abs(pP-T[4][:3, 3]).max(), abs(G[:3, :3]-T[6][:3, :3]).max(), abs(G[:3, 3]-T[6][:3, 3]).max()])
kt("công thức chương 2 = tích ma trận", e[:3].max() < 1e-12, f"max |ΔR| = {e[0]:.1e}, |ΔpE| = {e[1]/MM:.1e} mm, |ΔpP| = {e[2]/MM:.1e} mm")
kt("tích hàm mũ = tích ma trận", e[3:].max() < 1e-12, f"max |ΔR| = {e[3]:.1e}, |Δp| = {e[4]/MM:.1e} mm")

print("\n4) Bảng kiem_chung_dk: đọc số từ chapter2.tex rồi tính lại (dung sai nửa đơn vị cuối)")
def so(o, cach):  # "$[1\\,180{,}0;\\,0;...]$" -> [1180.0, 0, ...]
    return [float(x) for x in re.search(r"\[(.*?)\]", o)[1].replace("{,}", ".").replace("\\,", "").split(cach)]
hang = [h.split("&") for h in TEX.split(r"\label{tab:kiem_chung_dk}")[1].split(r"\end{tblr}")[0].splitlines() if h.count("&") == 4][1:]
bang = np.array([so(h[1], ",") for h in hang])*DEG
kt("đọc được 7 hàng", len(hang) == 7)
for h, th in zip(hang, bang):
    ten = h[0].strip(); T = chuoi(th); P, E = T[4][:3, 3]/MM, T[6][:3, 3]/MM; L, U = np.pi/2 - th[1], th[2]
    ok = np.allclose(P, so(h[2], ";"), atol=.0501) and np.allclose(E, so(h[3], ";"), atol=.0501) and np.allclose(poe(th), T[6], atol=1e-12)
    gh = LIM[1, 0]-1e-9 <= L <= LIM[1, 1]+1e-9 and Umin(L)-1e-9 <= U <= LIM[2, 1]+1e-9 and abs(th[0]) <= LIM[0, 1]
    kt(ten, ok and gh, f"P = {np.round(P, 1)+0.}, E = {np.round(E, 1)+0.} mm, a = {np.round(T[6][:3, 2], 3)+0.}, trong giới hạn S, L, U: {gh}")
Bw = 3**.5/2*D6*s(bang[:, 4]); Aw = 3**.5/2*D5 + 3**.5/4*D6*(1 - c(bang[:, 4]))
sh = {"s1": s(bang[:, 0]), "c4·Aw": c(bang[:, 3])*Aw, "s4·Bw": s(bang[:, 3])*Bw, "c4·Bw": c(bang[:, 3])*Bw, "s6": s(bang[:, 5])}
kt("mọi số hạng của công thức khác 0 ở ít nhất một hàng", all(abs(v).max() > 1e-3 for v in sh.values()), f"các số hạng chỉ khác 0 ở hàng cuối: {[k for k, v in sh.items() if abs(v[:-1]).max() < 1e-12]}")
gh = TEX.split(r"\label{tab:gioi_han_bien_khop}")[1].split(r"\end{tblr}")[0]
kt("bảng giới hạn: θ2 = 90° - L cho -40° và 155°", "$-40^\\circ$ & $+155^\\circ$" in gh and np.allclose(90 - LIM[1, ::-1]/DEG, [-40, 155]))

print("\n5) Các mốc vùng làm việc điểm P trên Fig. 5-3 (gốc tại trục L, dung sai 1 mm)")
def P_LU(L, U):
    p = chuoi(q2th(np.array([0, L, U, 0, 0, 0])*DEG))[4][:3, 3]/MM; return p[0], p[2] - D1/MM
for ten, L, U, x, z in [("L=-65 U=+90", -65, 90, -1813, 846), ("L=-65 U=+150", -65, 150, -1726, -151), ("L=-65 U=-65", -65, -65, 94, 423),
                        ("L=130 U=0", 130, 0, 124, -1409), ("L=130 U=+40 (sâu nhất)", 130, 40, 767, -1643), ("L=-65 U=+115 (lùi nhất)", -65, 115, -1907, 423)]:
    a, b = P_LU(L, U); kt(ten, abs(a-x) <= 1 and abs(b-z) <= 1, f"tính ({a:.1f}; {b:.1f}), bản vẽ ({x}; {z}) mm")

print("\n6) Góc gập trục T so với trục R")
g = np.array([np.arccos(np.clip(chuoi(np.array([0, 0, 0, 0, b, 0])*DEG)[6][:3, 2] @ chuoi(np.zeros(6))[3][:3, 2], -1, 1))/DEG for b in range(-720, 721)])
kt("góc gập lớn nhất 120°", abs(g.max()-120) < 1e-6, f"{g.max():.3f}° (suy từ mô hình)")

print("\n7) Đổi đơn vị trong bảng pham_vi")
kt("°/s sang rad/s", all(abs(v*DEG-r) <= .00501 for v, r in ((120, 2.09), (125, 2.18), (360, 6.28))))
kt("kgf·m sang N·m", all(abs(k*9.80665-n) <= .05 for k, n in ((9.5, 93.2), (6.0, 58.8), (2.0, 19.6))))

print("\n8) Hình 2.1: chiều mũi tên quay (nửa vòng phía người đọc, -y0) theo quy tắc bàn tay phải")
T = chuoi(TH0); hinh = TEX.split(r"\label{fig:he_toa_do_dh}")[0].splitlines(); dem = 0
for k, d in enumerate(hinh):
    m = re.search(r"\\draw\[rotarrow, shift=\{.*?\}(?:, rotate=(-?\d+))?\].*arc\[start angle=(-?\d+), end angle=(-?\d+), x radius=([\d.]+), y radius=([\d.]+)\]", d)
    if not m: continue
    i = int(re.search(r"\\theta_(\d)", hinh[k+1])[1]); x = float(m[1] or 0)*DEG; g0, g1, a, b = map(float, m.groups()[1:]); dem += 1
    v = np.array([[c(x), -s(x)], [s(x), c(x)]]) @ [a*(c(g1*DEG) - c(g0*DEG)), b*(s(g1*DEG) - s(g0*DEG))]  # gốc -> ngọn trên giấy
    w = np.cross(T[i-1][:3, 2], [0, -1, 0])[[0, 2]]
    kt(f"mũi tên θ{i}", v @ w > .9*np.linalg.norm(v), f"vẽ ({v[0]:+.2f}; {v[1]:+.2f}), phải đi theo ({w[0]:+.2f}; {w[1]:+.2f})")
kt("đủ mũi tên θ1, θ4, θ5, θ6", dem == 4)
td = {k: np.array([float(x), float(y)]) for k, x, y in re.findall(r"\\coordinate \((\w+)\)\s+at \((-?[\d.]+),(-?[\d.]+)\);", "\n".join(hinh))}
goc = [T[i][[0, 2], 3] for i in range(7)]
kt("hình (a) đúng tỉ lệ 3,6 cm/m", all(np.allclose(td[f"O{i}"], 3.6*goc[i], atol=1e-3) for i in (0, 1, 2, 4, 5, 6)))
kt("hình (b) đúng tỉ lệ 29 cm/m", all(np.allclose(td[k], 29*(goc[i] - goc[4]), atol=1e-3) for k, i in (("P", 4), ("B5", 5), ("E6", 6))))
def E_d5(t, d5):
    T = np.eye(4)
    for th, d, a, al in zip(t, (D1, 0, 0, D4, d5, D6), (0, A2, 0, 0, 0, 0), (np.pi/2, 0, np.pi/2, AL4, AL5, 0)): T = T @ dh(th, d, a, al)
    return T[:3, 3]
q0 = np.array([0, 90, 0, 90, 60, 0])*DEG
for k in (3, 4):
    q1 = q0.copy(); q1[k] += 90*DEG; v = np.linalg.norm(E_d5(q1, 0) - E_d5(q0, 0))/MM
    kt(f"E phụ thuộc θ{k+1} cả khi d5 = 0", v > 1, f"θ{k+1} thêm 90° thì E dời {v:.1f} mm")

print("\n9) Mục 2.2: đoạn mã và kết quả in trong báo cáo")
for f in ("thong_so_mpx2600.m", "dong_hoc_thuan.m"):
    kt(f"{f} trong báo cáo giống file thật", open(GOC / "mo_phong/chuong2" / f, encoding="utf-8").read().strip() in TEX.replace("\r", ""))
m = re.search(r"theta \(do\) = (.+)\n", TEX); kq = TEX[m.end():].split(r"\end{lstlisting}")[0]
T = chuoi(np.array([float(x) for x in m[1].split()])*DEG); nums = lambda x: [float(v) for v in re.findall(r"-?\d+\.\d+|-?\d+", x)]
M = np.array([nums(d) for d in kq.split("Ma tran 0T6")[1].splitlines()[1:5]]); G = T[6].copy(); G[:3, 3] /= MM
kt("ma trận 0T6 in ra đúng", np.allclose(M[:, :3], G[:, :3], atol=5.1e-5) and np.allclose(M[:, 3], G[:, 3], atol=5.1e-4))
for ten, v, tol in (("Diem P", T[4][:3, 3]/MM, .051), ("Tam mat bich E", T[6][:3, 3]/MM, .051), ("Huong truc", T[6][:3, 2], 5.1e-5)):
    kt(f"{ten} in ra đúng", np.allclose(nums(re.search(ten + r".*?[:=].*", kq)[0].split(":", 1)[1]), v, atol=tol))

print("\nKẾT QUẢ:", f"{len(loi)} mục KHÔNG ĐẠT: {loi}" if loi else "tất cả đạt")
sys.exit(bool(loi))
