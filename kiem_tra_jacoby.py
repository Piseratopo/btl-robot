"""Kiểm tra chương 3 (ma trận Jacoby qua J_H, MPX2600). Chạy: py -3 kiem_tra_jacoby.py
Trong code: mét, radian. Công thức được ĐỌC TỪ chapter3.tex (và u, w, A_w... của chương 2 tính lại ở đây) rồi
thay số, so với: (1) J_H từ tích ma trận D-H, (2) đạo hàm số của động học thuận, (3) z x (pE - O). Mã thoát 1 nếu không đạt.
Thông số: như kiem_tra_dk.py ([M] tr.64, [D] tr.2; góc 60 độ đo từ View A)."""
import re
import sys
import numpy as np
sys.stdout.reconfigure(encoding="utf-8")
DEG = np.pi/180
D1, A2, D4, AL = .600, 1.000, 1.000, 60*DEG
D5 = .0987/np.sin(AL); D6 = .180 - D5*np.cos(AL)
DH = list(zip((D1, 0, 0, D4, D5, D6), (0, A2, 0, 0, 0, 0), (np.pi/2, 0, np.pi/2, -AL, AL, 0)))
TEX = open("báo cáo/chapter/chapter3.tex", encoding="utf-8").read().replace("\r", "")
loi = []
def kt(ten, dat, ct=""):
    print(f"[{'ĐẠT' if dat else 'KHÔNG ĐẠT'}] {ten}" + (f": {ct}" if ct else ""))
    if not dat: loi.append(ten)

def dh(t, d, a, al):
    ct, st, ca, sa = np.cos(t), np.sin(t), np.cos(al), np.sin(al)
    return np.array([[ct, -st*ca, st*sa, a*ct], [st, ct*ca, -ct*sa, a*st], [0, sa, ca, d], [0, 0, 0, 1]])
def iT6(q):  # [0T6, 1T6, ..., 5T6]
    T = np.eye(4); ra = []
    for t, p in zip(q[::-1], DH[::-1]): T = dh(t, *p) @ T; ra.append(T)
    return ra[::-1]
def oTi(q):
    T = [np.eye(4)]
    for t, p in zip(q, DH): T.append(T[-1] @ dh(t, *p))
    return T
def cot_JH(T):  # (eq:cot_JH)
    n, o, a, p = T[:3, :4].T
    return np.array([n[1]*p[0]-n[0]*p[1], o[1]*p[0]-o[0]*p[1], a[1]*p[0]-a[0]*p[1], n[2], o[2], a[2]])
def JH_so(q): return np.column_stack([cot_JH(T) for T in iT6(q)])
def J_hinh(q):  # định nghĩa hình học: [z x (pE - O); z]
    T = oTi(q); pE = T[6][:3, 3]
    return np.column_stack([np.r_[np.cross(T[i][:3, 2], pE - T[i][:3, 3]), T[i][:3, 2]] for i in range(6)])
def J_dao_ham(q, h=1e-5):  # sai phân trung tâm vị trí và ma trận quay
    J = np.zeros((6, 6)); R = oTi(q)[6][:3, :3]
    for i in range(6):
        e = np.zeros(6); e[i] = h; Tp, Tm = oTi(q+e)[6], oTi(q-e)[6]
        S = (Tp[:3, :3]-Tm[:3, :3])/(2*h) @ R.T
        J[:, i] = np.r_[(Tp[:3, 3]-Tm[:3, 3])/(2*h), S[2, 1], S[0, 2], S[1, 0]]
    return J

# ---- Đọc công thức LaTeX
TOK = re.compile(r"\\frac\{\\sqrt\{3\}\}\{(\d)\}|\\frac\{(\d)\}\{(\d)\}|r\^\{\(w\)\}_\{(\d\d)\}|([A-Za-z]|\\rho)_(?:\{(\w+)\}|(\w))|(\\rho)|(\d+)|([-+()\[\]])|\{\}\^(\d)([noap])_([xyz])")
def dich(s):
    s = re.sub(r"\\(big|Big|left|right|bigl|bigr)(?![a-z])|\\[,;! ]|\\q?quad|&|\s", "", s).rstrip(".,"); ra = []; k = 0
    while k < len(s):
        m = TOK.match(s, k)
        if not m: raise ValueError(f"không đọc được '{s[k:k+20]}' trong '{s}'")
        g = m.groups(); k = m.end()
        t = f"T{g[10]}{g[11]}{g[12]}" if g[10] else (f"(3**.5/{g[0]})" if g[0] else f"({g[1]}/{g[2]})" if g[1] else f"rw{g[3]}" if g[3] else (g[4].strip('\\')+(g[5] or g[6])) if g[4]
             else "rho" if g[7] else g[8] if g[8] else {"[": "(", "]": ")"}.get(g[9], g[9]))
        if ra and t[0] not in "-+)" and ra[-1] not in ("-", "+", "("): ra.append("*")
        ra.append(t)
    return "".join(ra)
def khoi(nhan):  # từ đầu môi trường equation/align đến \label{nhan}
    k = TEX.index(r"\label{%s}" % nhan); i = max(TEX.rfind(r"\begin{%s}" % e, 0, k) for e in ("equation", "align"))
    return TEX[i:k]
def ma_tran(nhan):  # ma trận cuối cùng trong phương trình
    b = khoi(nhan).split(r"\begin{bmatrix}")[-1].split(r"\end{bmatrix}")[0]
    return [[dich(o) for o in h.split("&")] for h in re.split(r"\\\\(?:\[\w+\])?", b) if h.strip()]
def dinh_nghia(nhan):  # [(tên, [các vế phải nối bằng dấu =])], mỗi ô "tên &= ... = ..."
    b = re.sub(r".*?\\begin\{aligned\}", "", khoi(nhan), flags=re.S).split(r"\end{aligned}")[0]; ra = []
    for o in re.split(r"\\\\(?:\[\w+\])?|&\\(?:quad|enspace)", b):
        if o.strip(): ve = [dich(x) for x in o.split("=")]; ra.append((ve[0], ve[1:]))
    return ra
def dao_ham_rieng(nhan):  # {(p hoặc Phi, x/y/z): các vế phải} của khối "\dH{..}{k} &= ... = ..."
    b = re.sub(r"\\\\(?:\[\w+\])?", "", khoi(nhan).split(r"\end{aligned}")[0])
    m = re.split(r"\\dH\{(p|\\Phi)_([xyz])\}\{\d\}", b)[1:]
    return {(m[i], m[i+1]): [dich(x) for x in m[i+2].split("=")[1:]] for i in range(0, len(m), 3)}
def bien(q):  # ký hiệu đã có ở chương 2
    v = {f"{f}{i+1}": g(q[i]) for i in range(6) for f, g in (("c", np.cos), ("s", np.sin))}
    v.update(c3=np.cos(q[2]), s3=np.sin(q[2]), c23=np.cos(q[1]+q[2]), s23=np.sin(q[1]+q[2]), d1=D1, a2=A2, d4=D4, d5=D5, d6=D6)
    T = oTi(q); E = np.linalg.inv(T[3]) @ T[6]; u = (np.linalg.inv(T[3]) @ T[5])[:3, :3]
    v.update({f"rw{i+1}{j+1}": E[i, j] for i in range(3) for j in range(3)}); v.update(zip(("wx", "wy", "wz"), E[:3, 3]))
    v.update({f"r{i+1}{j+1}": T[6][i, j] for i in range(3) for j in range(3)}); v.update(zip(("xE", "yE", "zE"), T[6][:3, 3]))
    v.update({f"u{j+1}{'xyz'[i]}": u[i, j] for i in range(3) for j in range(3)})
    for i, M in enumerate(iT6(q)): v.update({f"T{i}{c}{h}": M[j, k] for k, c in enumerate("noap") for j, h in enumerate("xyz")})
    v.update({f"v{k}": E[0, k-1]*E[2, 3] - E[2, k-1]*E[0, 3] for k in (1, 2, 3)})
    for a, b in DN: v[a] = eval(b[-1], {}, v)
    return v
DN = dinh_nghia("eq:m_rho") + dinh_nghia("eq:g12") + dinh_nghia("eq:h23") + dinh_nghia("eq:J_phan_tu")
print("Định nghĩa đọc được:", ", ".join(a for a, _ in DN))
MT = {n: ma_tran(n) for n in ["eq:T56_J", "eq:T46", "eq:T36_J", "eq:T26", "eq:T16", "eq:T06_J", "eq:JH_ghep", "eq:J_cuoi"] + [f"eq:JH{k}" for k in range(1, 7)]}
KH = dinh_nghia("eq:rw_J") + dinh_nghia("eq:u_J") + DN  # mọi vế của từng định nghĩa phải bằng nhau
DR = {k: dao_ham_rieng(f"eq:dJH{k}") for k in range(1, 7)}
assert len(dinh_nghia("eq:rw_J")) == 12 and len(dinh_nghia("eq:u_J")) == 9 and all(len(d) == 6 for d in DR.values())
print("Số vế trong các phép tính từng phần tử của J_H (cột 1..6):", [sum(map(len, d.values())) for d in DR.values()])
def tinh(n, v): return np.array([[eval(o, {}, v) for o in h] for h in MT[n]], float)

UM = lambda L: np.interp(L, np.array([-65, 30, 130])*DEG, np.array([-65, -59, 0])*DEG)
rng = np.random.default_rng(31); lo = np.array([-150, -40, -65, -720, -720, -720])*DEG; hi = np.array([150, 155, 150, 720, 720, 720])*DEG
Q = rng.uniform(lo, hi, (4000, 6)); Q = Q[Q[:, 2] >= UM(np.pi/2 - Q[:, 1])][:1000]; assert len(Q) == 1000
s = dict.fromkeys(["T", "JH", "J", "hh", "dh", "det", "ghep", "kh", "dr", "J11", "q1", "q6"], 0.)
for q in Q:
    v = bien(q); T = iT6(q); JH = JH_so(q); R = T[0][:3, :3]; J = np.block([[R, np.zeros((3, 3))], [np.zeros((3, 3)), R]]) @ JH
    for n, i in (("eq:T56_J", 5), ("eq:T46", 4), ("eq:T36_J", 3), ("eq:T26", 2), ("eq:T16", 1), ("eq:T06_J", 0)): s["T"] = max(s["T"], abs(tinh(n, v) - T[i]).max())
    s["JH"] = max(s["JH"], abs(np.column_stack([tinh(f"eq:JH{k}", v).ravel() for k in range(1, 7)]) - JH).max())
    s["ghep"] = max(s["ghep"], abs(tinh("eq:JH_ghep", v) - JH).max())
    s["kh"] = max([s["kh"]] + [abs(eval(x, {}, v) - v[a]) for a, b in KH for x in b])
    s["dr"] = max([s["dr"]] + [abs(eval(x, {}, v) - JH[("p", "\\Phi").index(l)*3 + "xyz".index(h), k-1]) for k, d in DR.items() for (l, h), b in d.items() for x in b])
    mk, r2 = T[1][0, :3], T[1][2, :3]; s["J11"] = max(s["J11"], abs(R[0] @ mk - v["c1"]), abs(R[0] @ r2 - v["s1"]), abs(v["c1"]*v["wy"] - v["s1"]*v["rho"] - J[0, 0]))
    s["J"] = max(s["J"], abs(tinh("eq:J_cuoi", v) - J).max()); s["hh"] = max(s["hh"], abs(J_hinh(q) - J).max()); s["dh"] = max(s["dh"], abs(J_dao_ham(q) - J).max())
    s["det"] = max(s["det"], abs(np.linalg.det(J) - np.linalg.det(JH)))
    a, b = q.copy(), q.copy(); a[0] += 1; b[5] += 1
    s["q1"] = max(s["q1"], abs(JH_so(a) - JH).max()); s["q6"] = max(s["q6"], abs(J_hinh(b) - J).max())
print("\n1000 tư thế ngẫu nhiên trong giới hạn khớp, sai số tuyệt đối lớn nhất (m/rad hoặc không thứ nguyên)")
kt("các ma trận iT6 in trong chương 3 = tích ma trận D-H", s["T"] < 1e-12, f"{s['T']:.1e}")
kt("sáu cột J_H in trong chương 3 = J_H tính từ iT6", s["JH"] < 1e-12, f"{s['JH']:.1e}")
kt("ma trận J_H ghép đầy đủ in trong chương 3", s["ghep"] < 1e-12, f"{s['ghep']:.1e}")
kt("các phần tử của 3T6 và ký hiệu phụ (r, w, u, m, ρ, g, h): mọi vế bằng nhau", s["kh"] < 1e-12, f"{s['kh']:.1e}")
kt("36 đạo hàm riêng ở Bước 2: mọi vế trung gian bằng phần tử của J_H", s["dr"] < 1e-12, f"{s['dr']:.1e}")
kt("ví dụ khai triển J11 ở Bước 3", s["J11"] < 1e-12, f"{s['J11']:.1e}")
kt("J rút gọn in trong chương 3 = diag(0R6, 0R6) J_H", s["J"] < 1e-12, f"{s['J']:.1e}")
kt("J = [z x (pE - O); z]", s["hh"] < 1e-12, f"{s['hh']:.1e}")
kt("J = đạo hàm số của động học thuận (bước 1e-5 rad)", s["dh"] < 1e-8, f"{s['dh']:.1e}")
kt("det J = det J_H", s["det"] < 1e-12, f"{s['det']:.1e}")
kt("J_H không phụ thuộc θ1, J không phụ thuộc θ6", max(s["q1"], s["q6"]) < 1e-12, f"{s['q1']:.1e}; {s['q6']:.1e}")

q0 = np.array([0, 90, 0, 90, 0, 0])*DEG; J0 = J_hinh(q0)
kt("tư thế tham chiếu kỳ dị, hạng 5", abs(np.linalg.det(J0)) < 1e-12 and np.linalg.matrix_rank(J0, 1e-9) == 5)

print("\nCông thức cột (slide 110) và bước 3 (slide 111) áp cho hai ví dụ của bài giảng")
def J_bg(T1, T2, khop2_quay):
    JH = np.column_stack([cot_JH(T1 @ T2), cot_JH(T2) if khop2_quay else np.r_[T2[2, :3], 0, 0, 0]]); R = (T1 @ T2)[:3, :3]
    return np.vstack([R @ JH[:3], R @ JH[3:]])
t1, t2, l1, l2, r = .7, -1.1, .8, .5, .9; S_, C_ = np.sin, np.cos
kt("slide 112 (robot θ-r)", np.allclose(J_bg(dh(t1 + np.pi/2, 0, 0, np.pi/2), dh(0, r, 0, 0), False),
   [[-r*S_(t1), C_(t1)], [r*C_(t1), S_(t1)], [0, 0], [0, 0], [0, 0], [1, 0]], atol=1e-14))
kt("slide 113 (robot Planar)", np.allclose(J_bg(dh(t1, 0, l1, 0), dh(t2, 0, l2, 0), True),
   [[-l1*S_(t1)-l2*S_(t1+t2), -l2*S_(t1+t2)], [l1*C_(t1)+l2*C_(t1+t2), l2*C_(t1+t2)], [0, 0], [0, 0], [0, 0], [1, 1]], atol=1e-14))

print("\nVí dụ số trong chương 3: θ = [30, 60, 45, 30, 60, 45]°")
q = np.array([30, 60, 45, 30, 60, 45])*DEG; JH = JH_so(q); J = J_hinh(q)
def so_in(nhan):
    b = khoi(nhan).split(r"\begin{bmatrix}")[-1].split(r"\end{bmatrix}")[0].replace("{,}", ".")
    return np.array([[float(o) for o in h.split("&")] for h in b.split(r"\\") if h.strip()])
if "--in" in sys.argv:
    for M in (JH, J): print("\n".join(" & ".join(f"{x+0.:.4f}".replace(".", "{,}") if abs(x) > 5e-5 else "0" for x in h) + r" \\" for h in M), "\n")
kt("J_H in trong báo cáo", np.allclose(so_in("eq:JH_so"), JH, atol=5.01e-5)); kt("J in trong báo cáo", np.allclose(so_in("eq:J_so"), J, atol=5.01e-5))
print("\nMục 3.2")
for f in ("ma_tran_jacoby.m", "jacoby_giai_tich.m"):
    kt(f"{f} in trong báo cáo = tệp thật", "\n" + open(f, encoding="utf-8").read().replace("\r", "").strip() + "\n\\end{lstlisting}" in TEX)
dong = lambda M: "\n".join("  " + " ".join(f"{0. if abs(x) < 5e-5 else x:9.4f}" for x in h) for h in M)
kt("ma trận và det J trong đoạn kết quả in ra", all(x in TEX for x in (dong(JH), dong(J), f"det(J) = {np.linalg.det(J):.6f} m^3")))
print("\nKẾT QUẢ:", f"{len(loi)} mục KHÔNG ĐẠT: {loi}" if loi else "tất cả đạt")
sys.exit(bool(loi))
