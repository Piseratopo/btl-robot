"""Kiểm tra chương 4 (động học đảo MPX2600). Chạy: py -3 kiem_tra/chuong4/kiem_tra_dao.py   (khoảng nửa phút, 4 tiến trình)
Trong code: mét, radian. Công thức được ĐỌC TỪ chapter4.tex rồi thay số. Nghiệm được thế lại tích ma trận D-H, và tập nghiệm
được so với cách giải thứ hai (đa thức bậc 10 của tan(θ6/2), nhờ a2 = d4). Mã thoát 1 nếu không đạt.
Thông số: như kiem_tra_dk.py ([M] tr.64, [D] tr.2; góc 60 độ đo từ View A)."""
import re
import sys
from pathlib import Path
from multiprocessing import Pool
import numpy as np
sys.stdout.reconfigure(encoding="utf-8")
DEG = np.pi/180
D1, A2, D4, AL = .600, 1.000, 1.000, 60*DEG
D5 = .0987/np.sin(AL); D6 = .180 - D5*np.cos(AL)
DH = list(zip((D1, 0, 0, D4, D5, D6), (0, A2, 0, 0, 0, 0), (np.pi/2, 0, np.pi/2, -AL, AL, 0)))
GOC = Path(__file__).resolve().parents[2]  # thư mục gốc của project
TEX = open(GOC / "báo cáo/chapter/chapter4.tex", encoding="utf-8").read().replace("\r", "")

def dh(t, d, a, al):
    ct, st, ca, sa = np.cos(t), np.sin(t), np.cos(al), np.sin(al)
    return np.array([[ct, -st*ca, st*sa, a*ct], [st, ct*ca, -ct*sa, a*st], [0, sa, ca, d], [0, 0, 0, 1]])
def A(q): return [dh(t, *p) for t, p in zip(q, DH)]
def fk(q): return np.linalg.multi_dot(A(q))
def quay(q): return np.pi - (np.pi - np.asarray(q)) % (2*np.pi)  # về (-pi, pi]
def lech(a, b): return abs((np.asarray(a) - b + np.pi) % (2*np.pi) - np.pi)

# ---- Đọc công thức LaTeX thành biểu thức Python
def khoi(nhan):
    k = TEX.index(r"\label{%s}" % nhan); return TEX[TEX.rfind(r"\begin{equation}", 0, k):k]
TOK = re.compile(r"SQ|AT|(?:cos|sin)\(P[xyz]\)|theta\d|P[xyz]|e\*|[a-zA-Z]_(?:\{\w+\}|[A-Za-z0-9])|\d+|\*\*2|[-+*/(),]|[a-z]")
def py(s):
    s = s.replace("\\\n", " ")
    s = re.sub(r"\\boxed\{((?:[^{}]|\{[^{}]*\})*(?:\{[^{}]*\{[^{}]*\}[^{}]*\})*)\}", r"\1", s)
    s = re.sub(r"\\(big|Big|left|right)(?![a-z])|\\[,;! ]|\\q?quad|\\text\{.*?\}|&|\\ |\s", "", s)
    s = s.replace("\\{", "(").replace("\\}", ")").replace("[", "(").replace("]", ")")
    s = re.sub(r"\\(cos|sin)\\Phi_([xyz])", r"\1(P\2)", s); s = re.sub(r"\\Phi_([xyz])", r"P\1", s); s = re.sub(r"\\theta_(\d)", r"theta\1", s)
    s = s.replace(r"\atantwo", "AT").replace(r"\pm", "e*").replace("^2", "**2").replace(r"\sqrt", "SQ")
    while r"\frac" in s: s = re.sub(r"\\frac\{((?:[^{}]|\{[^{}]*\})*)\}\{((?:[^{}]|\{[^{}]*\})*)\}", r"((\1)/(\2))", s)
    s = re.sub(r"SQ\{([^{}]*)\}", r"SQ(\1)", s).rstrip(".,;"); ra = []; k = 0
    while k < len(s):
        m = TOK.match(s, k)
        if not m: raise ValueError(f"không đọc được '{s[k:k+20]}' trong '{s}'")
        t = re.sub(r"[_{}]", "", m[0]); k = m.end()
        if ra and t[0] not in "-+*/)," and ra[-1] not in ("-", "+", "*", "/", "(", ",", "e*", "SQ", "AT"): ra.append("*")
        ra.append(t)
    return "".join(ra)
def dong(nhan):  # các dòng "vế = vế = ..." của khối, mỗi dòng một danh sách biểu thức
    b = khoi(nhan).split(r"\end{aligned}")[0].split(r"\begin{aligned}")[-1].replace(r"\begin{equation}", "")
    return [[py(x) for x in h.split("=")] for h in re.split(r"\\\\(?:\[\w+\])?|,\s*\\qquad|\\Rightarrow", b) if h.strip()]
def ma_tran(nhan, i=0): return [[o.strip() for o in h.split("&")] for h in re.split(r"\\\\(?:\[\w+\])?", khoi(nhan).split(r"\begin{bmatrix}")[i+1].split(r"\end{bmatrix}")[0]) if h.strip()]
HAM = {"AT": np.arctan2, "SQ": lambda x: np.sqrt(np.maximum(x, 0)), "cos": np.cos, "sin": np.sin}
def ev(x, v): return eval(x, HAM, v)
Z4, TP, P12, X5 = (dong("eq:ik_" + n) for n in ("z4", "P", "p12", "x5"))
S3 = [py(x) for x in khoi("eq:ik_s3").split(r"\Rightarrow")[1].split("=")]; T3 = py(khoi("eq:ik_t3").split("=")[1]); T2 = py(khoi("eq:ik_t2").split("=")[1])
T1 = [py(x) for x in re.findall(r"\\theta_1 &= (\\atantwo\(.*?\))", khoi("eq:ik_t1"))]; Ff = [py(x) for x in khoi("eq:ik_f").split("=")[1:]]
T4 = py(khoi("eq:ik_t4").split("=", 1)[-1]); HE4 = dong("eq:ik_he_t4"); assert len(HE4) == 2
T5 = [[py(x) for x in h.split("=")] for h in re.split(r"\\\\\[4pt\]", khoi("eq:ik_t5").split(r"\begin{aligned}")[1].split(r"\end{aligned}")[0].replace("\\\\\n      &\\quad", "").replace(r"\Rightarrow", ""))]; assert [h[0] for h in T5] == ["c5", "s5", "theta5"]; T5C = T5[2][1]

def giai(T, t6, e, n1=0):  # θ1..θ5 và f theo đúng thứ tự công thức của báo cáo; n1: nghiệm θ1 thứ mấy
    v = {f"{k}{x}": T[i, j] for j, k in enumerate("noa") for i, x in enumerate("xyz")}
    v.update(xE=T[0, 3], yE=T[1, 3], zE=T[2, 3], s6=np.sin(t6), c6=np.cos(t6), d1=D1, a2=A2, d4=D4, d5=D5, d6=D6, e=e)
    for h in Z4 + TP: v[h[0]] = ev(h[1], v)
    v["theta1"] = ev(T1[n1], v); v["c1"], v["s1"] = np.cos(v["theta1"]), np.sin(v["theta1"])
    for h in P12: v[h[0]] = ev(h[1], v)
    v["b"] = ev(S3[1], v); ngoai = abs(v["b"]) > 1 + 1e-12; v["b"] = np.clip(v["b"], -1, 1)
    v["theta3"] = ev(T3, v); v["s3"], v["c3"] = np.sin(v["theta3"]), np.cos(v["theta3"])
    v["theta2"] = ev(T2, v); v["s2"], v["c2"] = np.sin(v["theta2"]), np.cos(v["theta2"]); w = v["theta2"] + v["theta3"]; v["s23"], v["c23"] = np.sin(w), np.cos(w)
    v["f"] = np.where(ngoai, np.nan, ev(Ff[0], v)); v["theta4"] = ev(T4, v); v["s4"], v["c4"] = np.sin(v["theta4"]), np.cos(v["theta4"])
    for h in X5 + T5[:2]: v[h[0]] = ev(h[1], v)
    v["theta5"] = ev(T5C, v); v["theta6"] = t6; return v
def goc(v): return np.array([v[f"theta{i}"] for i in range(1, 7)], float)
def f_(T, e): return lambda x: giai(T, x, e)["f"]

def chia_doi(F, a, b):
    fa = F(a)
    for _ in range(55): m = (a+b)/2; fm = F(m); tr = fa*fm > 0; a = np.where(tr, m, a); fa = np.where(tr, fm, fa); b = np.where(tr, b, m)
    return (a+b)/2
def cuc_tri(F, a, b, s):  # cực tiểu của s*F
    w = (5**.5-1)/2
    for _ in range(60): x, y = b-w*(b-a), a+w*(b-a); tr = s*F(x) < s*F(y); b = np.where(tr, y, b); a = np.where(tr, a, x)
    return (a+b)/2
LUOI = np.linspace(-np.pi, np.pi, 3601) + 1.2345e-4  # lệch để nút không trùng nghiệm tròn độ
DAY = 10**np.arange(-10, -2.5, .2); DAY = np.r_[-DAY, 0, DAY]
def luoi(T):  # thêm nút dày dần quanh biên tầm với |b| = 1: |P - O1|² = C² + r² - 2r(C.n s6 + C.o c6) = (a2 + d4)², như luoi_theta6.m
    C = T[:3, 3] - .180*T[:3, 2] - [0, 0, D1]; r = .0987; x, y = C @ T[:3, 1], C @ T[:3, 0]; R = np.hypot(x, y); k = (C @ C + r*r - (A2+D4)**2)/(2*r); d = np.arctan2(y, x)
    them = [d, d+np.pi] + ([d+np.arccos(k/R), d-np.arccos(k/R)] if abs(k) < R else []); return np.unique(np.r_[LUOI, quay(np.add.outer(them, DAY).ravel())])
def tap_nghiem(T):
    ra = []; LUOI = luoi(T)
    for e in (1, -1):
        F = f_(T, e); f = F(LUOI); i = np.where(f[:-1]*f[1:] < 0)[0]; x = list(chia_doi(F, LUOI[i], LUOI[i+1])) if len(i) else []
        s = np.sign(f); j = np.where((s[1:-1] == s[:-2]) & (s[1:-1] == s[2:]) & (abs(f[1:-1]) <= np.minimum(abs(f[:-2]), abs(f[2:]))) & (abs(f[1:-1]) < 1e-3))[0] + 1
        for k in j:
            m = float(cuc_tri(F, LUOI[k-1], LUOI[k+1], s[k])); fm = float(F(m))*s[k]
            if fm < -1e-12: x += [float(chia_doi(F, LUOI[k-1], m)), float(chia_doi(F, m, LUOI[k+1]))]
            elif fm < 1e-11: x.append(m)
        ra += [goc(giai(T, t, e)) for t in x if abs(F(t)) < 1e-9]
    kq = []
    for q in ra:
        if all(lech(q, r).max() > 1e-6 for r in kq): kq.append(q)
    return kq
def nghiem_da_thuc(T):  # A²·p1²·r² = (1 - r²/4)·[...]² với f = A ± căn; đa thức lượng giác bậc 5 theo θ6
    n, o, a, pE = T[:3, :4].T; M = 32; t = 2*np.pi*np.arange(M)/M
    z = np.sin(AL)*(np.outer(np.sin(t), n) + np.outer(np.cos(t), o)) + np.cos(AL)*a; P = pE - D6*a - D5*z - [0, 0, D1]; r2 = (P**2).sum(1); Pz = (P*z).sum(1)
    c = np.fft.fft((Pz/2 - .5)**2*(r2 - P[:, 2]**2)*r2 - (1 - r2/4)*(r2*z[:, 2] - P[:, 2]*Pz)**2)/M
    return np.roots([c[k] for k in range(5, -6, -1)]), abs(c[6:-5]).max()

UM = lambda L: np.interp(L, np.array([-65, 30, 130])*DEG, np.array([-65, -59, 0])*DEG)
def mot(q):
    T = fk(q); N = tap_nghiem(T); d = dict(fk=0., dx=0., q=9., bac=0., sot=0, so=2*len(N))
    for x in N:
        y = quay([x[0]+np.pi, np.pi-x[1], np.pi-x[2], x[3]+np.pi, x[4], x[5]]); d["fk"] = max(d["fk"], abs(fk(x)-T).max()); d["dx"] = max(d["dx"], abs(fk(y)-T).max())
        d["q"] = min(d["q"], lech(x, q).max(), lech(y, q).max())
    z, d["bac"] = nghiem_da_thuc(T); co = np.exp(1j*np.array([x[5] for x in N]))
    d["thieu"] = len(N) < (abs(abs(z)-1) < 1e-6).sum()
    for w in z[abs(abs(z)-1) < 1e-3]:  # nghiệm (gần) thực của đa thức phải có trong tập, trừ khi |f| không về 0
        if not len(co) or min(abs(co-w)) > 1e-3:
            t = np.angle(w); m = min(np.nan_to_num(abs(f_(T, e)(t + np.linspace(-2e-3, 2e-3, 4001))), nan=9.).min() for e in (1, -1)); d["sot"] += m < 1e-9
    return d

if __name__ == "__main__":
    loi = []
    def kt(ten, dat, ct=""):
        print(f"[{'ĐẠT' if dat else 'KHÔNG ĐẠT'}] {ten}" + (f": {ct}" if ct else ""))
        if not dat: loi.append(ten)
    rng = np.random.default_rng(41); lo = np.array([-150, -40, -65, -720, -720, -720])*DEG; hi = np.array([150, 155, 150, 720, 720, 720])*DEG
    Q = rng.uniform(lo, hi, (4000, 6)); Q = Q[Q[:, 2] >= UM(np.pi/2 - Q[:, 1])][:1000]; assert len(Q) == 1000
    print("1000 tư thế ngẫu nhiên trong giới hạn khớp: từng công thức của chương 4 tại nghiệm đúng")
    s = dict.fromkeys(["vt", "p12", "e", "A4", "A5", "k", "goc", "t1", "rpy", "dao", "trS"], 0.); mx = lambda k, *x: s.update({k: max([s[k]] + [float(np.max(abs(np.asarray(y)))) for y in x])})
    def mt(nhan, i, v, M):  # so các phần tử không phải × của ma trận in ra với M
        return [ev(py(o), v) - M[r, c] for r, h in enumerate(ma_tran(nhan, i)) for c, o in enumerate(h) if r"\times" not in o]
    for q in Q:
        a = A(q); T = fk(q); I = np.linalg.inv; e = 1 if np.cos(q[2]) >= 0 else -1; T4_ = T @ I(a[5]) @ I(a[4]); n1 = int(np.argmin([lech(giai(T, q[5], e, k)["theta1"], q[0]) for k in (0, 1)])); v = giai(T, q[5], e, n1)
        v["s5"], v["c5"] = np.sin(q[4]), np.cos(q[4]); mx("goc", lech(goc(v), q), v["f"])
        mx("vt", [v["z4x"], v["z4y"], v["z4z"]] - T4_[:3, 2], [v["xP"], v["yP"], v["zP"]] - T4_[:3, 3])
        mx("p12", mt("eq:ik_VT_VF1", 0, v, I(a[0]) @ T4_), mt("eq:ik_VT_VF1", 1, v, a[1] @ a[2] @ a[3]), [ev(h[1], v) - ev(h[2], v) for h in P12], v["b"] - v["s3"])
        C = I(a[0] @ a[1] @ a[2]) @ T4_
        mx("A4", mt("eq:ik_A4", 0, v, a[3])); mx("e", [ev(HE4[0][1], v), ev(HE4[1][1], v), v["f"] + .5] - C[:3, 2], [ev(h[0], v) - ev(h[1], v) for h in HE4])
        mx("A5", mt("eq:ik_A5", 0, v, a[4])); mx("k", [v["x5x"], v["x5y"], v["x5z"]] - (T @ I(a[5]))[:3, 0], [ev(T5[0][1], v), ev(T5[1][1], v)] - (I(a[0] @ a[1] @ a[2] @ a[3]) @ T @ I(a[5]))[:2, 0]); mx("trS", [ev(h[0], v) - ev(h[1], v) for h in dong("eq:ik_truc_S")])
        g = {}
        for h in dong("eq:ik_dao_huong"): g[h[0]] = ev(h[1], {**v, **g})
        rx, ry, rz = dh(0, 0, 0, g["Px"]), dh(np.pi/2, 0, 0, 0) @ dh(0, 0, 0, g["Py"]) @ dh(-np.pi/2, 0, 0, 0), dh(g["Pz"], 0, 0, 0); mx("rpy", (rz @ ry @ rx)[:3, :3] - T[:3, :3])
    for k, ten in (("rpy", "phép đảo hướng, thế lại Rot(Z)Rot(Y)Rot(X)"), ("vt", "trục z4 và điểm P"), ("p12", "các ma trận VT, VF tìm θ1; p1, p2, sinθ3"), 
                   ("A4", "ma trận A4"), ("e", "hệ tìm θ4 và f(θ6) = cột 3 của (A1A2A3)⁻¹ 0T4"), ("A5", "ma trận A5"), ("k", "trục x5; cosθ5, sinθ5 = cột 1 của A5"), ("trS", "phương trình (dạng TH5) khi P nằm trên trục S"), ("goc", "θ1..θ5 tính từ θ6 = góc ban đầu, f(θ6) = 0")):
        kt(ten, s[k] < 1e-9, f"{s[k]:.1e}")

    print("\nGiải ngược 1000 tư thế đó, chỉ dùng công thức của báo cáo")
    with Pool(4) as p: R = p.map(mot, list(Q), chunksize=25)
    kt("mọi nghiệm thế lại đúng 0T6", max(r["fk"] for r in R) < 1e-9, f"{max(r['fk'] for r in R):.1e}"); kt("nghiệm suy ra theo nhánh θ1 + 180° thế lại đúng 0T6", max(r["dx"] for r in R) < 1e-9, f"{max(r['dx'] for r in R):.1e}")
    kt("tư thế ban đầu có trong tập nghiệm", max(r["q"] for r in R) < 1e-7, f"{max(r['q'] for r in R):.1e} rad"); kt("phương trình khử căn đúng là đa thức bậc 10 của tan(θ6/2)", max(r["bac"] for r in R) < 1e-12, f"{max(r['bac'] for r in R):.1e}")
    kt("cách giải bằng đa thức không cho thêm nghiệm nào", sum(r["sot"]+r["thieu"] for r in R) == 0, f"{sum(r['sot']+r['thieu'] for r in R)} tư thế sót")
    print("      số nghiệm: số tư thế =", {int(k): int(c) for k, c in zip(*np.unique([r["so"] for r in R], return_counts=True))})

    G = rng.uniform(lo, hi, (400, 6)); G[:, 2] = np.pi/2 + rng.choice([-1, 1], 400)*10**rng.uniform(-3, 0, 400)*DEG; G = np.r_[G[G[:, 2] >= UM(np.pi/2 - G[:, 1])][:200], [np.array([-146.459457, 40.142757, 90.3, 15.541535, 114.797792, 154.66922])*DEG]]
    with Pool(4) as p: R = p.map(mot, list(G), chunksize=10)
    kt(f"{len(G)} tư thế tay gần duỗi thẳng: thế lại, tư thế ban đầu, số nghiệm so với đa thức", max(r["fk"] for r in R) < 1e-9 and max(r["q"] for r in R) < 1e-7 and not sum(r["sot"]+r["thieu"] for r in R), f"{max(r['fk'] for r in R):.1e}; {max(r['q'] for r in R):.1e} rad; {sum(r['sot']+r['thieu'] for r in R)} sót")

    print("\nVí dụ số và chương trình")
    so = lambda x: float(x.replace("{,}", ".").replace("$", "").replace(r"\ ", "").strip())
    X = [so(x) for x in khoi("eq:ik_X_so").split(r"\begin{bmatrix}")[1].split(r"\end")[0].split("&")]; g = np.array(X[3:])*DEG
    T = dh(g[2], 0, 0, 0) @ dh(np.pi/2, 0, 0, 0) @ dh(0, 0, 0, g[1]) @ dh(-np.pi/2, 0, 0, 0) @ dh(0, 0, 0, g[0]); T[:3, 3] = np.array(X[:3])/1000
    kt("0T6 của ví dụ", np.allclose([[so(o) for o in h] for h in ma_tran("eq:ik_T06_so")], T, atol=5.01e-5)); kt("X là tư thế [30 60 45 30 60 45]°", abs(T - fk(np.array([30, 60, 45, 30, 60, 45])*DEG)).max() < 2e-6)
    b = TEX[TEX.index(r"\label{tab:ik_nghiem}"):]; B = [[so(x) for x in h.split("&")[1:7]] + [h.split("&")[7].strip(" \\")] for h in b[:b.index(r"\end{table}")].split("\n") if re.match(r"\s+\d &", h)]
    N = tap_nghiem(T); N = [quay(x) for x in N] + [quay([x[0]+np.pi, np.pi-x[1], np.pi-x[2], x[3]+np.pi, x[4], x[5]]) for x in N]
    kt("bảng nghiệm đủ và đúng", len(B) == len(N) and all(min(lech(np.array(h[:6])*DEG, x).max() for x in N) < .00501*DEG*1.2 for h in B), f"{len(B)} nghiệm")
    dat = lambda q: abs(q[0]) <= 150*DEG+1e-6 and -40*DEG-1e-6 <= q[1] <= 155*DEG+1e-6 and UM(np.pi/2-q[1])-1e-6 <= q[2] <= 150*DEG+1e-6
    kt("cột giới hạn", all((h[6] == "đạt") == dat(min(N, key=lambda x: lech(np.array(h[:6])*DEG, x).max())) for h in B)); kt("số nghiệm trong giới hạn = 5 (Năm)", sum(h[6] == "đạt" for h in B) == 5 and "Năm nghiệm nằm trong giới hạn" in TEX)
    v = giai(T, 45*DEG, 1); vd = khoi("eq:ik_vi_du"); at = [[so(x) for x in m] for m in re.findall(r"\\atantwo\((.*?);\\ (.*?)\) = (.*?)\^", vd)]
    dung = [(v["yP"], v["xP"], v["theta1"]), (v["b"], v["c3"], v["theta3"]), ((A2+D4*v["s3"])*v["p2"]+D4*v["c3"]*v["p1"], (A2+D4*v["s3"])*v["p1"]-D4*v["c3"]*v["p2"], v["theta2"]), (*eval(T4, {**HAM, "AT": lambda a, b: (a, b)}, v), v["theta4"]), (v["s5"], v["c5"], v["theta5"])]
    kt("năm phép tính ATAN2 của ví dụ", len(at) == 5 and all(abs(a[0]-d[0]) < 6e-5 and abs(a[1]-d[1]) < 6e-5 and abs(a[2]-d[2]/DEG) < .0051 for a, d in zip(at, dung)))
    ds = [so(x) for x in re.findall(r"-?\d+\{,\}\d+", vd.split(r"\eqref{eq:ik_t1}")[0])] + [so(x) for x in re.findall(r"(?:p_1|p_2|b) = (-?\d+\{,\}\d+)", vd)]
    kt("z4, P, p1, p2, b của ví dụ", len(ds) == 9 and np.allclose(ds, [v["z4x"], v["z4y"], v["z4z"], v["xP"], v["yP"], v["zP"], v["p1"], v["p2"], v["b"]], atol=6e-5))
    H = [np.array(re.findall(r"\((-?\d+),(-?[\d.]+)\)", x), float) for x in re.findall(r"plot\[smooth\] coordinates \{(.*?)\}", TEX)]
    kt("đồ thị f(θ6)", len(H) == 2 and all(np.allclose(f_(T, e)(h[:, 0]*DEG), h[:, 1], atol=6e-5) for h, e in zip(H, (1, -1))))
    for tep in ("khop_theo_theta6.m", "dong_hoc_nguoc.m"):
        kt(f"{tep} in trong báo cáo = tệp thật", "\n" + open(GOC / "mo_phong/chuong4" / tep, encoding="utf-8").read().replace("\r", "").strip() + "\n\\end{lstlisting}" in TEX)
    kt("kết quả in ra trùng bảng nghiệm", all(re.search(r"\n\s+%d\s+" % (i+1) + r"\s+".join(re.escape(f"{x:.2f}") for x in h[:6]) + r"\s+" + {"đạt": "dat", "ngoài": "ngoai"}[h[6]], TEX) for i, h in enumerate(B)))
    print("\nKẾT QUẢ:", f"{len(loi)} mục KHÔNG ĐẠT: {loi}" if loi else "tất cả đạt")
    sys.exit(bool(loi))
