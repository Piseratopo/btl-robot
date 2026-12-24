"""Kiểm tra chương 5 (quỹ đạo đa thức bậc 3, MPX2600). Chạy: py -3 kiem_tra/chuong5/kiem_tra_quy_dao.py
Công thức được ĐỌC TỪ chapter5.tex rồi thay số. Hệ số so với nghiệm số của hệ điều kiện biên dựng riêng ở đây
(giá trị, đạo hàm bậc 1, bậc 2 của đa thức); cực trị so với lấy mẫu dày. Mục 5.2, 5.3: bảng, phương trình, đồ thị, kết quả in ra
so với quỹ đạo tính lại ở đây; đường đi của mặt bích so với tích ma trận D-H. Trong code: mét, radian, giây; ví dụ dùng độ, mm.
Tốc độ cho phép: [M] tr.61 Table 5-1.
Script không chạy tệp .m: Bảng 5.4 và kết quả in ra phải lấy lại bằng cách chạy kiem_tra_quy_dao.m, chuong_trinh_quy_dao.m. Thông số hình học: như kiem_tra_dk.py.
Mã thoát 1 nếu không đạt."""
import re
import sys
from pathlib import Path
import numpy as np
sys.stdout.reconfigure(encoding="utf-8")
GOC = Path(__file__).resolve().parents[2]  # thư mục gốc của project
TEX = open(GOC / "báo cáo/chapter/chapter5.tex", encoding="utf-8").read().replace("\r", "")
loi = []


def kt(ten, dat, ct=""):
    print(f"[{'ĐẠT' if dat else 'KHÔNG ĐẠT'}] {ten}" + (f": {ct}" if ct else ""))
    if not dat:
        loi.append(ten)


# ---- Đọc công thức LaTeX thành biểu thức Python
def khoi(nhan):
    k = TEX.index(r"\label{%s}" % nhan)
    return TEX[TEX.rfind(r"\begin{equation}", 0, k) + len(r"\begin{equation}"):k]


TEN = {r"\dot\theta_0": "w0", r"\dot\theta_f": "wf", r"\Delta\theta_i": "D", r"\Delta\theta": "D", r"\theta_{i0}": "q0",
       r"\theta_0": "q0", r"\theta_f": "qf", r"\theta_v": "qv", r"\dot\theta_{i,cp}": "wm", "t_{f1}": "tf1", "t_{f2}": "tf2", "t_f": "tf"}
TOK = re.compile(r"abs\(D\)|tf[12]?|[qw][0fv]|wm|D|a\d+|\d+(?:\.\d+)?|t|\*\*\d|[-+/()]")


def py(s):
    s = re.sub(r"\\(left|right|quad|qquad|[,; ])(?![a-z])|\\text\{.*?\}|\^\\circ|&", " ", s).replace("{,}", ".").replace(r"\approx", "=")
    for a in sorted(TEN, key=len, reverse=True):
        s = s.replace(a, f" {TEN[a]} ")
    s = re.sub(r"a_(?:\{(\d+)\}|(\d))", lambda m: f" a{m[1] or m[2]} ", s).replace("| D |", "abs(D)").replace("|D|", "abs(D)")
    s = re.sub(r"\s*\^(\d)", r"**\1", s)
    while r"\frac" in s:
        t = re.sub(r"\\frac\{([^{}]*)\}\{([^{}]*)\}", r"((\1)/(\2))", s)
        if t == s:
            raise ValueError(s)
        s = t
    s = re.sub(r"\s", "", s).rstrip(".,;")
    ra, k = [], 0
    while k < len(s):
        m = TOK.match(s, k)
        if not m:
            raise ValueError(f"không đọc được '{s[k:k+20]}' trong '{s}'")
        if ra and m[0][0] not in "-+*/)" and ra[-1] not in ("-", "+", "/", "("):
            ra.append("*")
        ra.append(m[0])
        k = m.end()
    return "".join(ra)


def ptrinh(nhan):  # các phương trình "vế trái = vế phải" của khối, giữ nguyên LaTeX
    b = re.sub(r"\\(begin|end)\{\w+\}|\\left\\\{|\\right\.", "", khoi(nhan)).replace(r"\approx", "=")
    b = re.sub(r",?\s*\\qquad\s*(0 \\leq|i = 1).*?(?=\\\\|$)", "", b, flags=re.M)
    ra = []
    for d in re.split(r"\\\\(?:\[\w+\])?|,\s*\\qquad|,\s*&", b):
        d = re.sub(r"\\text\{[^{}]*\}|\\quad", "", re.sub(r"\\text\{[^{}]*\}\s*\\theta_v\s*\\text\{:\}", "", d)).strip()
        if "=" in d:
            ra.append([x.strip(" &\n") for x in d.split("=")])
    return ra


def ev(x, v):
    return eval(py(x), {"abs": abs}, v)


def giai_he(nhan, an, v):  # giải chính hệ in trong báo cáo: phần dư là hàm bậc nhất của ẩn
    P = ptrinh(nhan)
    du = lambda x: np.array([ev(p[0], {**v, **dict(zip(an, x))}) - ev(p[1], {**v, **dict(zip(an, x))}) for p in P])
    b = du(np.zeros(len(an)))
    return np.linalg.lstsq(np.array([du(x) - b for x in np.eye(len(an))]).T, -b, rcond=None)[0]


rng = np.random.default_rng(51)
N = 1000
G = lambda t: np.array([1, t, t*t, t**3])        # θ
V = lambda t: np.array([0, 1, 2*t, 3*t*t])       # tốc độ
A = lambda t: np.array([0, 0, 2, 6*t])           # gia tốc
O = np.zeros(4)

print(f"{N} bộ số ngẫu nhiên, góc trong ±720°, tốc độ đầu và cuối trong ±360°/s, thời gian 0,2..10 s")
s = dict.fromkeys(["dang", "he", "he2", "hs", "nghi", "vmax", "amax", "6k", "tgd", "tgh", "tghs", "rg"], 0.)
m = re.search(r"có \$a_1 = 0\$, \$a_2 = (.*?)\$, \$a_3 = (.*?)\$", TEX)
RG = [(m[1].replace(r"\Delta\theta/", r"\Delta\theta /"), 2), (m[2], 3)]
mx = lambda k, x: s.__setitem__(k, max(s[k], float(np.max(np.abs(x)))))
don_dieu = True
vuot = 0
for _ in range(N):
    q0, qf, qv = rng.uniform(-4*np.pi, 4*np.pi, 3)
    w0, wf = rng.uniform(-2*np.pi, 2*np.pi, 2)
    tf, tf1, tf2 = rng.uniform(.2, 10, 3)
    t = rng.uniform(0, tf)
    v = dict(q0=q0, qf=qf, qv=qv, w0=w0, wf=wf, tf=tf, tf1=tf1, tf2=tf2, t=t, D=qf - q0)
    # Hai điểm, tốc độ đầu và cuối bất kỳ
    a = np.linalg.solve([G(0), G(tf), V(0), V(tf)], [q0, qf, w0, wf])
    v.update({f"a{k}": a[k] for k in range(4)})
    mx("dang", [ev(p[1], v) - g(t) @ a for p, g in zip(ptrinh("eq:qd_bac3"), (G, V, A))])
    v0 = {k: x for k, x in v.items() if k[0] != "a"}
    mx("he", giai_he("eq:qd_he", ["a0", "a1", "a2", "a3"], v0) - a)
    mx("he2", giai_he("eq:qd_he2", ["a2", "a3"], v0) - a[2:])
    mx("hs", [ev(p[1], v) - ev(p[0], v) for p in ptrinh("eq:qd_he_so")])
    # Dừng ở hai đầu
    b = np.linalg.solve([G(0), G(tf), V(0), V(tf)], [q0, qf, 0, 0])
    x = np.linspace(0, tf, 2001)
    g, w, c = (np.array([h(u) for u in x]) @ b for h in (G, V, A))
    mx("nghi", [ev(p[1], v) - h(t) @ b for p, h in zip(ptrinh("eq:qd_nghi"), (G, V, A))])
    mx("rg", [ev(x, v) - b[k] for x, k in RG])
    mx("6k", ev(ptrinh("eq:qd_6khop")[0][1], v) - G(t) @ b)
    mx("vmax", (ev(ptrinh("eq:qd_vmax")[0][1], v) - abs(w).max())/abs(w).max())
    mx("amax", (ev(ptrinh("eq:qd_amax")[0][1], v) - abs(c).max())/abs(c).max())
    don_dieu &= bool((np.diff(g)*np.sign(qf - q0) > 0).all()) and abs(x[abs(w).argmax()] - tf/2) < 1e-9
    # Điểm trung gian, hai đoạn có thời gian khác nhau
    def giai(t1, t2):
        M = [np.r_[G(0), O], np.r_[G(t1), O], np.r_[O, G(0)], np.r_[O, G(t2)], np.r_[V(0), O], np.r_[O, V(t2)], np.r_[V(t1), -V(0)], np.r_[A(t1), -A(0)]]
        return np.linalg.solve(M, [q0, qv, qv, qf, 0, 0, 0, 0])
    e = giai(tf1, tf2)
    v.update({f"a{i+1}{k}": e[4*i + k] for i in range(2) for k in range(4)})
    mx("tgh", giai_he("eq:qd_tg_he", [f"a{i}{k}" for i in (1, 2) for k in range(4)], v0) - e)
    mx("tgd", [ev(p[1], v) - G(t) @ e[4*i:4*i+4] for i, p in enumerate(ptrinh("eq:qd_tg_dang"))])
    e = giai(tf, tf)
    H = {py(p[0]): ev(p[1], v) for p in ptrinh("eq:qd_tg_he_so")}
    mx("tghs", [H[f"a{i+1}{k}"] - e[4*i + k] for i in range(2) for k in range(4)] if len(H) == 8 else 9)
    d = np.concatenate([np.array([G(u) for u in x]) @ e[4*i:4*i+4] for i in range(2)])
    vuot += min(q0, qf) < qv < max(q0, qf) and (d.max() > max(q0, qf) + 1e-6 or d.min() < min(q0, qf) - 1e-6)
kt("đủ số phương trình đọc được", [len(ptrinh("eq:qd_" + n)) for n in ("bac3", "he", "he2", "he_so", "nghi", "tg_dang", "tg_he", "tg_he_so")] == [3, 4, 2, 4, 3, 2, 8, 8])
for k, ten in (("dang", "θ, tốc độ, gia tốc của đa thức bậc 3"), ("he", "hệ bốn điều kiện biên"), ("he2", "hệ hai ẩn a2, a3"), ("hs", "công thức a0..a3"),
               ("rg", "a2, a3 viết gọn khi dừng ở hai đầu"), ("nghi", "θ, tốc độ, gia tốc khi dừng ở hai đầu"), ("vmax", "tốc độ lớn nhất (sai lệch tương đối)"), ("amax", "gia tốc lớn nhất (sai lệch tương đối)"), ("6k", "công thức cho sáu khớp"),
               ("tgd", "dạng hai đoạn qua điểm trung gian"), ("tgh", "tám điều kiện của điểm trung gian"), ("tghs", "tám hệ số khi hai đoạn bằng thời gian")):
    kt(ten, s[k] < 1e-8, f"{s[k]:.1e}")
kt("dừng ở hai đầu: góc đi một chiều, tốc độ lớn nhất tại tf/2", don_dieu)
kt("qua điểm trung gian: góc có thể vượt ra ngoài khoảng θ0..θf dù θv nằm trong khoảng", vuot > 0, f"{vuot} trường hợp")

b = khoi("eq:qd_tf_min").split(r"\Rightarrow")
wm = np.array([120, 120, 125, 360, 360, 360])*np.pi/180   # [M] tr.61 Table 5-1
sai = 0.
for _ in range(N):
    D = rng.uniform(-4, 4, 6)
    tm = max(ev(b[1].split(r"\max_{i = 1, \dots, 6}")[1], dict(D=d, wm=m)) for d, m in zip(D, wm))
    x = np.linspace(0, tm, 2001)
    sai = max(sai, abs(max((abs(6*d/tm**3*x*(tm - x))/m).max() for d, m in zip(D, wm)) - 1))
kt("thời gian nhỏ nhất: khớp chậm nhất chạy đúng bằng tốc độ cho phép, các khớp khác không vượt", sai < 1e-9, f"{sai:.1e}")
b = b[0].replace(r"\forall i", "").split(r"\leq")
kt("vế trái của điều kiện thời gian = công thức tốc độ lớn nhất", abs(ev(b[0], dict(D=-1.3, tf=.7)) - ev(ptrinh("eq:qd_vmax")[0][1], dict(D=-1.3, tf=.7))) < 1e-15)

print("\nVí dụ 15° → 75° trong 3 s")
a = np.linalg.solve([G(0), G(3), V(0), V(3)], [15, 75, 0, 0])
b = re.sub(r"\^\\circ/\\text\{s\}\^\d|\^\\circ", "", khoi("eq:qd_vi_du_a")).replace(r"\approx", "=")
gt = [[ev(x, {}) for x in m.split("=")] for m in re.findall(r"a_\d\s*&?=\s*([^\\,]*(?:\\frac\{3\}\{3\^2\}|\\frac\{2\}\{3\^3\})?[^\\]*?)(?:\\\\|,\s*\\qquad|,\s*\\\\|\.\s*\\end)", b)]
kt("bốn hệ số", len(gt) == 4 and all(abs(x - y) < 5.01e-3 for g, y in zip(gt, a) for x in g), "; ".join(f"{y:.4f}" for y in a))
kt("ba hàm quỹ đạo", max(abs(ev(p[1], dict(t=t)) - h(t) @ a) for p, h in zip(ptrinh("eq:qd_vi_du"), (G, V, A)) for t in (0, 1)) < 5.01e-3)
x = np.linspace(0, 3, 3001)
w, c = (np.array([h(u) for u in x]) @ a for h in (V, A))
m = re.search(r"Tốc độ lớn nhất là \$(\d+)\^.*? tại \$t = (\S+?)\\ .*?gia tốc lớn nhất là \$(\d+)\^", TEX)
kt("tốc độ, gia tốc lớn nhất trong lời văn", abs(w.max() - float(m[1])) < 1e-9 and abs(x[w.argmax()] - float(m[2].replace("{,}", "."))) < 1e-9 and abs(abs(c).max() - float(m[3])) < 1e-9,
   f"{w.max():.3f} °/s, {abs(c).max():.3f} °/s²")
DIEM = lambda s: np.array(re.findall(r"\((-?[\d.]+),(-?[\d.]+)\)", s), float)
H = [DIEM(d) for d in re.findall(r"plot coordinates \{(.*?)\}", TEX[:TEX.index(r"\label{fig:qd_vi_du}")])]
kt("ba đồ thị", len(H) >= 3 and all(len(d) == 21 and np.allclose([h(t) @ a for t in d[:, 0]], d[:, 1], atol=5.1e-4) for d, h in zip(H, (G, V, A))))
CAU = [r"\Delta\theta = \theta_f - \theta_0", r"\Delta\theta_i = \theta_{if} - \theta_{i0}", r"Nhân phương trình đầu với $3/t_f$ rồi trừ phương trình sau để khử $a_3$", r"Nhân phương trình đầu với $2/t_f$ rồi trừ phương trình sau để khử $a_2$",
       r"được $t = t_f/2$", r"t_f \geq t_{f,\min}", r"kéo dài $2 t_f$", r"quay đến $75^\circ$ trong $3\ \text{s}$", r"0 \leq t \leq t_{f2}", r"\theta(0) = \theta_0, \qquad \theta(t_f) = \theta_f", r"\dot\theta(0) = \dot\theta_0, \qquad \dot\theta(t_f) = \dot\theta_f"]
kt("các biểu thức ngắn trong lời văn 5.1 còn nguyên (đã suy lại bằng tay)", all(c in TEX for c in CAU), "; ".join(c for c in CAU if c not in TEX))

print("\nMục 5.2: thiết kế quỹ đạo từ A đến B")
DO = np.pi/180
so = lambda x: float(re.sub(r"[$ ]|\\[,% ]|\^\\circ", "", x).replace("{,}", "."))
hang = lambda nhan: [[c.strip() for c in d.strip().rstrip("\\ ").split("&")] for d in TEX[TEX.index(r"\label{%s}" % nhan):].split(r"\end{tblr}")[0].split("\n") if re.match(r"\s+\d &", d)]
mang = lambda nhan: [np.array([so(x) for x in m.split("&")]) for m in re.findall(r"\\begin\{bmatrix\}(.*?)\\end\{bmatrix\}", khoi(nhan))]


def dh(t, d, a, al):
    ct, st, ca, sa = np.cos(t), np.sin(t), np.cos(al), np.sin(al)
    return np.array([[ct, -st*ca, st*sa, a*ct], [st, ct*ca, -ct*sa, a*st], [0, sa, ca, d], [0, 0, 0, 1]])


D5 = .0987/np.sin(60*DO)
BANG = [(.6, 0, np.pi/2), (0, 1., 0), (0, 0, np.pi/2), (1., 0, -60*DO), (D5, 0, 60*DO), (.18 - D5*np.cos(60*DO), 0, 0)]


def he(q):  # các hệ {0}..{6}
    T = [np.eye(4)]
    for t, b in zip(q, BANG):
        T.append(T[-1] @ dh(t, *b))
    return T


def tu_X(X):
    x, y, z = X[3:]*DO
    cx, sx, cy, sy, cz, sz = np.cos(x), np.sin(x), np.cos(y), np.sin(y), np.cos(z), np.sin(z)
    T = np.eye(4)
    T[:3, :3] = np.array([[cz, -sz, 0], [sz, cz, 0], [0, 0, 1]]) @ np.array([[cy, 0, sy], [0, 1, 0], [-sy, 0, cy]]) @ np.array([[1, 0, 0], [0, cx, -sx], [0, sx, cx]])
    T[:3, 3] = X[:3]/1000
    return T


XA, XB = mang("eq:qd_XA_XB")
QA, QB = mang("eq:qd_QA_QB")
D = QB - QA
kt("X_A, X_B là động học thuận của Q_A, Q_B", max(abs(tu_X(X) - he(q*DO)[6]).max() for X, q in ((XA, QA), (XB, QB))) < 2e-6)
C4 = open(GOC / "báo cáo/chapter/chapter4.tex", encoding="utf-8").read().replace("\r", "")
N4 = [[so(x) for x in d.split("&")[1:7]] for d in C4[C4.index(r"\label{tab:ik_nghiem}"):].split(r"\end{tblr}")[0].split("\n") if re.match(r"\s+\d &", d) and "ngoài" not in d]
# mỗi góc cổ tay được cộng bội 360° để gần A nhất, như chon_nghiem.m
xa = [np.linalg.norm(np.r_[np.array(n[:3]) - QA[:3], (np.array(n[3:]) - QA[3:] + 180) % 360 - 180]) for n in N4]
kt("Q_B là nghiệm trong giới hạn gần A nhất của bảng nghiệm chương 4", len(N4) == 5 and np.allclose(N4[int(np.argmin(xa))], QB), "khoảng cách (độ): " + ", ".join(f"{x:.1f}" for x in xa))
WCP = wm/DO
ti = 1.5*abs(D)/WCP
TF = 2.
B = np.array([[so(x) for x in h] for h in hang("tab:qd_tf")])
kt("bảng thời gian nhỏ nhất", np.allclose(B[:, 1:5], np.c_[QA, QB, D, WCP]) and np.allclose(B[:, 5], ti, atol=5.01e-4), f"tf,min = {ti.max():.4f} s, khớp {ti.argmax()+1}")
m = re.search(r"t_f = (\S+?)\\ \\text\{s\} > t_\{f,\\min\} = (\S+?)\\ ", khoi("eq:qd_tf_chon"))
g3 = 6*abs(D[2])/ti.max()**2
kt("thời gian chọn, gia tốc khớp 3 ở hai mức thời gian", so(m[1]) == TF and abs(so(m[2]) - ti.max()) < 1e-9 and rf"của khớp 3 theo~\eqref{{eq:qd_amax}} là ${g3:.0f}^\circ" in TEX and abs(6*D[2]/TF**2 - 67.5) < 1e-9 and "của khớp 3 còn $67{,}5^" in TEX, f"{g3:.2f} °/s²")
q6 = np.array([QA, 0*D, 3*D/TF**2, -2*D/TF**3])       # hệ số của sáu khớp, độ và giây
ham = {int(m[0]): m[1] for m in re.findall(r"\\theta_(\d)\(t\) &= (.*?)(?:, &|, \\\\|\.\n)", khoi("eq:qd_sau_ham"))}
kt("phương trình quỹ đạo của sáu khớp", len(ham) == 6 and max(abs(ev(ham[i+1], dict(t=t)) - G(t) @ q6[:, i]) for i in range(6) for t in (0, .7, 2)) < 1e-9)
m = re.search(r"\\dot\\theta_3\(t\) = (.*?)\$ và \$\\ddot\\theta_3\(t\) = (.*?)\$", TEX)
kt("tốc độ, gia tốc của khớp 3", max(abs(ev(m[k+1], dict(t=t)) - h(t) @ q6[:, 2]) for k, h in enumerate((V, A)) for t in (0, .7, 2)) < 1e-9)
x = np.linspace(0, TF, 2001)
w, c = (abs(np.array([h(t) for t in x]) @ q6).max(0) for h in (V, A))
B = hang("tab:qd_toc_do")
kt("bảng tốc độ, gia tốc lớn nhất", len(B) == 6 and all(np.allclose([so(z) for z in h[1:5]], [w[i], WCP[i], 100*w[i]/WCP[i], c[i]], atol=5.01e-3) and (h[5] == "đạt") == (w[i] <= WCP[i]) for i, h in enumerate(B)))
UM = lambda L: np.interp(L, [-65, 30, 130], [-65, -59, 0])
s = lambda t: 3*(t/TF)**2 - 2*(t/TF)**3
qq = QA + np.outer(s(x), D)
kt("góc nằm trong giới hạn dọc quỹ đạo", (abs(qq[:, 0]) <= 150).all() and ((qq[:, 1] >= -40) & (qq[:, 1] <= 155)).all() and ((qq[:, 2] >= UM(90 - qq[:, 1])) & (qq[:, 2] <= 150)).all() and (abs(qq[:, 3:]) <= 720).all(),
   f"θ3 cách cận dưới ít nhất {(qq[:, 2] - UM(90 - qq[:, 1])).min():.1f}°")
kt("U_min tại A và B trong lời văn", r"U_{\min}(0^\circ) = -60{,}9^\circ" in TEX and abs(UM(0) + 60.9) < .05 and r"U_{\min}(30^\circ) = -59^\circ" in TEX and UM(30) == -59)
kt("độ dốc của U_min(L) tăng dần nên là hàm lồi", "từ $6/95$ lên $59/100$" in TEX and abs((UM(30) - UM(-65))/95 - 6/95) < 1e-12 and abs((UM(130) - UM(30))/100 - .59) < 1e-12 and 6/95 < .59)
P = rng.uniform([-65, -65], [130, 150], (60000, 2)); P = P[P[:, 1] >= UM(P[:, 0])]; P = P[:len(P)//2*2].reshape(-1, 2, 2)
u = np.linspace(0, 1, 51)[:, None]
kt("hai đầu trong giới hạn thì cả đoạn thẳng (L; U) trong giới hạn", min((p[0, 1] + u*(p[1, 1] - p[0, 1]) - UM(p[0, 0] + u*(p[1, 0] - p[0, 0]))).min() for p in P) > -1e-9, f"{len(P)} cặp điểm")

print("\nMục 5.3: đồ thị, kết quả in ra")
h1 = TEX[TEX.index(r"\label{fig:qd_vi_du}"):TEX.index(r"\label{fig:qd_sau_khop}")]
O_ = [o for o in h1.split(r"\begin{scope}")[1:]]
ok = len(O_) == 6
for n, o in enumerate(O_):
    k, c = divmod(n, 2)
    day = float(re.search(r"0/(-?\d+), \d+/-?\d+", o.split(r"\foreach \y/\n in")[1])[1])     # nhãn ở mép dưới đồ thị
    nh = [tuple(map(float, z.split("/"))) for z in re.search(r"\\foreach \\y/\\n in \{(.*?)\}", o)[1].split(",")]
    ok &= all(abs(a + day - b) < 1e-9 for a, b in nh)
    d = [DIEM(z) for z in re.findall(r"plot coordinates \{(.*?)\}", o)]
    ok &= len(d) == 3 and all(len(z) == 21 and z[-1, 0] == TF and np.allclose(z[:, 1] + day, [(G, V, A)[k](t) @ q6[:, 3*c + i] for t in z[:, 0]], atol=5.1e-4) for i, z in enumerate(d))
kt("sáu đồ thị góc, tốc độ, gia tốc (18 đường, nhãn trục)", ok)
E = lambda t: 1000*he((QA + s(t)*D)*DO)[6][:3, 3]
az, el = 35*DO, 20*DO
ph = lambda p: np.array([p[0]*np.cos(az) + p[1]*np.sin(az), -p[0]*np.sin(az)*np.sin(el) + p[1]*np.cos(az)*np.sin(el) + p[2]*np.cos(el)])
h2 = TEX[TEX.index(r"\label{fig:qd_sau_khop}"):TEX.index(r"\label{fig:qd_duong_di}")]
d = [DIEM(z) for z in re.findall(r"plot coordinates \{(.*?)\}", h2)]
kt("hình 3D: đường đi của E và hình chiếu trên sàn", len(d) == 2 and np.allclose(d[1], [ph(E(t)) for t in np.linspace(0, TF, 41)], atol=.06) and np.allclose(d[0], [ph(E(t)*[1, 1, 0]) for t in np.linspace(0, TF, 21)], atol=.06))
d = [DIEM(z) for z in re.findall(r"line cap=round\] (.*?);", h2)]
kt("hình 3D: robot ở A và B", len(d) == 2 and all(np.allclose(z, [ph(1000*T[:3, 3]) for T in he(q*DO)], atol=.06) for z, q in zip(d, (QA, QB))))
d = DIEM(re.search(r"\\foreach \\p in (\{\{.*?\}\}) \\fill\[red", h2)[1])
kt("các chấm cách nhau 0,2 s", np.allclose(d, [ph(E(t)) for t in np.arange(0, 2.01, .2)], atol=.06))
doan = lambda kieu: [DIEM(z) for z in re.findall(re.escape(kieu) + r"\] (\(.*?\)) *(?:;|\{)", h2)]
gA, gB = ([ph(E(t)), ph(E(t)*[1, 1, 0])] for t in (0, TF))
luoi = [[(x, 0, 0), (x, 1000, 0)] for x in (0, 500, 1000, 1500)] + [[(0, y, 0), (1500, y, 0)] for y in (0, 500, 1000)]
nhan = {r"$500$": (500, 0, 0), r"$1\,000$": (1000, 0, 0), r"$1\,500$": (1500, 0, 0)}
kt("hình 3D: đoạn AB, đường gióng, lưới", np.allclose(doan("dashed, line width=0.9pt"), [[gA[0], gB[0]]], atol=.06) and np.allclose(doan("densely dashed"), [gA, gB], atol=.06)
   and np.allclose(doan("gray!45, line width=0.4pt"), [[ph(np.array(p, float)) for p in d] for d in luoi], atol=.06))
kt("hình 3D: nhãn A, B, nhãn lưới", all(np.allclose(DIEM(re.search(r"at (\([-\d.,]+\)) \{" + n + r"\}", h2)[1]), [ph(E(t))], atol=.06) for n, t in (("A", 0), ("B", TF)))
   and [(n, tuple(p)) for p, n in re.findall(r"inner sep=1pt\] at \(([-\d.,]+)\) \{(.*?)\}", h2)] == [(n, tuple("%.1f,%.1f" % tuple(ph(np.array(q, float))))) for n, q in [*nhan.items(), ("$500$", (1500, 500, 0)), (r"$1\,000$", (1500, 1000, 0))]])
e = np.array([E(t) for t in np.linspace(0, TF, 20001)])
vE = lambda tf: np.linalg.norm(np.diff(e, axis=0), axis=1).max()/1000/(tf/20000)     # m/s; đổi tf chỉ co giãn thời gian
vp = lambda x, n: f"{x:.{n}f}".replace(".", "{,}")
kt("tốc độ dài của mặt bích với tf = 2 s và tf = tf,min", rf"của $E$ là ${vp(vE(TF), 2)}\ \text{{m/s}}$, đạt" in TEX and rf"tốc độ này là ${vp(vE(ti.max()), 2)}\ \text{{m/s}}$, vượt mức $2{{,}}0\ " in TEX and vE(TF) < 2 < vE(ti.max()), f"{vE(TF):.4f}; {vE(ti.max()):.4f} m/s")
g4 = 6*60/ti.max()**2
CAU = [rf"của khớp 4 và khớp 5 là ${g4:.0f}^\circ/\text{{s}}^2$", r"của khớp 4 và khớp 5 còn $90^\circ/", rf"nên $t_{{f,\min}} = {vp(ti.max(), 2)}\ ", rf"khớp 3 có tỉ lệ cao nhất là ${100*w[2]/WCP[2]:.0f}\%$", rf"đạt tại $t = {TF/2:.0f}\ \text{{s}}$",
       f"Tại B có {['', '', '', 'ba', 'bốn', 'năm', 'sáu'][len(N4)]} nghiệm nằm trong giới hạn", rf"tại A có $\theta_3 = {QA[2]:.0f}^\circ$", rf"tại B có $\theta_3 = {QB[2]:.0f}^\circ$", r"Các chấm trên đường đi cách nhau $0{,}2\ \text{s}$",
       rf"cùng dừng sau ${TF:.0f}\ ", rf"lớn nhất tại $t = {TF/2:.0f}\ ", rf"đổi dấu tại $t = {TF/2:.0f}\ "]
kt("các số trong lời văn 5.2, 5.3", all(c in TEX for c in CAU), "; ".join(c for c in CAU if c not in TEX))
M = {f: open(GOC / "mo_phong/chuong5" / f, encoding="utf-8").read() for f in ("chuong_trinh_quy_dao.m", "rang_buoc_quy_dao.m")}
m = re.search(r"w_cp = \[(.*?)\]\*pi/180", M["rang_buoc_quy_dao.m"], re.S)
C1 = open(GOC / "báo cáo/chapter/chapter1.tex", encoding="utf-8").read().replace("\r", "")
C1 = C1[C1.index(r"\label{tab:pham_vi}"):].split(r"\end{tblr}")[0]
b15 = [int(re.search(r"\$(\d+)\^\\circ/\\text\{s\}\$", l)[1]) for l in C1.split("\n") if re.match(r"\s+[SLURBT] &", l)]
kt("tốc độ cho phép: tệp .m = Bảng 1.5 = [M] tr.61", [int(x) for x in re.findall(r"\d+", m[1])] == b15 == [120, 120, 125, 360, 360, 360] == list(np.round(WCP, 9)), str(b15))
CT = M["chuong_trinh_quy_dao.m"]
n = int(re.search(r"linspace\(0, tf, (\d+)\)", CT)[1])
kt("chương trình: số thời điểm, đổi đơn vị", f"tại {n} thời điểm" in TEX and "E(k, :) = 1000*T(1:3, 4)" in CT and "X(1:3).'/1000" in CT and "X(4:6)*pi/180" in CT and "r2d = 180/pi" in CT and "max(v) > 2.0" in CT and "norm(J(1:3, :)*dq(k, :).')" in CT)
ten = re.findall(r"rotate=90, font=\\small\] at \([^)]*\) \{(.*?)\};", h1), re.findall(r"right, black, font=\\small\] \{\$\\theta_(\d)", h1), re.findall(r"yshift=-4mm\] at \(1,0\) \{(.*?)\}", h1)
kt("tên trục và chú giải của sáu đồ thị", ten == ([x for x in ("Góc (độ)", "Tốc độ (độ/s)", "Gia tốc (độ/s$^2$)") for _ in "12"], list("123456"), ["$t$ (s)"]*2), str(ten) if len(ten[1]) != 6 else "")
dai, thang = np.linalg.norm(np.diff(e, axis=0), axis=1).sum(), np.linalg.norm(e[-1] - e[0])
kt("quãng đường và khoảng cách thẳng", all(f"${f'{z:.1f}'.replace('.', '{,}')}\\ \\text{{mm}}$" in TEX for z in (dai, thang)) and f"Quang duong cua E: {dai:.1f} mm, khoang cach thang AB: {thang:.1f} mm, toc do lon nhat cua E: {vE(TF):.2f} m/s" in TEX, f"{dai:.2f} mm, {thang:.2f} mm")
kq = TEX[TEX.index("label={lst:ket_qua_qd}"):].split(r"\end{lstlisting}")[0]
b = [[float(z) for z in re.findall(r"-?\d+\.\d+|-?\d+(?![\d.])", l)] for l in kq.split("\n")[1:]]
b1 = [l for l in b if len(l) == 5 and l[0] in range(1, 7)]; b2 = [l for l in b if len(l) == 8]; b3 = [l for l in b if len(l) == 10]
kt("kết quả in ra: góc, thời gian nhỏ nhất", len(b1) == 6 and np.allclose(b1, np.c_[range(1, 7), QA, QB, D, ti], atol=5.1e-3) and np.allclose([l[4] for l in b1], ti, atol=5.1e-4))
kt("kết quả in ra: hệ số, tốc độ, gia tốc", len(b2) == 6 and np.allclose(b2, np.c_[range(1, 7), q6[0], q6[2], q6[3], w, WCP, 100*w/WCP, 6*abs(D)/TF**2], atol=5.1e-3))
kt("kết quả in ra: góc khớp và vị trí mặt bích theo thời gian", len(b3) == 6 and all(np.allclose(l[1:7], QA + s(l[0])*D, atol=5.1e-3) and np.allclose(l[7:], E(l[0]), atol=.051) for l in b3))
for f in ("quy_dao_bac3.m", "rang_buoc_quy_dao.m"):
    kt(f"{f} in trong báo cáo = tệp thật", "\n" + open(GOC / "mo_phong/chuong5" / f, encoding="utf-8").read().replace("\r", "").strip() + "\n\\end{lstlisting}" in TEX)
print("\nKẾT QUẢ:", f"{len(loi)} mục KHÔNG ĐẠT: {loi}" if loi else "tất cả đạt")
sys.exit(bool(loi))
