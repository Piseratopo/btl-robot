"""Kiểm tra chương 6 (động lực học MPX2600). Chạy: py -3 kiem_tra/chuong6/kiem_tra_dong_luc.py
Số liệu KR 20 R3100 tính lại từ tệp xacro của KUKA (kr20_r3100_macro.xacro, bản b2feb9d). Động lực học tính lại ở đây bằng
Newton-Euler đệ quy (báo cáo dùng Euler-Lagrange), dùng ma trận D-H dựng riêng. So với bảng, ma trận, đồ thị, kết quả in ra
trong chapter6.tex và với tệp mpx2600.urdf. Trong code: mét, radian, kg.
Nguồn: 485 kg - [M] tr.61 Table 5-1; kích thước, bảng D-H - như kiem_tra_dk.py.
Script không chạy tệp .m (chỉ đọc số liệu và so các dòng tính chính): kết quả in ra, hai sai số ở mục 6.3.3 phải lấy lại bằng cách chạy chuong_trinh_dong_luc.m, kiem_tra_dong_luc.m.
Mô hình Simscape KHÔNG được kiểm tra ở đây (cần MATLAB, chạy mo_hinh_simscape.m).
Mã thoát 1 nếu không đạt."""
import re
import sys
import xml.etree.ElementTree as ET
from pathlib import Path
import numpy as np
sys.stdout.reconfigure(encoding="utf-8")
GOC = Path(__file__).resolve().parents[2]
doc = lambda f: open(GOC / f, encoding="utf-8").read().replace("\r", "")
TEX, MP = doc("báo cáo/chapter/chapter6.tex"), "mo_phong/chuong6/"
loi = []


def kt(ten, dat, ct=""):
    print(f"[{'ĐẠT' if dat else 'KHÔNG ĐẠT'}] {ten}" + (f": {ct}" if ct else ""))
    if not dat:
        loi.append(ten)


def so(s):
    s = re.sub(r"\\,|\$|\\text\{.*?\}|\s", "", s).replace("{,}", ".")
    m = re.fullmatch(r"(-?[\d.]+)(?:\\cdot10\^\{(-?\d+)\})?", s)
    return float(m[1]) * 10.0 ** int(m[2] or 0)


def khop(in_ra, dung):  # số in ra có đúng là số đúng làm tròn không
    p = re.sub(r"\\,|\$|\s", "", in_ra).replace("{,}", ".")
    if p == "0":
        return abs(dung) < 0.005
    n = len(p.split(".")[1]) if "." in p else 0
    return abs(float(p) - dung) <= 0.5 * 10.0 ** -n * (1 + 1e-6) + 1e-12


def bang(nhan):  # các hàng dữ liệu của bảng tblr
    k = TEX.index(r"\label{%s}" % nhan)
    return [[o.strip() for o in h.split("&")] for h in re.findall(r"^\s*(\d & .*?) \\\\$", TEX[k:TEX.index(r"\end{tblr}", k)], re.M)]


# ---- 1. Số liệu KUKA: chuyển trọng tâm, quán tính về trục dọc và trục ngang của từng khâu
rad, NS = np.deg2rad, {"x": "http://www.ros.org/wiki/xacro"}
goc = ET.parse(GOC / "kiem_tra/chuong6/kr20_r3100_macro.xacro").getroot()


def ts(x):
    return float(eval(re.sub(r"^\$\{(.*)\}$", r"\1", x), {"radians": rad, "pi": np.pi}))


vec = lambda s: np.array([ts(x) for x in re.findall(r"\$\{[^}]*\}|\S+", s)])


def rpy(v):
    (cr, cp, cy), (sr, sp, sy) = np.cos(v), np.sin(v)
    return np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]]) @ np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]]) @ np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])


khau, noi = {}, {}
for L in goc.iter("link"):
    i = L.find("inertial")
    if i is not None:
        o, a = i.find("origin"), i.find("inertia").attrib
        I = np.array([[ts(a["i" + "".join(sorted(p + q))]) for q in "xyz"] for p in "xyz"])
        R = rpy(vec(o.get("rpy", "0 0 0")))
        khau[re.sub(r"\$\{.*?\}", "", L.get("name"))] = (ts(i.find("mass").get("value")), vec(o.get("xyz")), R @ I @ R.T)
for J in goc.iter("joint"):
    o, m = J.find("origin"), re.search(r"joint_(\d)$", J.get("name"))
    if J.get("name").endswith("link6-tool0"):
        BICH = abs(vec(o.get("xyz"))[2])  # từ gốc khớp 6 ra mặt bích, z6 hướng vào trong
    if o is not None and m:
        noi[int(m[1])] = (vec(o.get("xyz")), rpy(vec(o.get("rpy", "0 0 0"))))
TONG = sum(k[0] for k in khau.values())
kt("Tổng khối lượng KR 20 R3100", len(khau) == 7 and len(noi) == 6 and abs(TONG - 538.665) < 5e-4 and TEX.count("538{,}665") >= 2, f"{TONG:.3f} kg")
c = [khau[f"link_{i}"][1] for i in range(1, 7)]
I = [khau[f"link_{i}"][2] for i in range(1, 7)]
o = {i: noi[i][0] for i in noi}
# trục dọc của khâu trong hệ KUKA: 1 - z; 2, 3 - x; 4 - z; 5 - x; 6 - z
truc = [2, 0, 0, 2, 0, 2]
ngoai = (noi[6][1] @ [0, 0, 1])[0]  # chiều z6 so với hướng từ P ra mặt bích
LK = np.array([abs(o[1][2]) + abs(o[2][2]), o[3][0], o[4][0] + abs(o[5][2])] + [o[6][0] + BICH] * 3)
lK = np.array([abs(o[2][2]) - abs(c[0][2]), c[1][0], c[2][0], abs(o[5][2]) - abs(c[3][2]), c[4][0], BICH - ngoai * c[5][2]])
mK = np.array([khau[f"link_{i}"][0] for i in range(1, 7)])
IdK = np.array([I[i][truc[i], truc[i]] for i in range(6)])
InK = np.array([(np.trace(I[i]) - IdK[i]) / 2 for i in range(6)])
B = bang("tab:dl_kr20")
kt("Bảng số liệu KR 20 R3100", len(B) == 6 and all(khop(h[1], mK[i]) and khop(h[2], 1000 * LK[i]) and khop(h[3], 1000 * lK[i])
   and khop(h[4], IdK[i]) and khop(h[5], InK[i]) for i, h in enumerate(B)))
M1 = doc(MP + "thong_so_dong_luc.m").replace("...\n", " ")
mang = lambda t: np.array([float(x) for x in re.search(r"^%s\s*=\s*\[([^\]]*)\]" % t, M1, re.M)[1].split()])
kt("Số liệu trong thong_so_dong_luc.m", all(np.abs(mang(t) / v - 1).max() < e for t, v, e in
   (("mK", mK, 1e-9), ("LK", LK, 1e-9), ("lK", lK, 2e-3), ("Id", IdK, 2e-2), ("In", InK, 2e-2))))

# ---- 2. Quy đổi sang MPX2600, dùng đúng số đã làm tròn trong tệp .m
d5 = 0.0987 / np.sin(rad(60))
DH = [(0.6, 0, 90), (0, 1, 0), (0, 0, 90), (1, 0, -60), (d5, 0, 60), (0.18 - d5 / 2, 0, 0)]  # d, a, alpha
km, kL = 485 / TONG, np.array([.6, 1, 1, .18, .18, .18]) / mang("LK")
m0, l0, Id, In = km * mang("mK"), kL * mang("lK"), km * kL**2 * mang("Id"), km * kL**2 * mang("In")
B = bang("tab:dl_mpx")
kt("Bảng tham số MPX2600", len(B) == 6 and all(khop(h[2], 1000 * l0[i]) and khop(h[3], m0[i]) and khop(h[4], Id[i]) and khop(h[5], In[i])
   for i, h in enumerate(B)), f"tổng sáu khâu {m0.sum():.2f} kg")


def T0(q):
    T = [np.eye(4)]
    for (d, a, al), g in zip(DH, q):
        cg, sg, ca, sa = np.cos(g), np.sin(g), np.cos(rad(al)), np.sin(rad(al))
        T.append(T[-1] @ np.array([[cg, -sg * ca, sg * sa, a * cg], [sg, cg * ca, -cg * sa, a * sg], [0, sa, ca, d], [0, 0, 0, 1]]))
    return T


def vat(q):  # trọng tâm, trục dọc của từng khâu trong hệ {0}, viết theo lời mô tả ở Bảng "Tham số ước lượng"
    T = T0(q)
    p, z = [t[:3, 3] for t in T], [t[:3, 2] for t in T]
    P = p[4]
    return p, z, [p[1] - l0[0] * z[0], p[1] + l0[1] * (p[2] - p[1]), p[2] + l0[2] * z[3], P - l0[3] * z[3], P + l0[4] * z[4], p[6] - l0[5] * z[5]], \
        [z[0], p[2] - p[1], z[3], z[3], z[4], z[5]]


def ne(q, w_, a_, mt, g=9.81):  # Newton-Euler đệ quy trong hệ {0}
    p, z, tam, u = vat(q)
    w, dw, a, L = np.zeros(3), np.zeros(3), np.array([0, 0, g]), []
    for i in range(6):
        dw = dw + z[i] * a_[i] + np.cross(w, z[i] * w_[i])
        w = w + z[i] * w_[i]
        gt = lambda r: a + np.cross(dw, r - p[i]) + np.cross(w, np.cross(w, r - p[i]))
        J = In[i] * np.eye(3) + (Id[i] - In[i]) * np.outer(u[i], u[i])
        L.append((tam[i], m0[i] * gt(tam[i]), J @ dw + np.cross(w, J @ w), i))
        if i == 5:
            L.append((p[6], mt * gt(p[6]), np.zeros(3), 5))
        a = gt(p[i + 1])
    return np.array([z[k] @ sum(n + np.cross(r - p[k], f) for r, f, n, i in L if i >= k) for k in range(6)])


O = np.zeros(6)
Hm = lambda q, mt: np.array([ne(q, O, e, mt, 0) for e in np.eye(6)]).T
QA, QB = rad([0, 90, 0, 90, 0, 0]), rad([30, 60, 45, 30, 60, 45])
k = TEX.index(r"\label{eq:dl_vi_du}")
b = re.findall(r"\\begin\{bmatrix\}(.*?)\\end\{bmatrix\}", TEX[TEX.rfind(r"\begin{equation}", 0, k):k], re.S)
Hb = [[x.strip() for x in h.split("&")] for h in b[0].split(r"\\")]
Gb = [x.strip() for x in b[1].split("&")]
kt("Ví dụ số H, G ở tư thế tham chiếu (không tải)", "khi không tải:" in TEX[k - 900:k] and all(khop(Hb[i][j], Hm(QA, 0)[i, j]) for i in range(6) for j in range(6))
   and all(khop(x, v) for x, v in zip(Gb, ne(QA, O, O, 0))))

# ---- 3. Momen trên quỹ đạo A -> B, 2 s
t = np.linspace(0, 2, 101)  # cùng lưới với chuong_trinh_dong_luc.m
s = t / 2
D = QB - QA
q, dq, ddq = QA + np.outer(3 * s**2 - 2 * s**3, D), np.outer((6 * s - 6 * s**2) / 2, D), np.outer((6 - 12 * s) / 4, D)
KQ = {}
for mt in (0, 15):
    M = np.array([ne(*x, mt) for x in zip(q, dq, ddq)])
    G = np.array([ne(x, O, O, mt) for x in q])
    V = np.array([ne(x, y, O, mt, 0) for x, y in zip(q, dq)])
    KQ[mt] = M, M - G - V, V, G


def hang(mt):
    M, H, V, G = KQ[mt]
    i = np.abs(M).argmax(0)
    return [[M[i[j], j], t[i[j]]] + [np.abs(x[:, j]).max() for x in (H, V, G)] + [M[0, j], M[-1, j]] for j in range(6)]


B = bang("tab:dl_momen")
R0, R15 = hang(0), hang(15)
kt("Bảng momen lớn nhất", len(B) == 6 and all(khop(h[1], abs(a[0])) and (j == 5 or khop(h[2], a[1])) and khop(h[3], abs(b[0])) and (j == 5 or khop(h[4], b[1]))
   and all(khop(x, y) for x, y in zip(h[5:], b[2:5])) for j, (h, a, b) in enumerate(zip(B, R0, R15))))
k = TEX.index("label={lst:ket_qua_dl}")
kq = TEX[k:TEX.index(r"\end{lstlisting}", k)]
S = [[float(x) for x in h.split()] for h in re.findall(r"^\s*\d(?:\s+-?[\d.]+){7}\s*$", kq, re.M)]
kt("Kết quả hiển thị của chương trình (tải 15 kg)", len(S) == 6 and all(abs(x - y) < 5.1e-3 for j, h in enumerate(S) for n, (x, y) in enumerate(zip(h[1:], R15[j])) if not (j == 5 and n == 1)))


def the_nang(q, mt):
    p, _, tam, _ = vat(q)
    return 9.81 * (sum(m * r[2] for m, r in zip(m0, tam)) + mt * p[6][2])


dP = the_nang(QB, 15) - the_nang(QA, 15)
P = (KQ[15][0] * dq).sum(1)
cong = 0.02 / 3 * (P[0] + 4 * P[1::2].sum() + 2 * P[2:-1:2].sum() + P[-1])
kt("Công của momen = độ tăng thế năng = số trong báo cáo", abs(cong - dP) < 1e-3 and khop(re.search(r"cả hai bằng \$(.*?)\\ ", TEX)[1], dP)
   and khop(re.search(r"momen khop: (\S+) J", kq)[1], dP), f"{cong:.4f} J, {dP:.4f} J")
k = TEX.index(r"\label{fig:dl_momen}")
F = TEX[TEX.rfind(r"\begin{tikzpicture}", 0, k):k].split(r"\begin{scope}")[1:]
lech = 0 if len(F) == 6 else 9
for j, f in enumerate(F):
    lo = re.search(r"\\foreach \\y/\\n in \{0/(-?[\d]+)", f)
    for mt, mau in ((15, "blue"), (0, "orange")):
        d = re.search(r"\\draw\[%s[^\]]*\] plot coordinates \{(.*?)\}" % mau, f)[1]
        d = np.array([[float(x) for x in y.split(",")] for y in re.findall(r"\(([^)]*)\)", d)])
        lech = max(lech, np.abs(d[:, 1] + float(lo[1]) - np.interp(d[:, 0], t, KQ[mt][0][:, j])).max(), abs(d[0, 0]) + abs(d[-1, 0] - 2))
kt("Đồ thị momen (12 đường)", lech < 2e-3, f"lệch lớn nhất {lech:.1e} N.m")
tang = [100 * (abs(R15[j][0]) / abs(R0[j][0]) - 1) for j in (1, 2)]
so_nx = [float(x) for x in re.search(r"khớp 2 tăng \$(\d+)\\%\$, của khớp 3 tăng \$(\d+)\\%\$", TEX).groups()]
M2 = KQ[15][0][:, 1]
kt("Nhận xét", all(abs(a - b) <= 0.5 for a, b in zip(so_nx, tang)) and abs(float(re.search(r"bằng \$(\d+)\\%\$ momen", TEX)[1]) - 100 * R15[1][4] / abs(R15[1][0])) <= .5
   and M2.argmax() == 100 and np.all(np.diff(M2) > 0) and np.abs(KQ[15][3][:, 0]).max() < 1e-9 and np.all(KQ[15][0][:51, 0] > 0) and KQ[15][0][-1, 0] < 0
   and np.abs(KQ[15][0][:, 5]).max() < 0.01, f"tải làm tăng {tang[0]:.1f} %, {tang[1]:.1f} %; khớp 6 tối đa {np.abs(KQ[15][0][:, 5]).max():.1e} N.m")

# ---- 4. Mô hình khối: URDF phải cho cùng momen với công thức
ur = ET.parse(GOC / MP / "mpx2600.urdf").getroot()
v3 = lambda s: np.array([float(x) for x in s.split()])
L = {x.get("name"): x for x in ur.iter("link")}
UJ = [(x.find("child").get("link"), v3(x.find("origin").get("xyz")), rpy(v3(x.find("origin").get("rpy")))) for x in ur.iter("joint") if x.get("type") != "fixed"]
kt("URDF: 6 khớp quay, trục z", len(UJ) == 6 and all(np.allclose(v3(x.find("axis").get("xyz")), [0, 0, 1]) for x in ur.iter("joint") if x.get("type") != "fixed"))


def ne_urdf(q, w_, a_):
    R, p, w, dw, a, p_, z_, F = np.eye(3), np.zeros(3), np.zeros(3), np.zeros(3), np.array([0, 0, 9.81]), [], [], []
    for i, (ten, r, Rj) in enumerate(UJ):
        r = R @ r
        a = a + np.cross(dw, r) + np.cross(w, np.cross(w, r))
        p = p + r
        cg, sg = np.cos(q[i]), np.sin(q[i])
        R = R @ Rj @ np.array([[cg, -sg, 0], [sg, cg, 0], [0, 0, 1]])
        z = R[:, 2]
        dw, w = dw + z * a_[i] + np.cross(w, z * w_[i]), w + z * w_[i]
        X = L[ten].find("inertial")
        s, J = R @ v3(X.find("origin").get("xyz")), X.find("inertia").attrib
        J = R @ np.array([[float(J["i" + "".join(sorted(m + n))]) for n in "xyz"] for m in "xyz"]) @ R.T
        F.append((p + s, float(X.find("mass").get("value")) * (a + np.cross(dw, s) + np.cross(w, np.cross(w, s))), J @ dw + np.cross(w, J @ w)))
        p_.append(p)
        z_.append(z)
    return np.array([z_[k] @ sum(n + np.cross(r - p_[k], f) for r, f, n in F[k:]) for k in range(6)])


rng = np.random.default_rng(6)
GH = rad([150, 155, 150, 720, 720, 720])
e = max(np.abs(ne_urdf(*x) - ne(*x, 15)).max() for x in ((rng.uniform(-GH, GH), rng.uniform(-2, 2, 6), rng.uniform(-3, 3, 6)) for _ in range(100)))
kt("URDF so với công thức, 100 trạng thái (tải 15 kg)", e < 1e-6, f"lệch lớn nhất {e:.1e} N.m")

# Vỏ hiển thị: mỗi khâu một tệp STL nhị phân, đơn vị mét, lưới kín, gốc tọa độ trùng hệ của khâu
def stl(tep):
    b = open(tep, "rb").read()
    n = int.from_bytes(b[80:84], "little")
    assert len(b) == 84 + 50 * n
    return np.frombuffer(b, np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]), n, 84)["v"].astype(float)


vo, hong = {}, []
for ten, x in L.items():
    v = x.findall("visual")
    luoi = v[0].find("geometry/mesh") if len(v) == 1 else None
    if luoi is None or v[0].find("material/color") is None or not (GOC / MP / luoi.get("filename")).exists():
        hong.append(ten)
        continue
    a = vo[ten] = stl(GOC / MP / luoi.get("filename"))
    kin = np.abs(np.cross(a[:, 1] - a[:, 0], a[:, 2] - a[:, 0]).sum(0)).max() < 1e-5  # tổng véc tơ diện tích của mặt kín bằng 0
    the_tich = np.einsum("ij,ij->i", a[:, 0], np.cross(a[:, 1], a[:, 2])).sum() / 6
    if not kin or the_tich <= 0 or not .05 < np.ptp(a.reshape(-1, 3), axis=0).max() < 1.5:
        hong.append(ten)
kt("Vỏ hiển thị: đủ 7 tệp STL, đơn vị mét, lưới kín, có màu", len(vo) == 7 and not hong, ", ".join(hong))
kt("Vỏ hiển thị: mặt bích trùng gốc hệ {6}, đáy đế ở z0 = 0", abs(vo["khau6"][..., 2].max() - DH[5][0]) < 1e-5 and abs(vo["de"][..., 2].min()) < 1e-5
   and np.abs(vo["khau6"][..., :2]).max() < .08)

# ---- 5. Báo cáo
DONG = {"thong_so_dong_luc.m": ["km = 485/538.665;", "p.m = km*mK;", "l = kL.*lK;", "Id = km*kL.^2.*Id;", "In = km*kL.^2.*In;", "r = [-l(1), l(2) - p.a2, l(3), ...",
                                "-l(4), l(5) - p.d5, -l(6)];", "p.rc(:,i) = r(i)*u(:,i);", "p.I(:,:,i) = In(i)*(eye(3) - uu) + Id(i)*uu;", "p.m(6) = m6 + m_tai;"],
        "dong_luc_hoc.m": ["V = Ht*dq - v;", "M = H*ddq(:) + V + G;", "Ht = Ht + dH*dq(k);", "v(k) = dq.'*dH*dq/2;", "H = H + p.m(i)*(Jv.'*Jv) + Jw.'*I*Jw;", "G = G + p.m(i)*p.g*Jv(3,:).';"],
        "chuong_trinh_dong_luc.m": ["A = A*pi/180;", "B = B*pi/180;"],
        "mo_hinh_simscape.m": ["'GravityVector', sprintf('[0 0 %.10g]', -p.g));", "A = A(:).'*pi/180;", "B = B(:).'*pi/180;"]}
gon = lambda s: re.sub(r"[ \t]+", " ", s)
thieu = [f"{f}: {d}" for f, ds in DONG.items() for d in ds if d not in gon(doc(MP + f))]
kt("Các dòng tính chính trong tệp .m", not thieu, "; ".join(thieu))
CT = [r"P_i = -m_i \mathbf{g}^T \mathbf{p}_{ci}", r"0 & 0 & -9{,}81", r"L = K - P", r"\left(\frac{b_i}{b_i^{KR}}\right)^2 I_i^{KR}", r"\dot\theta_j - \frac{1}{2} \dot{\mathbf{Q}}^T \frac{\partial \mathbf{H}}{\partial \theta_k} \dot{\mathbf{Q}}",
      r"\mathbf{G} = -\sum_{i=1}^{6} m_i \mathbf{J}_{vi}^T \mathbf{g}", r"\mathbf{H}(\mathbf{Q}) \ddot{\mathbf{Q}} + \mathbf{V}(\mathbf{Q}, \dot{\mathbf{Q}}) + \mathbf{G}(\mathbf{Q})"]
thieu = [x for x in CT if x not in TEX]
kt("Dấu và số mũ trong các công thức chính", not thieu, "; ".join(thieu))
kt("Khối lượng đế", khop(re.search(r"là đế, nặng \$(.*?)\\ ", TEX)[1], 485 * khau["base_link"][0] / TONG))
for f in ("thong_so_dong_luc.m", "dong_luc_hoc.m"):
    d = doc(MP + f).strip()
    kt(f"{f} in nguyên văn", "\n" + d + "\n\\end{lstlisting}" in TEX)
TAT = "".join(doc(f"báo cáo/chapter/chapter{i}.tex") for i in range(1, 7)) + doc("báo cáo/main.tex")
nh = set(re.findall(r"\\label\{([^}]*)\}|label=\{([^}]*)\}", TAT))
nh = {a or b for a, b in nh}
thieu = [x for x in re.findall(r"\\(?:eq)?ref\{([^}]*)\}", TAT) if x not in nh]
tl = set(re.findall(r"\\bibitem\{([^}]*)\}", TAT))
thieu += [y for x in re.findall(r"\\cite(?:\[[^\]]*\])?\{([^}]*)\}", TAT) for y in x.split(",") if y.strip() not in tl]
kt("Tham chiếu, trích dẫn", not thieu, ", ".join(thieu))
tep = set(re.findall(r"\\texttt\{([a-z_0-9]+\.(?:m|urdf))\}", TEX.replace(r"\_", "_")))
kt("Các tệp nêu trong chương có thật", all((GOC / MP / x).exists() for x in tep), str(sorted(tep)))
print("KHÔNG ĐẠT: " + "; ".join(loi) if loi else "TẤT CẢ ĐẠT (chưa gồm mô hình Simscape: cần MATLAB)")
sys.exit(1 if loi else 0)
