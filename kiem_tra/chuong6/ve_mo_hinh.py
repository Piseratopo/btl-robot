"""Xem mô hình hiển thị của MPX2600 mà không cần MATLAB. Đọc đúng mpx2600.urdf và các tệp vo_*.stl mà Simscape sẽ nạp.
Chạy: python kiem_tra/chuong6/ve_mo_hinh.py          Cần: numpy pyvista imageio imageio-ffmpeg
Ghi ra: báo cáo/figures/mo_hinh_khoi_mpx2600.png     mô hình ở tư thế tham chiếu
        mo_phong/chuong6/xem_truoc_mo_hinh.mp4       quỹ đạo A -> B (chương 5), sau đó quay từng khớp
Đây là hình dựng bằng Python, KHÔNG phải kết quả chạy Simscape."""
import sys
import xml.etree.ElementTree as ET
from pathlib import Path
import numpy as np
import pyvista as pv
GOC = Path(__file__).resolve().parents[2]
D = GOC / "mo_phong/chuong6"
A, B, TF = np.array([0, 90, 0, 90, 0, 0.]), np.array([30, 60, 45, 30, 60, 45.]), 2.0
FPS = 25


def quay(truc, g):
    T, (c, s) = np.eye(4), (np.cos(g), np.sin(g))
    i, j = {"x": (1, 2), "y": (2, 0), "z": (0, 1)}[truc]
    T[i, i] = T[j, j] = c
    T[i, j], T[j, i] = -s, s
    return T


def goc(o):
    so = lambda t: [float(x) for x in o.get(t).split()]
    T, r = np.eye(4), so("rpy")
    T[:3, 3] = so("xyz")
    return T @ quay("z", r[2]) @ quay("y", r[1]) @ quay("x", r[0])


u = ET.parse(D / "mpx2600.urdf").getroot()
KHOP = [(j.find("parent").get("link"), j.find("child").get("link"), goc(j.find("origin"))) for j in u.iter("joint")]


def tu_the(q):                                 # vị trí từng khâu, q (độ)
    T = {"de": np.eye(4)}
    for (cha, con, o), g in zip(KHOP, np.deg2rad(q)):
        T[con] = T[cha] @ o @ quay("z", g)
    return T


def canh(co):
    pl = pv.Plotter(off_screen=True, window_size=co)
    pl.set_background("white")
    khau = {}
    for k in u.iter("link"):
        v = k.find("visual")
        m = pv.read(D / v.find("geometry/mesh").get("filename")).compute_normals(split_vertices=True, feature_angle=35)
        mau = [float(x) for x in v.find("material/color").get("rgba").split()][:3]
        khau[k.get("name")] = pl.add_mesh(m, color=mau, smooth_shading=True, specular=.25, specular_power=20, ambient=.12), goc(v.find("origin"))
    pl.enable_anti_aliasing("ssaa")
    return pl, khau


def dat(khau, q):
    T = tu_the(q)
    for ten, (a, o) in khau.items():
        a.user_matrix = T[ten] @ o


def hinh(tep):
    pl, khau = canh((1300, 1500))
    dat(khau, A)
    pl.camera_position = [(2.6, -3.6, 2.2), (.40, .05, .90), (0, 0, 1)]
    pl.camera.zoom(1.2)
    pl.screenshot(str(tep))
    pl.close()


def phim(tep):
    bac3 = lambda n: 3 * np.linspace(0, 1, n) ** 2 - 2 * np.linspace(0, 1, n) ** 3
    canh_quay = [("Quy dao bac 3: A -> B, 2 s", A + np.outer(bac3(int(TF * FPS) + 1), B - A)),
                 ("Diem B", np.repeat([B], 12, 0)), ("B -> A", B + np.outer(bac3(30), A - B))]
    for i, (ten, bien) in enumerate([("S", 60), ("L", 35), ("U", 45), ("R", 180), ("B", 180), ("T", 360)]):
        q = np.repeat([A], 50, 0)
        q[:, i] += bien * np.sin(np.linspace(0, 2 * np.pi, 50)) if i < 3 else 2 * bien * bac3(50) if i < 5 else bien * bac3(50)
        canh_quay.append((f"Khop {i + 1} (truc {ten})", q))
    pl, khau = canh((960, 912))
    pl.camera_position = [(3.4, -4.0, 2.6), (.30, .1, .95), (0, 0, 1)]
    pl.add_mesh(pv.Plane(center=(0.3, 0, -.002), i_size=3.2, j_size=2.4), color=(.93, .94, .95))
    pl.open_movie(str(tep), framerate=FPS, quality=7)
    for chu, Q in canh_quay:
        if chu.startswith(("Khop 4", "Khop 5", "Khop 6")):   # lại gần cổ tay
            pl.camera_position = [(2.35, -1.35, 2.0), (.98, 0, 1.55), (0, 0, 1)]
        pl.add_text(chu, position="upper_left", font_size=16, color="black", name="chu")
        for q in Q:
            dat(khau, q)
            pl.write_frame()
    pl.close()


if __name__ == "__main__":
    viec = sys.argv[1:] or ["hinh", "phim"]
    if "hinh" in viec:
        hinh(GOC / "báo cáo/figures/mo_hinh_khoi_mpx2600.png")
    if "phim" in viec:
        phim(D / "xem_truoc_mo_hinh.mp4")
