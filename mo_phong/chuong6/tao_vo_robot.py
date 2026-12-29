"""Dựng vỏ hiển thị của MPX2600: ghi vo_de.stl, vo_khau1.stl ... vo_khau6.stl (mét) cạnh tệp này.
Chạy: python tao_vo_robot.py      Cần: numpy scipy trimesh shapely mapbox_earcut manifold3d pyvista
Các tệp STL đã ghi sẵn, chỉ chạy lại khi muốn sửa hình dáng.

CHỈ ĐỂ HIỂN THỊ: không ảnh hưởng khối lượng, quán tính, động học.
- Vị trí trục khớp: lấy đúng theo bảng D-H (600, 1000, 1000, 98,7, 180 mm; góc trục B 60 độ).
- Mặt bích Ø140, Ø116, 6 lỗ trên Ø102, dày 21,5 mm: [D] mpx2600.pdf tr.2 View A.
  Lỗ bu lông chân đế ±240 mm: [D] tr.2 View B. Lỗ rỗng cổ tay Ø70 mm.
- Đường bao còn lại: đo gần đúng trên ba hình chiếu [M] c309fa.pdf tr.64 Fig. 5-3, không phải số của hãng.
  Tọa độ điểm ảnh lấy trên trang 64 xuất ở 420 dpi; tỉ lệ: 1000 mm (trục L -> trục U) = 462 điểm ảnh.

Mọi chi tiết vẽ trong hệ {0} ở tư thế tham chiếu [0 90 0 90 0 0] độ (x ra trước, y sang trái, z lên),
sau đó đổi về hệ của từng khâu trong URDF."""
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
import manifold3d as mf
import numpy as np
import pyvista as pv
import shapely
import trimesh
from shapely.geometry import Polygon

DAY = Path(__file__).resolve().parent
PX = 1 / 462                                   # m trên một điểm ảnh
D1, A2, D4 = 0.6, 1.0, 1.0
NGHIENG = np.deg2rad(60)
D5 = 0.0987 / np.sin(NGHIENG)
D6 = 0.180 - D5 * np.cos(NGHIENG)
ZU = D1 + A2                                   # độ cao trục U
ZT = ZU - 0.0987                               # độ cao trục T
X, Y, Z = np.eye(3)

canh = lambda ps: [((x - 259) * PX, ZU - (y - 268) * PX) for x, y in ps]   # hình chiếu cạnh -> (x, z)
truoc = lambda ps: [((x - 213) * PX, ZU - (y - 218) * PX) for x, y in ps]  # hình chiếu đứng -> (y, z)
bang = lambda ps: [((x - 259) * PX, (320 - y) * PX) for x, y in ps]        # hình chiếu bằng -> (x, y)


# ---------------- Khối cơ bản
def tru(c1, c2, r, n=72):
    return trimesh.creation.cylinder(radius=r, segment=[c1, c2], sections=n)


def hop(lo, hi):
    lo, hi = np.array(lo, float), np.array(hi, float)
    return trimesh.creation.box(hi - lo, trimesh.transformations.translation_matrix((lo + hi) / 2))


def gop(*ds):
    return trimesh.boolean.union([m for d in ds for m in (d if isinstance(d, list) else [d])], engine="manifold")


def tru_di(a, *b):
    return trimesh.boolean.difference([a, *[m for d in b for m in (d if isinstance(d, list) else [d])]], engine="manifold")


def vuong_goc(n):
    u = np.cross(n, X if abs(n[0]) < 0.9 else Y)
    u /= np.linalg.norm(u)
    return u, np.cross(n, u)


def vong_oc(tam, truc, R, so, r, h, lech=0.0):
    """Các đầu bu lông xếp đều trên vòng tròn bán kính R, nhô ra h theo chiều truc."""
    tam, truc = np.array(tam, float), np.array(truc, float)
    u, v = vuong_goc(truc)
    g = lech + 2 * np.pi * np.arange(so) / so
    return [tru(p - 0.004 * truc, p + h * truc, r, 12) for p in tam + R * (np.outer(np.cos(g), u) + np.outer(np.sin(g), v))]


def oc_be_mat(m, ds, huong, r=.008, h=.005):
    """Đầu bu lông nhô h khỏi mặt ngoài của m, tại các điểm chiếu ds theo phương huong (hướng ra ngoài)."""
    be_mat, ra = pv.wrap(m), []
    huong = np.array(huong, float)
    for q in np.array(ds, float):
        cham, _ = be_mat.ray_trace(q + huong, q - huong)
        if len(cham):
            cham = max(cham, key=lambda x: x @ huong)      # điểm ngoài cùng
            ra.append(tru(cham - .012 * huong, cham + h * huong, r, 12))
    return ra


def khoi_duc(lo, hi, ban_kinh=0.03, buoc=0.006, xz=None, yz=None, xy=None):
    """Giao của các hình chiếu, bo cạnh bằng phép max trơn (dáng vỏ đúc)."""
    lo, hi = np.array(lo) - 0.03137, np.array(hi) + 0.03   # lệch lưới để nút không rơi đúng trên mặt
    ax = [np.arange(a, b, buoc) for a, b in zip(lo, hi)]
    f = []
    for ps, (i, j) in ((xz, (0, 2)), (yz, (1, 2)), (xy, (0, 1))):
        if ps is None:
            continue
        pg = ps if isinstance(ps, shapely.Geometry) else Polygon(ps)
        pg = pg.buffer(0.012).buffer(-0.024).buffer(0.012)
        A, B = np.meshgrid(ax[i], ax[j], indexing="ij")
        d = shapely.distance(shapely.points(A, B), pg.boundary)
        d = np.where(shapely.contains_xy(pg, A, B), -d, d)
        f.append(np.expand_dims(d, ({0, 1, 2} - {i, j}).pop()))
    g = f[0]
    for h in f[1:]:                            # max trơn: bo tròn cạnh giao
        a, b = np.maximum(g + ban_kinh, 0), np.maximum(h + ban_kinh, 0)
        g = np.minimum(-ban_kinh, np.maximum(g, h)) + np.hypot(a, b)
    g = np.broadcast_to(g, [len(a) for a in ax])
    o = pv.ImageData(dimensions=g.shape, spacing=(buoc,) * 3, origin=lo)
    o["f"] = g.ravel(order="F")
    c = o.contour([0.0], scalars="f").triangulate()
    m = trimesh.Trimesh(c.points, c.faces.reshape(-1, 4)[:, 1:])
    if m.volume < 0:
        m.invert()
    k = mf.Manifold(mf.Mesh(np.asarray(m.vertices, np.float32), np.asarray(m.faces, np.uint32))).simplify(0.0006).to_mesh()
    return trimesh.Trimesh(k.vert_properties[:, :3], k.tri_verts, process=False)


def noi_tiet_dien(ds):
    """Nối lần lượt các tiết diện (mảng điểm n x 3) bằng bao lồi của từng cặp."""
    return gop([trimesh.convex.convex_hull(np.vstack(c)) for c in zip(ds[:-1], ds[1:])])


def vong(tam, n, r, so=72):
    u, v = vuong_goc(n)
    g = 2 * np.pi * np.arange(so) / so
    return tam + r * (np.outer(np.cos(g), u) + np.outer(np.sin(g), v))


def tiet_dien(x, y0, y1, z0, z1, mu=3.0, so=64):
    """Hình chữ nhật bo tròn (siêu elip) vuông góc trục x."""
    g = 2 * np.pi * np.arange(so) / so
    e = lambda t: np.sign(t) * np.abs(t) ** (2 / mu)
    return np.c_[np.full(so, x), (y0 + y1) / 2 + (y1 - y0) / 2 * e(np.cos(g)), (z0 + z1) / 2 + (z1 - z0) / 2 * e(np.sin(g))]


def khuyu(tam_quay, g0, g1, d0, d1, r0, r1, n=14):
    """Ống cong trong mặt phẳng xz, quay quanh tam_quay; góc đo từ +z về +x."""
    ds = []
    for s in np.linspace(0, 1, n):
        g = g0 + (g1 - g0) * s
        huong = np.array([np.sin(g), 0, np.cos(g)])
        ds.append(vong(tam_quay + (d0 + (d1 - d0) * s) * huong, np.array([np.cos(g), 0, -np.sin(g)]), r0 + (r1 - r0) * s))
    return noi_tiet_dien(ds)


# ---------------- Đế
def de():
    than = khoi_duc([-.33, -.28, 0], [.28, .28, .23], .02,
                    xz=canh([(125, 903), (352, 903), (356, 955), (372, 1007), (125, 1007)]),
                    xy=[(-.20, -.275), (.17, -.275), (.23, -.20), (.23, .20), (.17, .275), (-.20, .275), (-.27, .20), (-.27, -.20)])
    than = tru_di(than, hop([-1, -1, -1], [1, 1, .001]))
    chan = [tru([x, y, 0], [x, y, .045], .055) for x in (-.24, .24) for y in (-.24, .24)]
    chan += [trimesh.convex.convex_hull(np.vstack([vong(np.array([x, y, z]), Z, .055) for z in (0, .03)]
             + [vong(np.array([.6 * x, .6 * y, z]), Z, .07) for z in (0, .12)])) for x in (-.24, .24) for y in (-.24, .24)]
    hop_dien = hop([-.328, -.145, .01], [-.2, .145, .215])
    nap = [tru([-.330, y, z], [-.32, y, z], .007, 12) for y in (-.125, 0, .125) for z in (.03, .195)]
    nap_ben = [hop([-.19, s * .279 - .006, .015], [.09, s * .279 + .006, .21]) for s in (-1, 1)]
    m = gop(than, chan, hop_dien, nap, nap_ben, tru([0, 0, .15], [0, 0, .243], .185))
    return tru_di(m, [tru([x, y, -.1], [x, y, .2], .011, 20) for x in (-.24, .24) for y in (-.24, .24)])


# ---------------- Khâu 1: thân quay quanh trục S, mang ổ khớp L ở phía +y
def khau1():
    than = khoi_duc([-.27, -.24, .27], [.27, .26, .83], .035,
                    xz=canh([(136, 878), (140, 805), (141, 690), (160, 645), (200, 627), (318, 627), (358, 645), (377, 690), (378, 805), (381, 878)]),
                    yz=truoc([(124, 826), (123, 790), (112, 750), (108, 715), (113, 680), (130, 645), (175, 602), (210, 582), (250, 577),
                              (290, 585), (322, 592), (322, 800), (322, 826)]))
    dia = [tru([0, 0, .246], [0, 0, .285], .245), tru([0, .17, D1], [0, .249, D1], .197), tru([0, .24, D1], [0, .260, D1], .165)]
    vau = [hop([-.262, -.262, .249], [.262, .262, .279]).intersection(tru([0, 0, .2], [0, 0, .3], .30))]
    # nắp nghiêng phía trước (-y), như mặt cắt chéo trên hình chiếu đứng
    n = np.array([0, -1, 1]) / np.sqrt(2)
    c = np.array([0, -.145, .69])
    nap = khoi_duc([-.27, -.30, .35], [.27, .2, .9], .02,
                   xz=canh([(152, 800), (149, 700), (172, 650), (210, 636), (308, 636), (346, 650), (369, 700), (366, 800)]),
                   yz=truoc([(120, 752), (104, 715), (109, 678), (127, 642), (173, 599), (209, 578), (250, 573), (284, 584)]))
    oc = vong_oc([0, .249, D1], -Y, .182, 12, .009, .0) + vong_oc([0, 0, .279], Z, .262, 8, .011, .012, np.pi / 8)
    v = np.cross(n, X)
    oc += oc_be_mat(gop(than, nap), [c + .185 * np.cos(g) * X + .155 * np.sin(g) * v for g in np.linspace(0, 2 * np.pi, 14, endpoint=False)], n)
    mau = [tru([x, .19, D1], [x, .225, D1], .03, 24) for x in (-.21, .21)]
    return gop(than, dia, vau, nap, oc, mau)


# ---------------- Khâu 2: cánh tay dưới, nằm lệch hẳn sang +y
def khau2():
    # hai đầu tròn quanh trục L và trục U, thân nối ở giữa
    canh_tay = Polygon(canh([(176, 268), (171, 380), (178, 402), (176, 480), (180, 535), (171, 582), (172, 606), (163, 700), (259, 730),
                             (355, 700), (320, 625), (320, 578), (303, 550), (294, 470), (291, 405), (299, 390), (300, 355), (330, 268), (259, 215)]))
    xz = shapely.union_all([canh_tay, shapely.Point(0, D1).buffer(.205), shapely.Point(0, ZU).buffer(.155)])
    than = khoi_duc([-.21, .26, .38], [.21, .48, 1.76], .03, xz=xz,
                    yz=truoc([(340, 780), (365, 780), (388, 752), (424, 732), (428, 578), (418, 560), (417, 450), (410, 300), (413, 285), (413, 190),
                              (376, 186), (370, 152), (340, 152), (340, 300), (349, 340), (350, 400), (350, 560), (340, 592)]))
    dia = [tru([0, .263, D1], [0, .31, D1], .197), tru([0, .263, ZU], [0, .31, ZU], .150)]
    nap = [tru([0, .44, D1 + .01], [0, .470, D1 + .01], .150), tru([0, .41, ZU], [0, .440, ZU], .105),
           tru([-.056, .272, 1.1], [-.056, .32, 1.1], .088)]
    oc = vong_oc([0, .470, D1 + .01], Y, .135, 12, .007, .005) + vong_oc([0, .440, ZU], Y, .092, 8, .007, .005)
    oc += vong_oc([0, .310, D1], Y, .186, 16, .009, .012) + vong_oc([0, .310, ZU], Y, .140, 12, .008, .012) + vong_oc([-.056, .272, 1.1], -Y, .076, 8, .006, .004)
    tam = [hop([-.075, .40, z - .022], [.02, .462, z + .022]) for z in (.93, 1.32)]
    return gop(than, dia, nap, oc, tam)


# ---------------- Khâu 3: đầu vai và cẳng tay, tới mặt khớp R
X_R = (664 - 259) * PX                         # mặt chia khớp R trên hình chiếu cạnh


def khau3():
    dau = khoi_duc([-.24, -.21, 1.38], [.34, .26, 1.79], .04,
                   xz=canh([(157, 250), (162, 218), (185, 199), (225, 189), (308, 189), (345, 213), (368, 242), (404, 247), (404, 338), (375, 340),
                            (345, 347), (295, 361), (240, 355), (205, 325), (175, 292), (160, 270)]),
                   yz=truoc([(133, 240), (136, 195), (158, 156), (205, 139), (268, 137), (300, 150), (322, 154), (322, 286), (290, 287), (242, 292),
                             (205, 311), (165, 300), (140, 270)]),
                   xy=bang([(153, 300), (160, 250), (190, 208), (325, 208), (347, 233), (404, 246), (404, 394), (384, 400), (330, 420), (262, 440),
                            (205, 428), (162, 400), (150, 345)]))
    td = lambda x, yb0, yb1, zt, zd, mu=3.0: tiet_dien((x - 259) * PX, (320 - yb1) * PX, (320 - yb0) * PX, ZU - (zd - 268) * PX, ZU - (zt - 268) * PX, mu)
    ong = noi_tiet_dien([td(380, 247, 393, 247, 338), td(404, 247, 393, 247, 338), td(440, 252, 388, 253, 332), td(470, 257, 383, 261, 326),
                         td(520, 265, 376, 264, 320), td(570, 266, 375, 263, 321), td(606, 266, 375, 252, 322), td(622, 267, 374, 216, 322, 2.6),
                         td(640, 269, 371, 217, 320, 2.2), td(663, 272, 368, 220, 316, 2.0)])
    vai = noi_tiet_dien([td(400, 243, 397, 243, 342), td(411, 243, 397, 243, 342)])
    dia = [tru([0, .12, ZU], [0, .249, ZU], .150), tru([0, .24, ZU], [0, .260, ZU], .125)]
    oc = vong_oc([0, .249, ZU], -Y, .138, 12, .008, .0)
    # nắp cạnh phía -y của đầu vai, vòng bu lông theo mép nắp
    vien = Polygon(canh([(170, 250), (175, 222), (194, 208), (228, 199), (304, 199), (337, 222), (358, 248), (378, 268), (378, 306), (366, 318), (338, 336),
                         (294, 350), (246, 345), (213, 317), (185, 285), (172, 268)]))
    oc += oc_be_mat(dau, [[q.x, -.1, q.y] for q in (vien.buffer(-.012).exterior.interpolate(k, normalized=True)
                                                    for k in np.linspace(0, 1, 14, endpoint=False))], -Y)
    tam = [hop([(470 - 259) * PX, y - .02, ZU + .0], [(545 - 259) * PX, y + .02, ZU + .026]) for y in (-.05, .05)]
    mat = [hop([(622 - 259) * PX, -.09, ZU - .122], [(658 - 259) * PX, .09, ZU - .09])]
    return gop(dau, ong, vai, dia, oc, tam, mat)


# ---------------- Cổ tay: mặt chia khớp B vuông góc trục B, cách P một đoạn S_B dọc trục
P = np.array([D4, 0, ZU])
B = np.array([np.cos(NGHIENG), 0, -np.sin(NGHIENG)])
S_B, R_B = 0.088, 0.094                        # đo trên hình chiếu cạnh
DOC = np.array([np.sin(NGHIENG), 0, np.cos(NGHIENG)])   # đường dốc của mặt chia khớp B
HO = 0.00015                                   # nửa khe hở ở mặt chia


def giao_mat_B(x, s):                          # điểm trên mặt chia khớp B có hoành độ x
    c = P + s * B
    return c + DOC * (x - c[0]) / DOC[0]


def khau4():
    x0, r0 = .945, .104
    T = giao_mat_B(x0, S_B - .012)
    ong = tru([X_R + 2 * HO, 0, ZU], [x0, 0, ZU], r0)
    vanh = tru([x0 - .012, 0, ZU], [x0 - .004, 0, ZU], r0 + .004)
    cong = khuyu(T, 0, NGHIENG, ZU - T[2], np.linalg.norm(P + (S_B - .012) * B - T), r0, R_B)
    mep = tru(P + (S_B - .013) * B, P + (S_B - HO) * B, R_B + .003)
    nut = tru([1.0, 0, ZU], [1.0, 0, ZU] + .102 * np.array([.30, 0, .954]), .013, 6)      # nút tra mỡ
    ranh = [hop([.892, -.022, ZU + .095], [.906, .022, ZU + .1075])]
    oc = [tru([.89, .097 * np.cos(g), ZU + .097 * np.sin(g)], [.89, .109 * np.cos(g), ZU + .109 * np.sin(g)], .007, 12) for g in np.deg2rad([0, 60, 120, 180, 240, 300])]
    return gop(ong, vanh, cong, mep, nut, ranh, oc)


X_T = 1.135                                    # mặt chia khớp T


def khau5():
    x1, r1, s = 1.129, .070, S_B + .012
    T = giao_mat_B(x1, s)
    c = P + s * B
    mep = tru(P + (S_B + HO) * B, P + (S_B + .013) * B, R_B + .003)
    cong = khuyu(T, np.pi + NGHIENG, np.pi, np.linalg.norm(c - T), T[2] - ZT, R_B - .002, min(r1, T[2] - ZT - 1e-4))
    ong = tru([x1 - .001, 0, ZT], [X_T - HO, 0, ZT], r1)
    nut = tru([1.085, 0, ZT - .03], [1.085, 0, ZT - .082], .011, 6)
    m = gop(mep, cong, ong, nut)
    return tru_di(m, tru([X_T - .05, 0, ZT], [X_T + .05, 0, ZT], .035))


def khau6():
    xf = D4 + .180                             # mặt bích
    vanh = tru([X_T + HO, 0, ZT], [xf - .0215, 0, ZT], .070)
    bich = tru([xf - .03, 0, ZT], [xf, 0, ZT], .058)
    dau = hop([X_T + .005, -.009, ZT + .055], [xf - .0215, .009, ZT + .079])                # vấu đánh dấu để thấy trục T quay
    lo = [tru([xf - .012, .051 * np.cos(g), ZT + .051 * np.sin(g)], [xf + .01, .051 * np.cos(g), ZT + .051 * np.sin(g)], .003, 12) for g in np.deg2rad(np.arange(0, 360, 60) + 30)]
    return tru_di(gop(vanh, bich, dau), tru([1, 0, ZT], [1.3, 0, ZT], .035), lo)


# ---------------- Đổi về hệ của khâu trong URDF: hệ {i-1} sau khi quay theta_i quanh z(i-1)
def he_urdf():
    dh = [(D1, 0, np.pi / 2), (0, A2, 0), (0, 0, np.pi / 2), (D4, 0, -NGHIENG), (D5, 0, NGHIENG), (D6, 0, 0)]
    T, ra = np.eye(4), [np.eye(4)]
    for (d, a, al), g in zip(dh, np.deg2rad([0, 90, 0, 90, 0, 0])):
        T = T @ trimesh.transformations.rotation_matrix(g, Z)
        ra.append(T)
        T = T @ trimesh.transformations.translation_matrix([a, 0, d]) @ trimesh.transformations.rotation_matrix(al, X)
    return ra


KHAU = {"de": de, "khau1": khau1, "khau2": khau2, "khau3": khau3, "khau4": khau4, "khau5": khau5, "khau6": khau6}


def ghi(ten, T):
    m = KHAU[ten]()
    b = m.bounds * 1000
    m.apply_transform(np.linalg.inv(T))
    if not m.is_watertight:
        raise RuntimeError(f"{ten}: lưới không kín")
    tep = DAY / f"vo_{ten}.stl"
    m.export(tep)
    return (f"{tep.name}: {len(m.faces)} tam giác, {tep.stat().st_size / 1e6:.2f} MB; bao ở tư thế tham chiếu (mm): "
            + "  ".join(f"{t} {b[0, i]:.0f}..{b[1, i]:.0f}" for i, t in enumerate("xyz")))


if __name__ == "__main__":
    with ProcessPoolExecutor(4) as may:
        for dong in may.map(ghi, KHAU, he_urdf()):
            print(dong)
