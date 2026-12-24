"""Đo nét vector trên bản vẽ của hãng. Chạy: py -3 kiem_tra/chuong2/kiem_tra_ban_ve.py (cần pymupdf, numpy)
Dùng cho hai điều hãng không ghi bằng số: góc nghiêng trục B, và giới hạn dưới của U theo L."""
import math, pathlib, sys
import numpy as np, pymupdf
sys.stdout.reconfigure(encoding="utf-8")
G = pathlib.Path(__file__).resolve().parents[2] / "báo cáo"

p = pymupdf.open(G / "mpx2600.pdf")[1]; r = p.search_for("98.7")[0]
for g in p.get_drawings():
    if (g.get("dashes") or "").startswith("[ 4.798"):
        for it in g["items"]:
            if it[0] == "l" and abs(it[1].x-it[2].x) > 1 and abs(it[1].y-it[2].y) > 1 and abs(it[1].x-r.x0) < 30 and abs(it[1].y-r.y0) < 20:
                dx, dy = abs(it[1].x-it[2].x), abs(it[1].y-it[2].y)
                print(f"View A (DS-885 tr.2): trục B nghiêng {math.degrees(math.atan2(dy, dx)):.2f}°; d5 = {math.hypot(dx, dy)/dy*98.7:.1f} mm theo tỉ lệ 98,7")

p = pymupdf.open(G / "c309fa.pdf")[63]
C = [np.array([(q.x, q.y) for q in it[1:5]]) for g in p.get_drawings() if g["width"] == 1.0 and g["rect"].y0 > 316 for it in g["items"] if it[0] == "c"]
moc = [((231.86, 460.32), (94, 423)), ((234.19, 605.36), (124, -1409)), ((87.79, 505.75), (-1726, -151)), ((80.89, 426.85), (-1813, 846)), ((265.41, 504.38), (518, -134))]
A = np.array([[x, 1, 0] for (x, _), _ in moc] + [[-y, 0, 1] for (_, y), _ in moc]); b = np.array([m[0] for _, m in moc] + [m[1] for _, m in moc])
(k, x0, y0), *_ = np.linalg.lstsq(A, b, rcond=None)
print(f"\nFig. 5-3 (sách hướng dẫn tr. PDF 64): 1 pt = {k:.3f} mm, sai số khớp 5 mốc lớn nhất {abs(A@[k, x0, y0]-b).max():.1f} mm")
def LU(X, Z):
    """Góc L, U theo Fig. 5-3 từ vị trí P trong mặt phẳng đứng; hai nhánh khuỷu."""
    r2 = X*X + Z*Z; g = math.acos(max(-1, min(1, (r2-2e6)/2e6))); out = []
    for e in (g, -g):                       # e: góc cẳng tay so với cánh tay dưới
        t2 = math.atan2(Z, X) - math.atan2(math.sin(e), 1+math.cos(e)); L = 90-math.degrees(t2); out.append(((L+180) % 360-180, 90+math.degrees(e)))
    return out
print("Biên trong của vùng làm việc: mỗi điểm P → (L, U) nhánh khuỷu trên")
lech = 0
for b_ in C:
    if b_[:, 0].min() > 230 and b_[:, 0].max() < 285 and b_[:, 1].min() > 455 and b_[:, 1].max() < 610:
        for t in (0, .25, .5, .75, 1):
            w = np.array([(1-t)**3, 3*t*(1-t)**2, 3*t*t*(1-t), t**3]); x, y = w @ b_; X, Z = k*x+x0, -k*y+y0
            L, U = LU(X, Z)[1]; lech = max(lech, abs(U-np.interp(L, [-65, 30, 130], [-65, -59, 0]))); print(f"  P = ({X:6.0f}; {Z:6.0f}) mm  r = {math.hypot(X, Z):5.0f}  L = {L:6.1f}°  U = {U:6.1f}°  L-U = {L-U:6.1f}°")
        w = np.linspace(0, 1, 2001)[:, None]; pt = (1-w)**3*b_[0]+3*w*(1-w)**2*b_[1]+3*w*w*(1-w)*b_[2]+w**3*b_[3]; X, Z = k*pt[:, 0]+x0, -k*pt[:, 1]+y0
        if Z.min() < 0 < Z.max(): print(f"  → biên trong cắt cao độ trục L (z = 0) tại x = {X[abs(Z).argmin()]:.0f} mm; x lớn nhất của đoạn = {X.max():.0f} mm")
print(f"Umin(L) nối thẳng qua (-65;-65), (30;-59), (130;0): lệch lớn nhất so với nét vẽ {lech:.2f}°")
sys.exit(1 if lech > .5 else 0)
