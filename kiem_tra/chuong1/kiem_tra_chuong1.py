"""Kiểm chứng số liệu chương 1 với tài liệu hãng. Chạy: py -3 kiem_tra/chuong1/kiem_tra_chuong1.py

[M] báo cáo/c309fa.pdf (HW1484370), [D] báo cáo/mpx2600.pdf (DS-885).
Số trang là trang của file PDF. Tính toán dùng mét và radian, chỉ đổi khi in ra.
Mã thoát 1 nếu có mục không đạt.
"""
import re
import sys
from math import atan2, cos, degrees, hypot, pi, radians, sin
from pathlib import Path

import numpy as np
import pymupdf

sys.stdout.reconfigure(encoding="utf-8")
GOC = Path(__file__).resolve().parents[2] / "báo cáo"
loi = []


def kiem(ten, dat, ghi_chu=""):
    print(f"[{'ĐẠT' if dat else 'LỖI'}] {ten}" + (f": {ghi_chu}" if ghi_chu else ""))
    if not dat:
        loi.append(ten)


def chuan(s):
    s = s.replace("−", "-").replace("–", "-").replace("\u3000", " ").replace("\uf0b0", "°")
    return re.sub(r"\s+", "", s).lower()


# ---------------------------------------------------------------- 1. Chữ in trong tài liệu
print("1. Số liệu trích dẫn có đúng ở trang đã ghi không")
NGUON = {
    ("M", 12): ["YR-MPX2600-A00"],
    ("M", 13): ["YR-MPX2600-C00", "320 L/min", "15 NL/min", "Maximum Leakage", "Minimum Flow Rate of Protective Gas",
                "0.18 to 0.20 MPa", "0.01 to 0.02 MPa", "5 kPa", "50 kPa", "0.35 MPa", "0.65 MPa", "4 min",
                "DC4.5V", "37.9mA"],
    ("M", 16): ["Power ON", "Power OFF", "TIIS", "ATEX", "ExibpxIIBT4Gb", "II2G ExibpxbIIBT4Gb", "II2G ExibIIBT4Gb"],
    ("M", 39): ["20580 N", "25480 N•m", "17640 N", "0.5 mm or less"],
    ("M", 40): ["45 mm or more", "402 N•m", "22 dia. (4 holes)", "Length: 90 mm", "1200N/mm or more"],
    ("M", 42): ["±90°", "ceiling-mounted"],
    ("M", 43): ["Support for fall prevention", "1200 N/mm or more"],
    ("M", 45): ["motors and connectors in the pressurized enclosure", "flexible tubes"],
    ("M", 46): ["Hazardous Area", "maximum of 20 m", "3-phase AC200/220V"],
    ("M", 49): ["ditch on the floor", "metal pipe"],
    ("M", 58): ["3-phase 200/220 VAC", "+10 to -15%", "15 NI/min or more", "1000 Nl/min or more", "3.0 kVA",
                "100 Ω or less"],
    ("M", 59): ["320 L/min", "20 kPa", "50 kPa", "5 kPa", "0.18 to 0.20 MPa", "0.01 to 0.02 MPa"],
    ("M", 60): ["not explosion-proof", "0 to 45 °C", "90%RH"],
    ("M", 61): ["Wrist part (T-axis): 15 kg", "Arm part (U-axis): 20 kg", "± 0.2 mm", "2.0 m/s", "93.2 N•m", "58.8N•m",
                "19.6 N•m", "3.75", "2.225", "0.20", "485 kg", "IP4X", "IP67", "20 to 80%RH", "4.91 m/s2", "1000 m or less",
                "72 dB", "120 °/s", "125 °/s", "360 °/s", "- 65° - +130°", "- 65° - +150°"],
    ("M", 62): ["Fig. 5-1", "S+", "L+", "U+", "R+", "B+", "T+"],
    ("M", 63): ["22 dia. hole", "(4 holes)", "12 dia.", "205±0.1", "240±0.1", "275±0.1"],
    ("M", 64): ["1907", "1643", "2000", "R522", "1775", "(755.6)", "(550)", "328", "180", "518", "134", "124", "1409",
                "94", "423", "767", "130°", "31°"],
    ("M", 66): ["17.1", "0.230", "22.6", "0.317", "14.7", "0.189", "Maximum load", "Maximum speed"],
    ("M", 73): ["± 120°", "± 90°", "± 60°", "± 30°", "30° pitch"],
    ("M", 75): ["15 kg maximum"],
    ("M", 76): ["21 mm or less", "+0.012\n5.2", "Depth:10", "P.C.D.102", "70 dia.", "140 dia.", "dia. -0.035\n 0\n116", "21.5"],
    ("M", 77): ["20 kg or less", "S-axis (rotary head)"],
    ("M", 78): ["580 mm or less", "270 mm or less", "up to 20 kg", "up to 10 kg"],
    ("M", 90): ["R1, B1, B2, T1, T2, and T3"],
    ("M", 110): ["Has 4 minutes passed", "20 kPa", "320 L/min"],
    ("M", 118): ["commonly used for S- and L-axis"],
    ("M", 119): ["SGMRV-37ANA-YRA2", "SGMRV-13ANA-YRA1", "SGMAV-04ANA-YR22"],
    ("D", 1): ["automotive components", "variety of spray guns", "70 mm hollow wrist", "Factory Mutual", "Class I, Div. 1",
               "Category 3 Performance Level d", "trigger delays", "2017 (or later)", "15 kg wrist payload"],
    ("D", 2): ["All axes", "98.7", "467", "755.6", "2X Ø5 x10", "14X Ø22", "240/480/575 VAC", "0° C to 40° C",
               "-10° C to +45° C", "600 (w) x 1349 (h) x 520 (d)", "250 kg", "28 inputs and 7 outputs",
               "40 inputs and 40 outputs", "4,096 inputs", "200,000 steps", "20,000 steps", "EtherCAT, PROFINET",
               "235 (w) x 203 (h) x 78 (d)", "1.3 kg", "IP54", "Standard: 8 m", "50 m", "169 (w) x 314.5 (h) x 50 (d)",
               "0.99 kg", "relative angle of lower arm", "R15.06-1999"],
}
tai_lieu = {"M": pymupdf.open(GOC / "c309fa.pdf"), "D": pymupdf.open(GOC / "mpx2600.pdf")}
for (tl, tr), ds in NGUON.items():
    chu = chuan(tai_lieu[tl][tr - 1].get_text())
    thieu = [s for s in ds if chuan(s) not in chu]
    kiem(f"[{tl}] tr.{tr}", not thieu, f"{len(ds)} mục" if not thieu else f"KHÔNG THẤY {thieu}")
# Khối lượng vận chuyển nằm rải ở các trang 28-35
vc = chuan("".join(tai_lieu["M"][i].get_text() for i in range(27, 35)))
kiem("[M] tr.28-35, khối lượng khi vận chuyển", all(s in vc for s in ("550kg", "600kg", "580kg")))

# ---------------------------------------------------------------- 2. Hình học
print("\n2. Các số suy ra từ kích thước in trên bản vẽ")
d1, a2, d4 = 0.600, 1.000, 1.000
lech, ngang, nghieng = 0.0987, 0.180, radians(60)
d5 = lech / sin(nghieng)
d6 = ngang - d5 * cos(nghieng)
print(f"    d5 = {d5*1e3:.2f} mm, hình chiếu ngang {d5*cos(nghieng)*1e3:.2f} mm, d6 = {d6*1e3:.2f} mm")
kiem("d5, d6 làm tròn như trong chương", round(d5*1e3) == 114 and round(d5*cos(nghieng)*1e3) == 57 and round(d6*1e3) == 123)


def diem_p(L, U):
    """Điểm P so với tâm trục L, trong mặt phẳng cánh tay. L nghiêng về trước là dương, U so với cánh tay dưới."""
    return a2*sin(L) + d4*cos(U - L), a2*cos(L) + d4*sin(U - L)


# Góc Umin tại ba đỉnh, giải ngược từ tọa độ P in trên Hình 5-3
for L_do, x, z, U_ky_vong in ((-65, 0.094, 0.423, -65), (30, 0.518, -0.134, -59), (130, 0.124, -1.409, 0)):
    L = radians(L_do)
    vx, vz = x - a2*sin(L), z - a2*cos(L)
    U = degrees(atan2(vz, vx) + L)
    U = (U + 180) % 360 - 180
    kiem(f"đỉnh L = {L_do}°, U = {U_ky_vong}°", abs(U - U_ky_vong) < 0.1 and abs(hypot(vx, vz) - d4) < 1e-3,
         f"giải ngược U = {U:.2f}°, |UP| = {hypot(vx, vz)*1e3:.1f} mm")

# Biên trong ở độ cao trục L với Umin nối thẳng giữa các đỉnh
Ls = np.radians(np.linspace(-65, 130, 195001))
Us = np.radians(np.interp(np.degrees(Ls), [-65, 30, 130], [-65, -59, 0]))
X, Z = a2*np.sin(Ls) + d4*np.cos(Us - Ls), a2*np.cos(Ls) + d4*np.sin(Us - Ls)
i = np.where(np.diff(np.sign(Z)) != 0)[0]
print("    biên trong cắt mặt phẳng ngang qua trục L tại x =", [f"{X[k]*1e3:.1f} mm" for k in i])
# Umin nối thẳng lệch nét vẽ tối đa 0,27° (đo trong kiem_tra_ban_ve.py), tức d4 * 0,27° = 4,7 mm ở điểm P.
# R522 còn được đo trực tiếp trên nét vẽ trong kiem_tra_ban_ve.py; ở đây chỉ kiểm xấp xỉ có nhất quán không.
cho_phep = d4*radians(0.27)
kiem("R522 khớp biên trong ở độ cao trục L, trong sai số xấp xỉ Umin", len(i) == 1 and abs(X[i[0]] - 0.522) < cho_phep,
     f"lệch {abs(X[i[0]] - 0.522)*1e3:.1f} mm, cho phép {cho_phep*1e3:.1f} mm")
x, z = diem_p(0.0, radians(90))
kiem("điểm P có thể nằm trên trục S (L = 0°, U = 90°)", abs(x) < 1e-12, f"độ cao {(d1+z)*1e3:.0f} mm so với mặt đế")
kiem("tầm với dọc", round((2.000 + 1.643)*1e3) == 3643 and round((1.643 - d1)*1e3) == 1043, "2000 + 1643 = 3643; 1643 - 600 = 1043")
kiem("bề ngang vùng bao", round((2.000 + 1.907)*1e3) == 3907)
for do_s, rad in ((120, 2.09), (125, 2.18), (360, 6.28)):
    kiem(f"{do_s} °/s = {rad} rad/s", round(do_s*pi/180, 2) == rad)

# ---------------------------------------------------------------- 3. Đọc đồ thị tải cổ tay
print("\n3. Đọc đồ thị Hình 6-1 theo điểm ảnh")
pm = pymupdf.Pixmap(str(GOC / "figures" / "hinh_6_1_momen_co_tay.png"))
A = np.frombuffer(pm.samples, np.uint8).reshape(pm.h, pm.w, pm.n)[:, :, :3].astype(int)
toi = A.sum(axis=2) < 690
cot = [c for c in range(620, 1385) if toi[140:840, c].mean() > 0.9]
hang = [r for r in range(100, 870) if toi[r, 680:1270].mean() > 0.9]
x_trai, x_phai, y_tren, y_duoi = min(cot), max(cot), min(hang), max(hang)
kx, ky = 600/(x_phai - x_trai), 700/(y_duoi - y_tren)
do = (A[:, :, 0] > 200) & (A[:, :, 1] < 80) & (A[:, :, 2] < 80)
do[:, 1300:] = False
ys, xs = np.where(do)
Xg = -300 + (xs - x_trai)*kx
Yg = (y_duoi - ys)*ky
ngoai = np.abs(Xg) > np.abs(Xg).max() - 3
print(f"    khung: x {x_trai}..{x_phai}, y {y_tren}..{y_duoi} điểm ảnh; {kx:.3f} và {ky:.3f} mm/điểm ảnh")
print(f"    đường 15 kg: |X| tới {np.abs(Xg).max():.0f} mm, Y tại X = 0 là {Yg.max():.0f} mm, "
      f"Y tại mép là {Yg[ngoai].max():.0f} mm")
kiem("đọc đồ thị 15 kg như trong chương (±10 mm)",
     abs(np.abs(Xg).max() - 115) < 10 and abs(Yg.max() - 305) < 10 and abs(Yg[ngoai].max() - 240) < 10)

# ---------------------------------------------------------------- 4. Văn bản chương 1
print("\n4. Văn bản chapter1.tex")
tho = (GOC / "chapter" / "chapter1.tex").read_text(encoding="utf-8")
tex = re.sub(r"(?<!\\)%.*", "", tho)
kiem("không còn ký hiệu L0, L1, q = 0", not re.search(r"L_\{?[01]\}?|q\s*=\s*0", tex))
kiem("không còn số của MPXL2600", not re.search(r"141\{?,\}?5|2\\,100|3\\,844|\b520\\ \\text\{kg", tex))
nhan = re.findall(r"\\label\{([^}]*)\}", tex)
cu = {"sec:ungdung", "tab:truc_mpx2600", "fig:ten_truc", "fig:vung_lam_viec", "tab:kich_thuoc", "fig:view_a_co_tay",
      "fig:momen_co_tay", "fig:mat_bich", "fig:de_robot", "tab:thong_so", "tab:pham_vi", "tab:dx200", "fig:robot"}
kiem("giữ đủ nhãn cũ, không trùng nhãn", cu <= set(nhan) and len(nhan) == len(set(nhan)), str(sorted(cu - set(nhan)) or ""))
khong_dung = [n for n in nhan if n.split(":")[0] in ("tab", "fig") and f"\\ref{{{n}}}" not in tex]
kiem("mọi hình, bảng đều được nhắc tới trong lời văn", not khong_dung, str(khong_dung or ""))
hinh = re.findall(r"\\includegraphics\[[^\]]*\]\{([^}]*)\}", tex)
kiem("đủ file hình", all((GOC / "figures" / h).exists() for h in hinh), f"{len(hinh)} hình")
# Trang trích dẫn [M], [D] phải nằm trong danh sách đã kiểm ở mục 1
da_kiem = {"yaskawa_manual": {t for d, t in NGUON if d == "M"} | set(range(28, 36)), "yaskawa_ds885": {1, 2}}
sai = []
for tr, khoa in re.findall(r"\\cite\[tr\.~([^\]]*)\]\{([^}]*)\}", tex):
    for doan in re.split(r",\s*", tr):
        a, _, b = doan.partition("--")
        if not set(range(int(a), int(b or a) + 1)) <= da_kiem[khoa]:
            sai.append((khoa, doan))
kiem("mọi trang trích dẫn đều đã kiểm ở mục 1", not sai, str(sai or ""))

# ---------------------------------------------------------------- 5. Từng con số trong chương
print("\n5. Từng con số trong chapter1.tex có trong các trang [M], [D] được trích không")
# Số không in trong tài liệu hãng: số tính ra, số đo, số đọc đồ thị, ngày truy cập
KHONG_CUA_HANG = {"114": "d5, mục 2", "57": "hình chiếu ngang của d5, mục 2", "123": "d6, mục 2",
                  "60,0": "góc trục B, đo trong kiem_tra_ban_ve.py", "120": "góc gập tối đa, kiem_tra_dk.py; cũng là °/s",
                  "2600": "điểm P trên trục S, mục 2", "-59": "đỉnh Umin, mục 2", "0,3": "sai lệch Umin 0,27° làm tròn",
                  "305": "đồ thị, mục 3", "115": "đồ thị, mục 3", "240": "đồ thị, mục 3; cũng là kích thước đế",
                  "23": "ngày", "2026": "năm truy cập"}


def cac_so(s):
    return re.findall(r"(?<![\w.,])-?\d+(?:[.,]\d+)?(?![\w])", s)


than = re.sub(r"\\cite(\[[^\]]*\])?\{[^}]*\}|\\(label|ref|url|includegraphics|texttt)(\[[^\]]*\])?\{[^}]*\}", " ", tex)
than = re.sub(r"\\(begin|end)\{[^}]*\}(\[[^\]]*\]|\{[\d.]+\\textwidth\})*|(colspec|row\{1\}|rows|width)\s*=.*", " ", than)
than = re.sub(r"Hình \d+-\d+|Chương~\d|tr\.~[\d, -]+", " ", than)
than = than.replace("{,}", ",").replace("\\,", "").replace("$", " ")
than = re.sub(r"[_^]\{?\\?[^\s}]*\}?|\\[a-zA-Z]+|[{}~]", " ", than)
trang = {("M", t) for t in da_kiem["yaskawa_manual"]} | {("D", 1), ("D", 2)}
co_san = set()
for d, t in trang:
    chu = tai_lieu[d][t - 1].get_text().replace("\uf0b0", " ").replace("−", "-")
    chu = re.sub(r"(?<=\d),(?=\d{3})", "", chu)
    co_san |= {x.lstrip("-").rstrip("0").rstrip(".") if "." in x else x.lstrip("-") for x in re.findall(r"-?\d+(?:\.\d+)?", chu)}
la = []
for so in cac_so(than):
    x = so.lstrip("-").replace(",", ".")
    x = x.rstrip("0").rstrip(".") if "." in x else x
    if x not in co_san and so not in KHONG_CUA_HANG and so.lstrip("-") not in {k.lstrip("-") for k in KHONG_CUA_HANG}:
        la.append(so)
kiem("không có số lạ", not la, f"{len(cac_so(than))} số" if not la else str(la))
print("    Lưu ý: mục này bắt số gõ sai thành giá trị không có trong tài liệu, không bắt số đúng đặt nhầm chỗ.")

print("\nKẾT LUẬN:", "ĐẠT" if not loi else f"KHÔNG ĐẠT, {len(loi)} mục: {loi}")
sys.exit(1 if loi else 0)
