# TODO — Bài tập lớn Robot Công nghiệp: Yaskawa Motoman MPX2600

## 1. Tổng quan chuyển đổi & Tài liệu tham chiếu chuẩn

- **Đối tượng nghiên cứu mới:** **Yaskawa Motoman MPX2600** (mã máy `YR-MPX2600-*00` / `YR-MPX2600-*0*`, robot sơn phủ công nghiệp 6 bậc tự do, cấu trúc tay máy khớp quay thẳng đứng).
- **Lý do chuyển đổi:** Chuyển từ đối tượng cũ (`MPXL2600`, cổ tay lệch Lemma 2 phương $141{,}5 / 165\ \text{mm}$) sang **`MPX2600`** (cổ tay rỗng 3 trục nghiêng $60^\circ$, $\varnothing 70\ \text{mm}$, chỉ đồng quy R--B tại P-point, trục T lệch đứng $98{,}7\ \text{mm}$).
- **Tài liệu nguồn chính thức trong thư mục `báo cáo/`:**
  1. `[yaskawa_ds885]` [mpx2600.pdf](file:///c:/D/20_HocTap/HUST/ROBOT-CONG-NGHIEP/btl-robot/b%C3%A1o%20c%C3%A1o/mpx2600.pdf) — Datasheet *MPX2600 — Versatile Medium-Sized Coating Robot*, mã **DS-885**, tháng 01/2021.
  2. `[yaskawa_manual]` [c309fa.pdf](file:///c:/D/20_HocTap/HUST/ROBOT-CONG-NGHIEP/btl-robot/b%C3%A1o%20c%C3%A1o/c309fa.pdf) — Sách hướng dẫn *MOTOMAN-MPX2600 Instructions* (`YR-MPX2600-*00`), Part No. **180788-1CD**, Manual No. **HW1484370**, Rev. 0 (2017).

---

## 2. Đối chiếu nhanh thông số cũ (MPXL2600 - loại bỏ) vs mới (MPX2600 - sử dụng)

> Dùng bảng này để rà soát và tuyệt đối không dùng nhầm số liệu cũ khi viết lại các chương.

| Thông số | MPXL2600 (Cũ — đã bỏ) | MPX2600 (Mới — sử dụng) | Ghi chú |
| :--- | :--- | :--- | :--- |
| **Cấu trúc cổ tay** | Cổ tay lệch Lemma ($141{,}5 / 165\ \text{mm}$) | **Cổ tay rỗng 3 trục nghiêng $60^\circ$ ($\varnothing 70\ \text{mm}$, *3-roll hollow wrist*)** | Điểm P là giao điểm R--B; trục T lệch đứng $98{,}7\ \text{mm}$ ($d_5 \approx 114\ \text{mm}$ dọc trục B nghiêng $60^\circ$), độ lệch ngang $= 0\ \text{mm}$ (cổ tay không cầu) |
| **Tải trọng cổ tay (T-axis)** | $10\ \text{kg}$ | **$15\ \text{kg}$** | Tải phụ trên U-arm & L-arm: $\le 20\ \text{kg}$ |
| **Tầm với ngang (P-point)** | $2\,100\ \text{mm}$ | **$2\,000\ \text{mm}$** (`R2000`) | Vùng không với tới quanh trục S: `R522` |
| **Tầm với dọc (P-point)** | $3\,844\ \text{mm}$ | **$3\,643\ \text{mm}$** | $+2\,000\ \text{mm}$ trên trục L; $-1\,643\ \text{mm}$ dưới trục L ($-1\,043\ \text{mm}$ dưới mặt đế); lùi sau trục S: $1\,907\ \text{mm}$ (tổng ngang $3\,907\ \text{mm}$) |
| **Độ lặp lại vị trí** | $\pm 0{,}5\ \text{mm}$ | **$\pm 0{,}2\ \text{mm}$** | Theo chuẩn ISO 9283 |
| **Khối lượng tay máy** | $520\ \text{kg}$ | **$485\ \text{kg}$** | Giá trị gần đúng |
| **Độ ồn** | $70{,}8\ \text{dB}$ | **$72\ \text{dB}$** | Theo chuẩn ISO 6926 |
| **Công suất tiêu thụ** | $3{,}0\ \text{kVA}$ | **$3{,}0\ \text{kVA}$** | — |
| **Tốc độ dài tối đa** | $2{,}0\ \text{m/s}$ | **$2{,}0\ \text{m/s}$** | Phụ thuộc tải và tư thế |
| **Cấp bảo vệ** | IP4X / cổ tay IP67 | **Trục cơ bản: IP4X; cổ tay: IP67** | Hoặc tương đương |
| **Kiểu lắp đặt** | Sàn, tường, trần | **Sàn, tường, trần** | Lắp tường giới hạn trục S: $\pm 90^\circ$ |
| **Tủ điều khiển** | DX200-FM | **DX200-FM** | Tủ đứng $600 \times 1349 \times 520\ \text{mm}$, $\approx 250\ \text{kg}$ (có biến áp) |
| **Chứng nhận chống nổ** | Nén áp (FM Class I Div. 1, ATEX) | **Nén áp + an toàn nội tại** | FM *Class I, Div. 1*; ATEX `II 2G Ex ib pxb IIB T4 Gb` |

---

## 3. Thông số 6 trục điều khiển của Yaskawa MPX2600

Nguồn: Table 5-1 (trang 61) & Table 6-1 (trang 75) trong [c309fa.pdf](file:///c:/D/20_HocTap/HUST/ROBOT-CONG-NGHIEP/btl-robot/b%C3%A1o%20c%C3%A1o/c309fa.pdf) và [mpx2600.pdf](file:///c:/D/20_HocTap/HUST/ROBOT-CONG-NGHIEP/btl-robot/b%C3%A1o%20c%C3%A1o/mpx2600.pdf).

| Khớp | Trục | Tên gọi | Phạm vi chuyển động | Tốc độ tối đa | Momen cho phép | Quán tính cho phép ($GD^2/4$) |
| :---: | :---: | :--- | :---: | :---: | :---: | :---: |
| 1 | **S** | Turning / Sweep | $\pm 150^\circ$ (lắp tường: $\pm 90^\circ$) | $120^\circ/\text{s}$ ($2{,}09\ \text{rad/s}$) | -- | -- |
| 2 | **L** | Lower Arm | $-65^\circ \div +130^\circ$ | $120^\circ/\text{s}$ ($2{,}09\ \text{rad/s}$) | -- | -- |
| 3 | **U** | Upper Arm *(tương đối với L-arm)* | $-65^\circ \div +150^\circ$ | $125^\circ/\text{s}$ ($2{,}18\ \text{rad/s}$) | -- | -- |
| 4 | **R** | Wrist Roll | $\pm 720^\circ$ | $360^\circ/\text{s}$ ($6{,}28\ \text{rad/s}$) | $93{,}2\ \text{N}\cdot\text{m}$ | $3{,}75\ \text{kg}\cdot\text{m}^2$ |
| 5 | **B** | Wrist Pitch / Yaw *(độc lập với R)* | $\pm 720^\circ$ | $360^\circ/\text{s}$ ($6{,}28\ \text{rad/s}$) | $58{,}8\ \text{N}\cdot\text{m}$ | $2{,}225\ \text{kg}\cdot\text{m}^2$ |
| 6 | **T** | Wrist Twist | $\pm 720^\circ$ | $360^\circ/\text{s}$ ($6{,}28\ \text{rad/s}$) | $19{,}6\ \text{N}\cdot\text{m}$ | $0{,}20\ \text{kg}\cdot\text{m}^2$ |

---

## 4. Bộ kích thước hình học chuẩn cho mô hình D--H & Lắp ghép

- **Tham số D--H hình học chính (đơn vị `mm`):**
  - $d_1 = 600$ : Từ mặt đế lắp robot ($O_0$) đến trục khớp L
  - $a_2 = 1000$ : Từ trục khớp L đến trục khớp U (cánh tay dưới)
  - $a_3 = 0$ : Độ lệch giữa trục U và đường tâm trục R (hai trục cắt nhau)
  - $d_4 = 1000$ : Từ trục khớp U đến điểm P ($O_4$, giao điểm trục R và trục B) dọc cánh tay trên
  - $\alpha_{\text{wrist}} = \pm 60^\circ$ : Góc nghiêng giữa trục R và trục B, và giữa trục B và trục T
  - $d_5 = 98{,}7 / \sin 60^\circ \approx 114{,}0$ : Khoảng cách dọc trục B giữa giao điểm R--B (điểm P) và giao điểm B--T (lệch đứng $98{,}7\ \text{mm}$, chiếu ngang $57{,}0\ \text{mm}$, lệch ngang $0\ \text{mm}$)
  - $d_6 = 180 - 57{,}0 = 123{,}0$ : Từ giao điểm B--T đến mặt đầu bích gắn dụng cụ ($O_6$) dọc trục T (tổng chiếu ngang từ P-point tới mặt bích $= 180\ \text{mm}$)
- **Kích thước tham khảo khác trên bản vẽ (Fig. 5-3 & DS-885):**
  - Đuôi cụm khớp U lùi sau trục S: $328\ \text{mm}$; chiều cao thân ở tư thế chuẩn: $1\,775\ \text{mm}$
  - Bề rộng tham khảo trên hình chiếu cạnh: $(755{,}6)\ \text{mm}$ (mép ngoài L-arm cách tâm S $467\ \text{mm}$) và $(550)\ \text{mm}$ (đế)
- **Mặt bích cổ tay (Fig. 6-2 trong manual / View A trong datasheet):**
  - Đường kính ngoài $\varnothing 140$, gờ định vị $\varnothing 116$, lỗ rỗng xuyên tâm $\varnothing 70$ (manual Fig. 6-2; DS-885 View A ghi độ lệch đứng trục R--T là $98{,}7\ \text{mm}$)
  - Vòng chia lỗ bu-lông P.C.D. $\varnothing 102$ với $6$ lỗ ren $\text{M6}\times 1{,}0$ sâu $12\ \text{mm}$
  - $2$ lỗ chốt định vị $\varnothing 5{,}2$ (DS-885 ghi $\varnothing 5$) sâu $10\ \text{mm}$, bề dày mặt bích $21{,}5\ \text{mm}$
- **Đế robot (Fig. 5-2 trong manual / View B trong datasheet):**
  - Bước lỗ lắp đặt: $240$, $275$, $205\ \text{mm}$
  - $4$ lỗ bu-lông lắp M20 ($\varnothing 22$ trên Fig. 5-2 của manual; lưu ý DS-885 in nhầm chữ `14X Ø22 THRU` thay vì `4X Ø22 THRU`), $2$ lỗ chốt định vị $\varnothing 12$

---

## 5. Danh sách hình ảnh cần trích xuất / vẽ mới vào `báo cáo/figures/`

- [x] Ảnh tổng thể robot MPX2600 (`robot_mpx2600.png` — trích từ [mpx2600.pdf](file:///c:/D/20_HocTap/HUST/ROBOT-CONG-NGHIEP/btl-robot/b%C3%A1o%20c%C3%A1o/mpx2600.pdf), trang 1).
- [x] Hình tên bộ phận & chiều chuyển động dương/âm 6 trục (`hinh_5_1_ten_truc.png` — trích từ [c309fa.pdf](file:///c:/D/20_HocTap/HUST/ROBOT-CONG-NGHIEP/btl-robot/b%C3%A1o%20c%C3%A1o/c309fa.pdf), trang 62 — Fig. 5-1).
- [x] Bản vẽ kích thước & vùng làm việc P-point (`hinh_5_3_vung_lam_viec.png` — trích từ [c309fa.pdf](file:///c:/D/20_HocTap/HUST/ROBOT-CONG-NGHIEP/btl-robot/b%C3%A1o%20c%C3%A1o/c309fa.pdf), trang 64 — Fig. 5-3).
- [x] Bản vẽ mặt bích dụng cụ, đế robot & mặt cắt nghiêng cổ tay (`hinh_5_2_de_robot.png`, `hinh_6_2_mat_bich.png`, `view_a_co_tay_mpx2600.png` — trích từ [c309fa.pdf](file:///c:/D/20_HocTap/HUST/ROBOT-CONG-NGHIEP/btl-robot/b%C3%A1o%20c%C3%A1o/c309fa.pdf) Fig. 5-2, Fig. 6-2 và [mpx2600.pdf](file:///c:/D/20_HocTap/HUST/ROBOT-CONG-NGHIEP/btl-robot/b%C3%A1o%20c%C3%A1o/mpx2600.pdf) View A).
- [x] Đồ thị momen tải cổ tay theo vị trí trọng tâm (`hinh_6_1_momen_co_tay.png` — trích từ [c309fa.pdf](file:///c:/D/20_HocTap/HUST/ROBOT-CONG-NGHIEP/btl-robot/b%C3%A1o%20c%C3%A1o/c309fa.pdf), trang 75 — Fig. 6-1).
- [x] Sơ đồ đặt các hệ tọa độ Denavit--Hartenberg lên robot MPX2600 (vẽ trực tiếp bằng TikZ trong `chapter2.tex` phục vụ Chương 2).

---

## 6. Checklist tiến độ thực hiện báo cáo & code

- [x] Xóa tài liệu & 9 hình ảnh cũ của robot trước đây, bổ sung datasheet `mpx2600.pdf` & manual `c309fa.pdf`.
- [x] Cập nhật thông tin MPX2600 trong `báo cáo/main.tex`, dọn sạch khung `chapter1.tex`--`chapter6.tex`, `kiem_tra_dk.m`, `kiem_tra_jacoby.m`.
- [x] Trích xuất bộ hình ảnh chuẩn của MPX2600 vào `báo cáo/figures/`.
- [x] **Chương 1 (`chapter1.tex`):** Viết lại phần giới thiệu, ứng dụng, cấu trúc chống nổ, kết cấu cơ khí, thông số 6 trục (bao gồm tốc độ từng trục), tủ DX200-FM và tìm clip hoạt động MPX2600.
- [x] **Chương 2 (`chapter2.tex` + `chuong_trinh_dk.m`, `dong_hoc_thuan.m`, `thong_so_mpx2600.m`, `kiem_tra_dk.m`):** Đặt hệ trục D--H thống nhất chiều dương với Fig. 5-1, tính ma trận biến đổi thuần nhất ($a_3 = 0$, $d_4 = 1000$, cổ tay nghiêng $\pm 60^\circ$ với $d_5 \approx 114$, $d_6 = 123$), viết và kiểm chứng code MATLAB động học thuận.
- [x] **Chương 3 (`chapter3.tex` + `kiem_tra_jacoby.m`):** Tính ma trận Jacoby thông qua $\mathbf{J}_H$, rút gọn biểu thức giải tích cho MPX2600, viết và kiểm chứng code MATLAB (so với công thức rút gọn và đạo hàm số).
- [x] **Chương 4 (`chapter4.tex` + `chuong_trinh_ik.m`, `dong_hoc_nguoc.m`, `khop_theo_theta6.m`, `giai_theta6.m`, `luoi_theta6.m`, `nghiem_truc_S.m`, `chon_nghiem.m`, `kiem_tra_ik.m`):** Giải động học đảo bằng phương pháp phân ly biến: năm góc tính giải tích theo $\theta_6$, $\theta_6$ giải số từ một phương trình một ẩn; tìm mọi nghiệm, lọc theo giới hạn khớp MPX2600.
- [x] **Chương 5 (`chapter5.tex` + `chuong_trinh_quy_dao.m`, `quy_dao_bac3.m`, `rang_buoc_quy_dao.m`, `ve_quy_dao.m`, `kiem_tra_quy_dao.m`):** Thiết kế quỹ đạo chuyển động đa thức bậc 3 cho 6 khớp, kiểm tra ràng buộc góc & vận tốc tối đa ($120, 120, 125, 360^\circ/\text{s}$), vẽ đồ thị trên MATLAB.
- [ ] **Chương 6 (`chapter6.tex`):** Xây dựng mô hình động lực học MPX2600 trên Simscape Multibody / MATLAB (ước lượng/phân bổ khối lượng tổng $485\ \text{kg}$ và quán tính các khâu), chạy mô phỏng và phân tích momen khớp. *Đã có: tham số, phương trình, chương trình MATLAB, URDF, script dựng Simscape. Còn lại: chạy `mo_hinh_simscape` trong `mo_phong/chuong6` trên MATLAB có Simscape Multibody, chèn `so_do_simscape.png`, `momen_simscape.png` và bảng độ lệch vào mục 6.2, 6.3.*
