# BTL Robot công nghiệp: Yaskawa MPX2600

Trả lời bằng tiếng Việt. Đề bài bắt buộc chương trình MATLAB, nhưng máy này không có MATLAB: kiểm chứng bằng `py -3`, rồi nói rõ file `.m` nào chưa chạy thử. LaTeX: `C:/Users/tugnp/AppData/Local/Programs/MiKTeX/miktex/bin/x64/xelatex.exe` (không có trên PATH). Muốn biên dịch thử thì chép `báo cáo/` sang thư mục tạm; dùng `-output-directory` sẽ đọc nhầm `main.aux` cũ.

## Quy ước đã chốt (chương 2 là chuẩn, do thành viên khác viết; không tự đổi)
- D-H chuẩn: `Rot_z(θ)·Trans_z(d)·Trans_x(a)·Rot_x(α)`. Bảng D-H ở `chapter2.tex` (`tab:dh_mpx2600`); α4 = −60°, α5 = +60°.
- Biến khớp là θ1…θ6, chiều dương theo quy tắc bàn tay phải quanh z_{i−1}. Tư thế tham chiếu (bản vẽ hãng): θ0 = [0, 90, 0, 90, 0, 0]°.
- Ký hiệu kích thước: d1, a2, d4, d5, d6. Không dùng L0, L1.
- Đổi sang góc của hãng: L = 90° − θ2, U = θ3 ([M] tr.64 Fig. 5-3); S = θ1 (đọc từ mũi tên [M] tr.62 Fig. 5-1). Dấu và điểm 0 của R, B, T: CHƯA CÓ NGUỒN, chương 2 không nêu; cần dùng thì hỏi.
- Giới hạn: θ1 ±150°, θ2 từ −40° đến 155°, θ3 từ Umin(L) đến 150°; R, B, T ±720°.
- Umin(L) nối thẳng qua (L; U) = (−65°; −65°), (30°; −59°), (130°; 0°). Ba đỉnh suy từ tọa độ in trên Fig. 5-3; đoạn thẳng giữa các đỉnh là xấp xỉ, lệch nét vẽ tối đa 0,27°. Bảng của hãng chỉ ghi −65°.

## Nguồn số liệu
- [M] `báo cáo/c309fa.pdf` (HW1484370), [D] `báo cáo/mpx2600.pdf` (DS-885). Số trang luôn là trang của file PDF, không phải số in ở chân trang.
- 600, 1000, 1000, 180 mm: [M] tr.64 Fig. 5-3. 98,7 mm: [D] tr.2 View A. Giới hạn khớp, tốc độ, mô men: [M] tr.61 Table 5-1.
- Góc nghiêng 60° của trục B không được hãng ghi số; đo nét vector ở View A được 60,0° (`kiem_tra/chuong2/kiem_tra_ban_ve.py`). d5 và d6 suy từ góc này.
- Khối lượng, trọng tâm, quán tính từng khâu: hãng chỉ cho tổng 485 kg ([M] tr.61). Đã chốt dùng số ƯỚC LƯỢNG, quy đổi theo tỉ lệ khối lượng và chiều dài từ KUKA KR 20 R3100 (`kiem_tra/chuong6/kr20_r3100_macro.xacro`, bản `b2feb9d` của kroshu/kuka_robot_descriptions). Không gọi là số của hãng. Mômen tối đa của động cơ, ma sát, quán tính rôto: CHƯA CÓ NGUỒN.
- Số của MPXL2600 (141,5; 165; 2100; 3844 mm; 520 kg) là của robot cũ, không dùng.

## Quy tắc tính toán
1. Không tính nhẩm. Mọi con số trong báo cáo hoặc câu trả lời phải lấy từ code đã chạy thật. Lưu script trong project để chạy lại được.
2. Mỗi thông số đầu vào ghi nguồn: tên tài liệu, số trang hoặc hình. Không tìm thấy thì ghi "CHƯA CÓ NGUỒN" và hỏi, không đoán.
3. Ghi rõ quy ước D-H, chiều dương của khớp và offset. Không đổi quy ước giữa các chương.
4. Trong code dùng mét và radian, chỉ đổi sang mm và độ khi hiển thị. Luôn ghi đơn vị. (Thông số dùng chung lấy từ `mo_phong/chuong2/thong_so_mpx2600.m`.)
5. Kiểm tra bắt buộc:
   - Động học thuận: so tư thế gốc với bản vẽ của hãng.
   - Động học ngược: thế nghiệm vào động học thuận ở ít nhất 100 tư thế ngẫu nhiên trong giới hạn khớp, nêu sai số lớn nhất; xét đủ các nhánh nghiệm và điểm kỳ dị. Cổ tay không cầu (d5 ≠ 0), không tách vị trí và hướng như cổ tay cầu.
   - Jacobian: so với đạo hàm số ở nhiều tư thế ngẫu nhiên.
   - Mô men, lực: kiểm tra thứ nguyên và tính lại bằng một cách độc lập.
6. Kiểm tra không đạt thì dừng và báo lỗi. Không nới sai số hay sửa số cho khớp.
7. Khi sửa một thông số, tìm và cập nhật mọi chương, bảng, hình (cả số trong TikZ) phụ thuộc vào nó.
8. Cuối mỗi lần tính, báo: script đã chạy, kết quả kiểm tra, giả định, phần chưa kiểm chứng.

File MATLAB nằm ở `mo_phong/chuongN/`, script kiểm tra Python ở `kiem_tra/chuongN/` (N là số chương). `thong_so_mpx2600.m` và `dong_hoc_thuan.m` dùng chung, để ở `mo_phong/chuong2/`; chương trình chính và file kiểm tra của chương sau tự `addpath` thư mục này.

Chương 2 in nguyên văn `thong_so_mpx2600.m` và `dong_hoc_thuan.m`, chương 3 in nguyên văn `ma_tran_jacoby.m` và `jacoby_giai_tich.m`, chương 4 in nguyên văn `khop_theo_theta6.m` và `dong_hoc_nguoc.m`, chương 5 in nguyên văn `quy_dao_bac3.m` và `rang_buoc_quy_dao.m`, chương 6 in nguyên văn `thong_so_dong_luc.m` và `dong_luc_hoc.m`: sửa file `.m` thì chép lại vào file `.tex`. Sau khi sửa chương 2, hai file này hoặc thông số hình học, chạy `py -3 kiem_tra/chuong2/kiem_tra_dk.py`; sau khi sửa chương 1, chạy `py -3 kiem_tra/chuong1/kiem_tra_chuong1.py`; sau khi sửa chương 3 hoặc thông số hình học, chạy `py -3 kiem_tra/chuong3/kiem_tra_jacoby.py`; sau khi sửa chương 4 hoặc thông số hình học, chạy `py -3 kiem_tra/chuong4/kiem_tra_dao.py` (khoảng 30 s); sau khi sửa chương 5, chạy `py -3 kiem_tra/chuong5/kiem_tra_quy_dao.py` (khoảng 20 s); sau khi sửa chương 6 hoặc thông số hình học, chạy `py -3 kiem_tra/chuong6/kiem_tra_dong_luc.py` (khoảng 10 s; `mpx2600.urdf` phải ghi lại bằng `tao_urdf.m`; vỏ hiển thị `vo_*.stl` do `mo_phong/chuong6/tao_vo_robot.py` dựng gần đúng theo [M] tr.64 Fig. 5-3, không phải số của hãng; sửa vỏ hoặc URDF thì chạy `kiem_tra/chuong6/ve_mo_hinh.py` để dựng lại Hình mô hình khối và video xem trước). Mô hình Simscape (`mo_hinh_simscape.m`) chưa chạy trên MATLAB thật: không ghi vào báo cáo là đã có kết quả Simscape. Mã thoát 1 là không đạt.
