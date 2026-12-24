function chuong_trinh_quy_dao(A, B, tf, kieu)
%CHUONG_TRINH_QUY_DAO  Thiet ke quy dao bac 3 tu A den B cho robot MPX2600, robot dung o hai dau.
%   chuong_trinh_quy_dao                    nhap tu ban phim, tinh nhieu lan
%   chuong_trinh_quy_dao(A, B, tf)          A, B: 6 goc khop (do), tf: thoi gian (s)
%   chuong_trinh_quy_dao(A, B, tf, 'X')     A, B: [x y z Phix Phiy Phiz] (mm, do)
%   Vi du: chuong_trinh_quy_dao([0 90 0 90 0 0], [30 60 45 30 60 45], 2)

% Cac ham dung chung nam o thu muc chuong2, chuong3, chuong4
goc = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(goc, 'chuong2'), fullfile(goc, 'chuong3'), fullfile(goc, 'chuong4'));
p = thong_so_mpx2600();

if nargin > 0
    if nargin < 4
        kieu = 'khop';
    end
    if nargin < 3 || ~hop_le(A, 6) || ~hop_le(B, 6) || ~hop_le(tf, 1) || tf <= 0
        error('Can A, B moi diem 6 so thuc va thoi gian tf > 0 (s).');
    end
    if ~any(strcmpi(kieu, {'khop', 'X'}))
        error('kieu phai la ''khop'' hoac ''X''.');
    end
    tinh_va_hien_thi(double(A(:).'), double(B(:).'), double(tf), strcmpi(kieu, 'X'), p);
    return
end

fprintf('=== QUY DAO BAC 3 ROBOT YASKAWA MPX2600 ===\n');
fprintf('Cac so cach nhau bang dau cach, dau thap phan la dau cham.  q: thoat.\n');
while true
    s = strtrim(input('Nhap theo (1) goc khop, (2) vi tri va huong mat bich: ', 's'));
    if strcmpi(s, 'q')
        break
    end
    if ~any(strcmp(s, {'1', '2'}))
        continue
    end
    la_X = strcmp(s, '2');
    don_vi = {'theta1..theta6 (do)', 'x y z (mm) Phix Phiy Phiz (do)'};
    A = doc_so(sprintf('A: %s = ', don_vi{la_X + 1}));
    B = doc_so(sprintf('B: %s = ', don_vi{la_X + 1}));
    tf = doc_so('Thoi gian tf (s) = ');
    if hop_le(A, 6) && hop_le(B, 6) && hop_le(tf, 1) && tf > 0
        tinh_va_hien_thi(A, B, tf, la_X, p);
    else
        fprintf('Du lieu khong hop le: A, B can dung 6 so, tf > 0.\n');
    end
end
end

function v = doc_so(loi_nhac)
s = input(loi_nhac, 's');
v = str2double(strsplit(strtrim(regexprep(s, '[\[\],;\s]+', ' ')), ' '));
end

function ok = hop_le(v, n)
ok = isnumeric(v) && isreal(v) && numel(v) == n && all(isfinite(v(:)));
end

function tinh_va_hien_thi(A, B, tf, la_X, p)
r2d = 180/pi;                                   % rad -> do

% 1) Goc khop o hai dau
if la_X
    qA = goc_khop(A, p.theta0, p);             % nghiem gan tu the tham chieu nhat
    if isempty(qA)
        fprintf('Diem A: khong co nghiem trong gioi han khop.\n\n');
        return
    end
    qB = goc_khop(B, qA, p);                   % nghiem gan tu the A nhat
    if isempty(qB)
        fprintf('Diem B: khong co nghiem trong gioi han khop.\n\n');
        return
    end
else
    qA = A/r2d;
    qB = B/r2d;
end

% 2) Rang buoc
r = rang_buoc_quy_dao(qA, qB, tf, p);
kq = {'KHONG DAT', 'dat'};
fprintf('\nKhop  Goc dau  Goc cuoi     Delta   t_min (s)  Gioi han goc\n');
for i = 1:6
    fprintf('%3d  %8.2f  %8.2f  %8.2f  %9.3f   %s\n', i, tron(qA(i)*r2d), tron(qB(i)*r2d), ...
        tron((qB(i) - qA(i))*r2d), r.t_i(i), kq{r.goc(i) + 1});
end
fprintf('Thoi gian nho nhat: %.3f s, thoi gian chon: tf = %.3f s\n', r.tf_min, tf);
if ~all(r.goc)
    fprintf('CANH BAO: goc dau hoac goc cuoi ngoai gioi han khop.\n');
end
if ~all(r.toc_do)
    fprintf('CANH BAO: tf nho hon thoi gian nho nhat, co khop vuot toc do cho phep.\n');
end

% 3) Quy dao
t = linspace(0, tf, 201);
[q, dq, ddq, a] = quy_dao_bac3(t, qA, qB, tf);
fprintf('\ntheta(t) = a0 + a2*t^2 + a3*t^3 (do, s); toc do (do/s), gia toc (do/s^2)\n');
fprintf('Khop       a0        a2        a3   Toc do max  Cho phep    Ti le  Gia toc max\n');
for i = 1:6
    fprintf('%3d  %8.2f  %8.2f  %8.2f   %10.2f  %8.0f  %6.2f%%  %11.2f\n', i, tron(a(1, i)*r2d), ...
        tron(a(3, i)*r2d), tron(a(4, i)*r2d), r.w_max(i)*r2d, r.w_cp(i)*r2d, 100*r.w_max(i)/r.w_cp(i), r.g_max(i)*r2d);
end

% 4) Duong di (dong hoc thuan) va toc do dai (ma tran Jacoby) cua tam mat bich E
E = zeros(numel(t), 3);
v = zeros(numel(t), 1);
for k = 1:numel(t)
    T = dong_hoc_thuan(q(k, :), p);
    E(k, :) = 1000*T(1:3, 4).';                % m -> mm
    J = ma_tran_jacoby(q(k, :), p);
    v(k) = norm(J(1:3, :)*dq(k, :).');         % m/s
end
fprintf('\n t (s)   theta1   theta2   theta3   theta4   theta5   theta6    xE (mm)  yE (mm)  zE (mm)\n');
for k = 1:40:201
    fprintf('%6.3f', t(k));
    fprintf(' %8.2f', tron(q(k, :)*r2d));
    fprintf('  ');
    fprintf(' %8.1f', tron(E(k, :)));
    fprintf('\n');
end
dai = sum(sqrt(sum(diff(E).^2, 2)));
fprintf('Quang duong cua E: %.1f mm, khoang cach thang AB: %.1f mm, toc do lon nhat cua E: %.2f m/s\n', ...
    dai, norm(E(end, :) - E(1, :)), max(v));
if max(v) > 2.0                                % [M] tr.61, Table 5-1
    fprintf('CANH BAO: toc do cua E vuot toc do dai toi da 2.0 m/s.\n');
end
fprintf('\n');

ve_quy_dao(t, q, dq, ddq, E, r, p);
end

function q = goc_khop(X, q0, p)
% Dong hoc nguoc (Chuong 4), chon nghiem trong gioi han gan q0 nhat
g = X(4:6)*pi/180;                             % do -> rad
Rx = [1, 0, 0; 0, cos(g(1)), -sin(g(1)); 0, sin(g(1)), cos(g(1))];
Ry = [cos(g(2)), 0, sin(g(2)); 0, 1, 0; -sin(g(2)), 0, cos(g(2))];
Rz = [cos(g(3)), -sin(g(3)), 0; sin(g(3)), cos(g(3)), 0; 0, 0, 1];
T06 = [Rz*Ry*Rx, X(1:3).'/1000; 0, 0, 0, 1];   % mm -> m
q = chon_nghiem(dong_hoc_nguoc(T06, p), q0, p);
end

function x = tron(x)
x(abs(x) < 5e-3) = 0;                          % tranh in -0
end
