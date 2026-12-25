function chuong_trinh_dong_luc(A, B, tf, m_tai)
%CHUONG_TRINH_DONG_LUC  Momen khop khi robot MPX2600 di tu A den B theo quy dao bac 3 (Chuong 5).
%   chuong_trinh_dong_luc                    nhap tu ban phim, tinh nhieu lan
%   chuong_trinh_dong_luc(A, B, tf, m_tai)   A, B: 6 goc khop (do), tf: thoi gian (s), m_tai: tai (kg)
%   Vi du: chuong_trinh_dong_luc([0 90 0 90 0 0], [30 60 45 30 60 45], 2, 15)

% Cac ham dung chung nam o thu muc chuong2, chuong5
goc = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(goc, 'chuong2'), fullfile(goc, 'chuong5'));

if nargin > 0
    if nargin < 4 || ~hop_le(A, B, tf, m_tai)
        error('Can A, B moi diem 6 goc (do), tf > 0 (s), 0 <= m_tai <= 15 (kg).');
    end
    tinh_va_hien_thi(double(A(:).'), double(B(:).'), double(tf), double(m_tai));
    return
end

fprintf('=== DONG LUC HOC ROBOT YASKAWA MPX2600 ===\n');
fprintf('Cac so cach nhau bang dau cach, dau thap phan la dau cham.  q: thoat.\n');
while true
    s = strtrim(input('A: theta1..theta6 (do) = ', 's'));
    if strcmpi(s, 'q')
        break
    end
    A = doc_so(s);
    B = doc_so(input('B: theta1..theta6 (do) = ', 's'));
    tf = doc_so(input('Thoi gian tf (s) = ', 's'));
    m_tai = doc_so(input('Tai tai mat bich, 0..15 (kg) = ', 's'));
    if hop_le(A, B, tf, m_tai)
        tinh_va_hien_thi(A, B, tf, m_tai);
    else
        fprintf('Du lieu khong hop le: A, B can dung 6 so, tf > 0, tai tu 0 den 15 kg.\n');
    end
end
end

function v = doc_so(s)
v = str2double(strsplit(strtrim(regexprep(s, '[\[\],;\s]+', ' ')), ' '));
end

function ok = hop_le(A, B, tf, m)
so = @(v, n) isnumeric(v) && isreal(v) && numel(v) == n && all(isfinite(v(:)));
ok = so(A, 6) && so(B, 6) && so(tf, 1) && so(m, 1) && tf > 0 && m >= 0 && m <= 15;
end

function tinh_va_hien_thi(A, B, tf, m_tai)
p = thong_so_dong_luc(m_tai);
A = A*pi/180;                                  % do -> rad
B = B*pi/180;

r = rang_buoc_quy_dao(A, B, tf, p);
if ~all(r.goc)
    fprintf('CANH BAO: goc dau hoac goc cuoi ngoai gioi han khop.\n');
end
if ~all(r.toc_do)
    fprintf('CANH BAO: tf nho hon thoi gian nho nhat %.3f s, co khop vuot toc do cho phep.\n', r.tf_min);
end

% Quy dao bac 3 va momen khop
t = linspace(0, tf, 101).';
[q, dq, ddq] = quy_dao_bac3(t, A, B, tf);
M = zeros(numel(t), 6);
Mqt = M;
V = M;
G = M;
for k = 1:numel(t)
    [m, H, v, g] = dong_luc_hoc(q(k, :), dq(k, :), ddq(k, :), p);
    M(k, :) = m.';
    Mqt(k, :) = (H*ddq(k, :).').';
    V(k, :) = v.';
    G(k, :) = g.';
end

fprintf('\nTai %.1f kg, tf = %.2f s. Momen khop (N.m), gia tri lon nhat theo tri tuyet doi:\n', m_tai, tf);
fprintf('Khop       M_max   tai t (s)   Quan tinh    Tuong ho   Trong luc    M dau    M cuoi\n');
for i = 1:6
    [~, k] = max(abs(M(:, i)));
    fprintf('%3d  %11.2f  %9.2f  %10.2f  %10.2f  %10.2f  %8.2f  %8.2f\n', i, tron(M(k, i)), t(k), ...
        max(abs(Mqt(:, i))), max(abs(V(:, i))), max(abs(G(:, i))), tron(M(1, i)), tron(M(end, i)));
end

% Can bang nang luong: cong cua momen khop = do tang the nang (robot dung o hai dau)
cong = trapz(t, sum(M.*dq, 2));
fprintf('Cong cua sau momen khop: %.1f J\n\n', cong);

% Do thi
figure(1);
clf;
for n = 0:1
    subplot(2, 1, n + 1);
    plot(t, M(:, 3*n + (1:3)), 'LineWidth', 1.5);
    grid on;
    xlim([0, tf]);
    xlabel('t (s)');
    ylabel('Momen khop (N.m)');
    legend(sprintf('M_%d', 3*n + 1), sprintf('M_%d', 3*n + 2), sprintf('M_%d', 3*n + 3));
end
drawnow;
end

function x = tron(x)
x(abs(x) < 5e-3) = 0;                          % tranh in -0
end
